using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using RosMessageTypes.Ur10Mover;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>
/// Gözlüksüz çizim testi: menüden RAMPA > FR3 çizim testi.
/// Elle çizim yerine robotun önünde hazır bir "L" çizgisini planlatır, Unity'deki kolda
/// oynatır ve "execute" ile ROS tarafındaki (sahte) robota gönderir. Uygulamanın kendi
/// koordinat dönüşümünü, açı çevirisini ve çalıştırma kodunu kullanır.
/// Yalnızca editörde çalışır, Quest uygulamasına girmez.
/// </summary>
[InitializeOnLoad]
public static class Fr3DrawTest
{
    const string ScenePath = "Assets/Scenes/TestScene.unity";
    const string PendingKey = "RAMPA.Fr3DrawTest.Pending";
    const float PositionTolerance = 0.01f; // metre
    const float AngleTolerance = 2f;       // derece
    const double JointTolerance = 0.02;    // radyan

    static IEnumerator s_Routine;

    class TestFailed : Exception
    {
        public TestFailed(string message) : base(message) { }
    }

    static Fr3DrawTest()
    {
        EditorApplication.playModeStateChanged += state =>
        {
            if (state == PlayModeStateChange.EnteredPlayMode && SessionState.GetBool(PendingKey, false))
            {
                SessionState.EraseBool(PendingKey);
                Begin();
            }
            else if (state == PlayModeStateChange.ExitingPlayMode)
            {
                Stop();
            }
        };
    }

    [MenuItem("RAMPA/FR3 çizim testi")]
    static void RunFromMenu()
    {
        if (!EditorUtility.DisplayDialog("FR3 çizim testi",
                "Bu test, ROS'a bağlı robotu HAREKET ETTİRİR.\n\n" +
                "Yalnızca sahte robotla (use_fake_hardware:=true) kullanın.",
                "Sahte robot bağlı, başlat", "Vazgeç"))
            return;

        if (EditorApplication.isPlaying)
        {
            Begin();
            return;
        }
        if (EditorSceneManager.GetActiveScene().path != ScenePath)
        {
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
            EditorSceneManager.OpenScene(ScenePath);
        }
        SessionState.SetBool(PendingKey, true);
        EditorApplication.EnterPlaymode();
    }

    /// <summary>Komut satırı: Unity -batchmode -executeMethod Fr3DrawTest.RunBatch (-quit olmadan).</summary>
    public static void RunBatch()
    {
        EditorSceneManager.OpenScene(ScenePath);
        SessionState.SetBool(PendingKey, true);
        EditorApplication.EnterPlaymode();
    }

    static void Begin()
    {
        Stop();
        s_Routine = Run();
        EditorApplication.update += Tick;
    }

    static void Stop()
    {
        EditorApplication.update -= Tick;
        s_Routine = null;
    }

    static void Tick()
    {
        try
        {
            if (s_Routine.MoveNext()) return;
            Finish(0);
        }
        catch (TestFailed e)
        {
            Debug.LogError("[FR3 TEST] BAŞARISIZ: " + e.Message);
            Finish(1);
        }
        catch (Exception e)
        {
            Debug.LogException(e);
            Finish(1);
        }
    }

    static void Finish(int exitCode)
    {
        Stop();
        if (Application.isBatchMode) EditorApplication.Exit(exitCode);
    }

    static void Log(string message) => Debug.Log("[FR3 TEST] " + message);

    static void Check(bool ok, string message)
    {
        if (!ok) throw new TestFailed(message);
    }

    static float Now => Time.realtimeSinceStartup;

    static IEnumerator Run()
    {
        var helper = UnityEngine.Object.FindObjectOfType<TrajectoryHelperFunctions>();
        var robot = UnityEngine.Object.FindObjectOfType<RealRobotCommunication>();
        Check(helper != null && robot != null, "Sahnede TrajectoryHelperFunctions / RealRobotCommunication yok.");
        Check(helper.baseLink != null && helper.baseLink.name == "fr3_link0",
            "TrajectoryHelperFunctions.baseLink fr3_link0 değil.");
        Transform baseLink = helper.baseLink.transform;
        Transform tcp = baseLink.GetComponentsInChildren<Transform>().FirstOrDefault(t => t.name == "fr3_hand_tcp");
        Check(tcp != null, "fr3_hand_tcp bulunamadı.");

        // 1) Bağlantı
        var ros = ROSConnection.GetOrCreateInstance();
        float end = Now + 15f;
        while ((!ros.HasConnectionThread || ros.HasConnectionError) && Now < end) yield return null;
        Check(ros.HasConnectionThread && !ros.HasConnectionError,
            $"ROS'a bağlanılamadı ({ros.RosIPAddress}:{ros.RosPort}).");
        ros.RegisterRosService<StateServiceRequest, StateServiceResponse>("get_joint_state");
        string status = null;
        ros.Subscribe<StringMsg>("/rampa/execution_status", m => status = m.data);

        // Kol home pozuna otursun.
        end = Now + 8f;
        while (Now < end) yield return null;

        StateServiceResponse state = null;
        ros.SendServiceMessage<StateServiceResponse>("get_joint_state", new StateServiceRequest(), r => state = r);
        end = Now + 10f;
        while (state == null && Now < end) yield return null;
        Check(state != null && state.current_joint_angles.Length == 7, "Robotun eklem açıları alınamadı.");
        Log($"ROS bağlı ({ros.RosIPAddress}). Robotun açıları: {Format(state.current_joint_angles)}");

        // 2) Planlama. Önce robotun soluna, sonra ileriye giden "L": simetrik olmadığı
        // için ters dönmüş bir eksen hemen belli olur. Değerler ROS'un robot ekseninde.
        var rosPoints = new List<Vector3>();
        for (int i = 0; i <= 8; i++) rosPoints.Add(new Vector3(0.45f, -0.10f + 0.025f * i, 0.45f));
        for (int i = 1; i <= 4; i++) rosPoints.Add(new Vector3(0.45f + 0.025f * i, 0.10f, 0.45f));

        // Uygulamadaki gibi dünya koordinatında noktalar (ROS x,y,z = Unity z,-x,y).
        Vector3[] targets = rosPoints.Select(p => baseLink.TransformPoint(new Vector3(-p.y, p.z, p.x))).ToArray();
        Quaternion down = Quaternion.Euler(180, 0, 0);
        DrawTarget(targets);

        var request = new PlannerServiceRequest
        {
            request_type = "poses",
            input_msg = "down",
            joints_input = helper.CurrentJointConfig(),
            pose_list = targets.Select(t => helper.GeneratePoseMsg(t, down)).ToArray()
        };
        for (int i = 0; i < rosPoints.Count; i++)
        {
            PointMsg sent = request.pose_list[i].position;
            float error = Vector3.Distance(rosPoints[i], new Vector3((float)sent.x, (float)sent.y, (float)sent.z));
            Check(error < 0.002f, $"{i + 1}. nokta ROS eksenine yanlış çevrildi: beklenen {rosPoints[i]}, " +
                                  $"gönderilen ({sent.x:F3}, {sent.y:F3}, {sent.z:F3}). Taban eğik olabilir.");
        }

        PlannerServiceResponse plan = null;
        ros.SendServiceMessage<PlannerServiceResponse>("planner", request, r => plan = r);
        end = Now + 60f;
        while (plan == null && Now < end) yield return null;
        Check(plan != null, "Planlama yanıt vermedi.");
        Check(plan.output_msg != "Timeout" && plan.trajectories.Length == targets.Length,
            "Plan bulunamadı, mover terminaline bakın.");
        Log($"Plan tamam: {plan.trajectories.Length} parça.");

        // 3) Unity'deki kolda oynat, çizginin köşelerinde el ucunun yerini ölç.
        var waypoints = new List<double[]>();
        for (int i = 0; i < plan.trajectories.Length; i++)
        {
            var points = plan.trajectories[i].joint_trajectory.points;
            foreach (var point in points)
            {
                helper.SetJointAngles(point);
                end = Now + 0.1f;
                while (Now < end) yield return null;
            }
            waypoints.Add(helper.GetJointAngles(points.Last()));

            if (i != 0 && i != 8 && i != plan.trajectories.Length - 1) continue;
            end = Now + 20f;
            float error = float.MaxValue, tilt = float.MaxValue;
            while (Now < end && (error > PositionTolerance / 4 || tilt > AngleTolerance / 4))
            {
                yield return null;
                Vector3 target = baseLink.TransformPoint(new Vector3(-rosPoints[i].y, rosPoints[i].z, rosPoints[i].x));
                error = Vector3.Distance(tcp.position, target);
                tilt = Vector3.Angle(tcp.up, Vector3.down); // ROS z ekseni = Unity y ekseni
            }
            Log($"Unity'deki kol, {i + 1}. nokta: hedefe uzaklık {error * 1000:F1} mm, eğiklik {tilt:F2}°");
            Check(error < PositionTolerance, $"Unity'deki el ucu hedeften {error * 1000:F0} mm uzakta.");
            Check(tilt < AngleTolerance, $"Unity'deki el aşağı bakmıyor ({tilt:F0}°).");
        }

        // 4) Robotta çalıştır ve gerçekten oraya gittiğini doğrula.
        status = null;
        robot.setJointAngles(waypoints);
        robot.ApproveTrajectory();
        Log("Robota gönderildi, RViz'de hareket etmeli...");
        end = Now + 120f;
        while (status == null && Now < end) yield return null;
        Check(status != null, "Robottan sonuç gelmedi (/rampa/execution_status).");
        Check(status == "success", "Robot hareketi tamamlayamadı: " + status);

        state = null;
        ros.SendServiceMessage<StateServiceResponse>("get_joint_state", new StateServiceRequest(), r => state = r);
        end = Now + 10f;
        while (state == null && Now < end) yield return null;
        Check(state != null && state.current_joint_angles.Length == 7, "Hareketten sonra eklem açıları alınamadı.");
        double[] last = waypoints.Last().Select(turns => turns * 2 * Math.PI).ToArray();
        double worst = last.Zip(state.current_joint_angles, (a, b) => Math.Abs(a - b)).Max();
        Check(worst < JointTolerance, $"Robot son noktada değil (en büyük fark {worst:F3} rad).");
        Log($"Robot son noktada, en büyük eklem farkı {worst:F4} rad.");
        Log("BAŞARILI: Unity > planlama > Unity'deki kol > robot zinciri çalışıyor.");
    }

    static string Format(double[] values) => string.Join(", ", values.Select(v => v.ToString("F2")));

    // Hedef çizgiyi yeşil göster ve Scene görünümünü robota çevir.
    static void DrawTarget(Vector3[] points)
    {
        var line = new GameObject("FR3 test hedefi").AddComponent<LineRenderer>();
        line.material = new Material(Shader.Find("Sprites/Default"));
        line.startColor = line.endColor = Color.green;
        line.startWidth = line.endWidth = 0.005f;
        line.positionCount = points.Length;
        line.SetPositions(points);
        if (SceneView.lastActiveSceneView != null)
            SceneView.lastActiveSceneView.Frame(new Bounds(points[0], Vector3.one * 1.5f), false);
    }
}

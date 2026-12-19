using RosMessageTypes.Geometry;
using RosMessageTypes.Ur10Mover;
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using System.Linq;
using RosMessageTypes.Trajectory;
using TMPro;
using System;


public class TrajectoryHelperFunctions : MonoBehaviour
{
    public Slider[] Sliders;

    public ArticulationBody baseLink;
    private const float k_JointAssignmentWait = 0.1f;

    public TMP_Text debugText;

    public float OFFSET = 0f;
    public double[] CurrentJointConfig()
    {
        double[] joints = new double[Sliders.Length] ;

        for (var i = 0; i < Sliders.Length; i++)
        {
            joints[i] = Sliders[i].value * 360 * Mathf.Deg2Rad;
        }

        return joints;
    }

    public PoseMsg GeneratePoseMsg(Vector3 pose, Quaternion orientation, bool isTrainingSet = false)
    {   
        // debugText.text += "baseLink:  " + orientation.eulerAngles + "\n";
        Debug.Log("RUNTIME baseLink.eulerAngles: " + baseLink.transform.eulerAngles);
        Debug.Log("RUNTIME baseLink LOCAL rotation: " + baseLink.transform.localEulerAngles);

        Vector3 direction = pose - baseLink.transform.position;

        // Create a rotation quaternion around the pivotPoint
        Quaternion baseReverseRotation = Quaternion.Euler(0, -baseLink.transform.eulerAngles.y, 0);
        // Rotate the direction vector
        Vector3 rotatedDirection = baseReverseRotation * direction;

        // debugText.text += "y angle: " + baseLink.transform.eulerAngles.y + "\n";

        Quaternion rotatedOrientation = baseReverseRotation * orientation;

        // debugText.text += "rotatedOrientation:  " + rotatedOrientation.eulerAngles + "\n";

        if (isTrainingSet)
        {
            return new PoseMsg
            {
                position = rotatedDirection.To<FLU>(),
                orientation = rotatedOrientation.To<FLU>()
            };
        }

        Vector3 rotatedDirectionWithOffset = TranslatePointInReverseDirection(rotatedDirection, rotatedOrientation, OFFSET);

        return new PoseMsg
        {
            position = rotatedDirectionWithOffset.To<FLU>(),
            // orientation = orientation.To<FLU>()
            orientation = rotatedOrientation.To<FLU>()
        };
        
    }

    public Vector3 TranslatePointInReverseDirection(Vector3 point, Quaternion orientation, float distance)
    {
        // reverse the direction of orientation, and multiply it by the distance to get the new point
        
        Vector3 direction = orientation.normalized * Vector3.up;
        Vector3 reversedDirection = -direction * distance;
        return point + reversedDirection;
    }


    public void SetJointAngles(JointTrajectoryPointMsg t)
    {
        SetSliders(GetJointAngles(t));
    }


    // Joint angles of a trajectory point in slider units (1 = one full turn).
    public double[] GetJointAngles(JointTrajectoryPointMsg t)
    {
        return t.positions.Select((radians, i) => i < Sliders.Length
            ? ToSliderTurns(radians, Sliders[i].minValue, Sliders[i].maxValue)
            : radians / (2 * Math.PI)).ToArray();
    }

    // Converts radians to turns, adding or removing a full turn only when that brings
    // the angle into (or closer to) the joint's own range. A fixed -180..180 wrap does not
    // work for the FR3: joint 6 moves between 25 and 265 degrees.
    private static double ToSliderTurns(double radians, double min, double max)
    {
        double turns = radians / (2 * Math.PI);
        double best = turns;
        double bestError = Math.Max(0, Math.Max(min - turns, turns - max));
        foreach (double candidate in new[] { turns - 1, turns + 1 })
        {
            double error = Math.Max(0, Math.Max(min - candidate, candidate - max));
            if (error < bestError)
            {
                best = candidate;
                bestError = error;
            }
        }
        return best;
    }

    public void SetSliders(double[] jointAngles)
    {


        for (var i = 0; i < Sliders.Length; i++)
        {
            Sliders[i].value = (float)jointAngles[i];
            
        }
    }
    
}

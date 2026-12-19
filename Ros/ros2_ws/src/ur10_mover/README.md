# ur10_mover (ROS 2 Jazzy, Franka Research 3)

Unity'nin planlama, çalıştırma ve gripper isteklerini karşılar. Paket adı, Unity
servisleri `ur10_mover/...` olarak aradığı için korunmuştur.

## Derleme
Docker ortamı ve çalıştırma adımları için `Ros/ros2_ws/README.md`. Kendi kurulumunuzda:

    source ~/franka_ros2_ws/install/setup.bash   # franka_ros2 (jazzy) + ros_tcp_endpoint (main-ros2)
    cd <repo>/Ros/ros2_ws && colcon build --symlink-install
    source install/setup.bash

## Çalıştırma
1. Robot: `ros2 launch franka_fr3_moveit_config moveit.launch.py robot_ip:=dont-care use_fake_hardware:=true`
2. Sunucu: `ros2 launch ur10_mover mover.launch.py` (Unity köprüsüyle: `unity:=true`)
3. Deneme: `ros2 run ur10_mover test_draw.py --execute`

Sahte robotta Franka'nın `fr3_ros_controllers.yaml` dosyasında `command_interfaces`
değeri `position` olmalı. Gerçek robotta özgün `effort` ayarı kullanılır.

## ROS 1 sürümünden farklar
- "poses" isteğinde yolun en az %99'u planlanamazsa istek reddedilir (`min_fraction`).
  Canlı el takibinde ekibin %30 sınırı korunur (`min_fraction_realtime`).
- Zamanlama hesaplanamazsa veya yol çarpışmalıysa kol hiç oynatılmaz.
- Unity'nin 2*pi kaydırdığı eklem açıları düzeltilir, limit dışı olanlar reddedilir.
- Hedef nokta flanş değil, parmak uçlarının arasıdır (`fr3_hand_tcp`).
- Hareket bitince kolun gerçekten hedefe ulaştığı kontrol edilir.
- `GetTrainingDataService` alanı ROS 2 kuralı gereği `trajectory_list` oldu.

ML betikleri (`ur10_ProMP.py` vb.) henüz taşınmadı.

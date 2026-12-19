# RAMPA - Franka Research 3 (ROS 2 Jazzy)

xArm (ROS 1, `Ros/catkin_ws`) kurulumuna dokunulmadı. FR3 tarafı bu klasörde.

- `src/ur10_mover`: RAMPA hareket sunucusu (Unity servisleri: `planner`, `get_joint_state`,
  `execute`, `discard`, `gripper`). Ayrıntılar paketin README'sinde.
- `docker/`: sahte robotla çalışmak için tarayıcı masaüstlü Jazzy ortamı
  (franka_ros2 `jazzy` dalı + libfranka + ros_tcp_endpoint `main-ros2`).

## Sahte robotla çalışma (Docker)

Bilgisayarda (bu klasörün `docker/` alt klasöründe):

    docker compose up -d --build     # ilk derleme uzun sürer (libfranka + franka_ros2)

Tarayıcıdan masaüstünü açın: http://localhost:6081 . Oradaki terminalde:

    cd ~/ros2_ws
    colcon build --symlink-install
    source install/setup.bash

Terminal 1 (sahte FR3 + MoveIt + RViz):

    ros2 launch franka_fr3_moveit_config moveit.launch.py robot_ip:=dont-care use_fake_hardware:=true

Terminal 2 (RAMPA sunucusu + Unity köprüsü, port 10000):

    ros2 launch ur10_mover mover.launch.py unity:=true

Unity olmadan deneme (Terminal 3):

    ros2 run ur10_mover go_home.py
    ros2 run ur10_mover test_draw.py --execute

Unity: Robotics > ROS Settings'te protokol **ROS2**, ROS IP bilgisayarın IP'si, port 10000.

Gözlüksüz Unity denemesi: Terminal 1 ve 2 açıkken Unity menüsünden **RAMPA > FR3 çizim testi**.
Hazır bir çizgiyi planlatır, Unity'deki kolda ve sahte robotta oynatır; sonuç Console'da
`[FR3 TEST]` satırlarındadır. Gerçek robot bağlıyken kullanmayın.

Notlar:
- İmaj yalnızca sahte robot içindir: `fr3_ros_controllers.yaml` içinde kol denetleyicisi
  `effort` yerine `position` arayüzüne çevrilir. Sahte robotta gripper yoktur; `gripper`
  servisi "simulation" yanıtı verir.
- `src/` klasörü konteynere bağlıdır; kodu Windows'ta düzenleyip konteynerde derleyin.
  Konteyner silinirse `colcon build` tekrar çalıştırılmalı.

## Gerçek robot (sonra)

Docker Desktop ve sanal makineler FCI'ın 1 kHz bağlantısı için uygun değil. Gerekenler:
- PREEMPT_RT çekirdekli, doğrudan kurulu Ubuntu 24.04 + ROS 2 Jazzy bilgisayar.
- franka_ros2'nin özgün `effort` ayarı (yukarıdaki değişiklik yapılmadan).
- Robotun sistem sürümüyle (Desk: 5.10.0) uyumlu libfranka sürümü.
- Desk'te: Watchman güvenlik ayarlarının yeniden doğrulanması, Franka Hand'e güç,
  FCI'ın etkinleştirilmesi, montaj yönü (Non-upright Arm Mounting kurulu).

Komut:

    ros2 launch franka_fr3_moveit_config moveit.launch.py robot_ip:=<ROBOT_IP>
    ros2 launch ur10_mover mover.launch.py unity:=true

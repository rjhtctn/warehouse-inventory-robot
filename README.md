# ROS 2 ve Gazebo ile Otonom Depo Robotu

BIMU4101 final projesi. Robot SLAM Toolbox ile harita üretir. Kayıtlı harita modunda Map Server ve AMCL çalışır. Nav2, NavFn A* ve DWB ile üç istasyonu sırayla ziyaret eder.

## Kurulum ve derleme

Doğrulama ortamı Windows 11 üzerinde WSL2, Ubuntu 26.04 LTS, ROS 2 Lyrical ve Gazebo Jetty. RViz için çalışan bir grafik oturumu gerekir. Aşağıdaki adımlar Ubuntu'da ROS 2 Lyrical paket deposunun önceden tanımlandığını varsayar. Proje kökü beş paketi içeren `src/` dizininin üstüdür. Örneklerde bu dizin `~/mobile_robot_ws` olarak kullanılıyor.

Yerel ortamda kurulu paketler ve paket bildirimleri temel alınmıştır. Temiz bir Ubuntu kurulumunda paket kurulumu ayrıca sınanmadı.

~~~bash
sudo apt update
sudo apt install ros-lyrical-desktop ros-lyrical-ros-gz ros-lyrical-ros-gz-image \
  ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-slam-toolbox \
  ros-lyrical-xacro ros-lyrical-rqt-tf-tree ros-lyrical-rviz-imu-plugin \
  ros-lyrical-teleop-twist-keyboard python3-colcon-common-extensions \
  python3-pytest python3-opencv python3-numpy python3-yaml qt6-base-dev
~~~

Önceki derlemenin ortamını yüklemeden yeni bir terminal açın. Değişikliklerden sonra yeniden derleyin. `--base-paths src` seçeneği yalnızca proje paketlerini tarar.

~~~bash
cd ~/mobile_robot_ws
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src
source install/local_setup.bash
colcon test --base-paths src --return-code-on-test-failure
colcon test-result --verbose
~~~

Son doğrulamada beş paket derlendi ve 89 test geçti. `warehouse_robot_description` robotu, `warehouse_robot_sim` dünyayı ve köprüyü, `warehouse_robot_control` komut denetimini, `warehouse_robot_interfaces` özel mesajları sağlar. Başlatıcılar, parametreler, RViz yapılandırmaları, kayıtlı harita ve görev araçları `src/warehouse_robot_navigation/` altındadır.

## Her terminalde

~~~bash
cd ~/mobile_robot_ws
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=warehouse_live QT_QPA_PLATFORM=xcb
~~~

Aynı senaryonun terminallerinde alan ve bölüm aynı olmalıdır. Bir seferde tek simülasyon çalıştırın. Her senaryoyu ayrı bir oturumda başlatın. A terminali açık kalır. Varsayılan olarak RViz açıktır. Gazebo arayüzü için başlatıcıya `gui:=true`, kamera için `camera:=true` eklenebilir. Grafik kullanmadan test etmek için `rviz:=false` ekleyin.

## 1. Haritalama

A terminalinde aşağıdaki komutu çalıştırın.

~~~bash
ros2 launch warehouse_robot_navigation mapping.launch.py
~~~

RViz'de harita ve lazer göründüğünde B terminalinde kısa rotayı başlatın.

~~~bash
python3 -u src/warehouse_robot_navigation/tools/mapping_survey.py --short
~~~

Tam rota için yeni bir haritalama oturumunda komutu `--short` olmadan çalıştırın. Bu sabit rotaya kasa eklemeyin. Kısa rota yalnızca haritanın oluşumunu gösterir. Deney haritasını korumak için ayrı bir dizine kaydedin. Haritalama çalışırken B terminalinde aşağıdaki komutlar PGM ve YAML oluşturur.

~~~bash
OUT=$(mktemp -d)
ros2 run nav2_map_server map_saver_cli -f "$OUT/warehouse" --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0
ls "$OUT"
~~~

Lokalizasyon ve navigasyon, projeyle gelen `maps/warehouse_final.yaml` ve `warehouse_final.pgm` dosyalarını kullanır. Bu dosyaların üzerine yazmayın.

## 2. Kayıtlı harita ve yanlış başlangıç pozu

A terminalinde aşağıdaki komutu çalıştırın. Bu modda SLAM kapalıdır.

~~~bash
ros2 launch warehouse_robot_navigation localization.launch.py x:=-8.4 y:=-4.4 yaw:=1.570796
~~~

AMCL etkinleştiğinde B terminalinde ilk tahmini gönderin. Parçacık bulutunu gözleyin, sonra hareketi başlatın.

~~~bash
ros2 run warehouse_robot_navigation set_initial_pose -4.90 -4.13 1.88
python3 -u src/warehouse_robot_navigation/tools/localization_motion.py
~~~

RViz'de lazer ile duvarların uyumunu ve parçacıkların yakınsamasını izleyin. Benzer koridorlarda yanlış yakınsama olabilir. Robot dururken doğru bölgeye yakın bir tahmin vermek için RViz'deki 2D Pose Estimate aracını kullanın.

## 3. Üç hedef

Yeni oturumda A terminalinde aşağıdaki komutu çalıştırın.

~~~bash
ros2 launch warehouse_robot_navigation navigation.launch.py
~~~

B terminalinde AMCL etkinleşince ilk komutu, Nav2 etkinleşince ikinciyi çalıştırın.

~~~bash
ros2 run warehouse_robot_navigation set_initial_pose 0.057 0.030 0.010
ros2 run warehouse_robot_navigation goal_sequence --sequence warehouse_tour --pause 3
~~~

Depolama, bakım ve şarj hedefleri arasında pozu sıfırlamayın. Her hedef için `SUCCEEDED`, sonunda `Sequence complete` beklenir. Global A* plan, DWB local plan, Global costs ve Local costs katmanlarını izleyin.

## 4. Yeni kasa ve bağımsız yerel kaçınma

Yeni oturumda A terminalinde aşağıdaki komutu çalıştırın.

~~~bash
ros2 launch warehouse_robot_navigation navigation.launch.py local_avoidance_demo:=true
~~~

B terminalinde AMCL etkinleşince başlangıç pozunu verin. Nav2 etkinleşince kasa aracını hazırlayın.

~~~bash
ros2 run warehouse_robot_navigation set_initial_pose 0.057 0.030 0.010
ros2 run warehouse_robot_navigation warehouse_cargo spawn --x 0.20 --y 0.32 --yaw 0.7853981634 --after-plan
~~~

`Armed. Send the corridor goal now.` çıktıktan sonra 90 saniye içinde C terminalinde hedef gönderin.

~~~bash
ros2 run warehouse_robot_navigation goal_sequence --timeout 65 corridor
~~~

Global plan yeni kasaya göre değişmez. Yerel costmap ve DWB yolunu izleyin. Robot durduktan sonra kasayı B terminalinden kaldırın.

~~~bash
ros2 run warehouse_robot_navigation warehouse_cargo remove
~~~

Normal yeniden planlama deneyi için yeni bir oturumda 3. bölümdeki başlatıcıyla aynı başlangıç pozunu kullanın. Üçlü turu başlatmayın. Kasa komutunu aşağıdakiyle değiştirip aynı koridor hedefini gönderin ve sonunda kasayı kaldırın. Bu profilde iki costmap de lazerden güncellenir.

~~~bash
ros2 run warehouse_robot_navigation warehouse_cargo spawn --x 0.20 --y 0.20 --after-plan
~~~

## Durdurma ve tanılama

Hareket sürerken önce hedef istemcisini veya hareket betiğini Ctrl+C ile durdurun. Robotun durduğunu doğrulayın. Kasa varsa kaldırın. Ardından A terminalinde Ctrl+C kullanın. Navigasyonda `Managed nodes have been shut down` satırını ve süreçlerin kapanmasını bekleyin. Yeni bir oturumu önceki kapanmadan başlatmayın.

~~~bash
ros2 topic echo /clock --once
ros2 topic echo /scan --field header --once --qos-reliability best_effort
ros2 topic echo /drive/cmd_vel --once
ros2 topic echo /odom --field twist.twist --once
ros2 lifecycle get /amcl
ros2 param get /motion_guard use_sim_time
~~~

AMCL sorgusu yalnızca lokalizasyon veya navigasyon modunda kullanılabilir. Tarama veya saat gelmiyorsa önce ortam değişkenlerini denetleyin. Hareket etmiş bir robota başlangıç koordinatını yeniden göndermeyin. Simülasyon saati ROS damgaları için kullanılır. Komut kesilmesi ve süreç zaman aşımı denetimleri monoton saatle çalışır.

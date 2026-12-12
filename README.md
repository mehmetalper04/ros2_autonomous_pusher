# ROS 2 Autonomous Pusher

Gazebo'da diferansiyel sürüşlü, ön tarafında sabit pasif iticisi olan robot; 2D LiDAR + SLAM Toolbox ile haritalama,
kayıtlı harita + AMCL + Nav2 ile navigasyon, RGB kamera ile kırmızı/yeşil/mavi küp algılama ve her küpü aynı renkteki
hedef bölgeye iten tam otonom görev. Tamamen simülasyondur; fiziksel donanım sürücüsü yoktur.

## Yazılım sürümleri (PDF §3 eşleşmesi)

| Bileşen | Sürüm |
|---|---|
| İşletim sistemi | Ubuntu 24.04 LTS |
| ROS 2 | **Jazzy** |
| Gazebo | **Harmonic** (`ros-jazzy-ros-gz`) |
| Diğer | Nav2, SLAM Toolbox, xacro, `cv_bridge`, OpenCV, RViz2 |

Sürümler karıştırılmamıştır (Humble/Fortress kullanılmaz).

## Kurulum ve derleme

```bash
chmod +x *.sh
./install.sh      # apt bağımlılıkları (Ubuntu 24.04 + ROS 2 Jazzy)
./build.sh        # rosdep + colcon build --symlink-install
```

Gazebo penceresi için sistemde çalışan bir OpenGL sağlayıcısı (`libGL.so.1`) gerekir; proje sürücü/Mesa kurmaz.

## Resmî akış

### 1) Haritalama (süreye dâhil değil, teleoperasyon serbest)

```bash
./explore_and_save.sh        # otomatik: Gazebo + SLAM Toolbox + frontier keşfi + harita kaydı
```
veya elle:
```bash
./run_simulation.sh                                   # terminal 1
./run_mapping.sh                                      # terminal 2 (SLAM Toolbox)
ros2 run teleop_twist_keyboard teleop_twist_keyboard  # terminal 3 (robotu gezdir)
./save_map.sh                                         # harita -> src/pushbot_bringup/maps/competition_map.{yaml,pgm}
```
Depoda hazır bir `competition_map` bulunur (`tools/make_maps.py` ile saha geometrisinden üretilmiş, ideal LiDAR
haritası eşdeğeri). Kendi SLAM haritanız kaydedildiğinde bu dosyanın üzerine yazılır. Harita çerçevesinin orijini
robotun başlangıç konumudur (AMCL başlangıç pozu 0,0,0). `reference_map.yaml` ise Gazebo dünya çerçevesindedir.

### 2) Tek komutla otonom görev (8 dk)

```bash
./run_autonomous.sh                         # competition_map.yaml + nav2_params.yaml
./run_autonomous.sh src/pushbot_bringup/maps/reference_map.yaml   # dünya çerçeveli harita (params otomatik seçilir)
```
Sırasıyla: Gazebo + robot → LiDAR/odom bekler → AMCL + Nav2 → görev yöneticisi (yeşil → kırmızı → mavi).
Günlükler `logs/` altındadır. Ctrl+C her şeyi kapatır.

Ayrı terminallerle: `./run_simulation.sh`, `./run_navigation.sh [harita.yaml]`, `./run_task.sh`.
RViz: `rviz2 -d $(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_default_view.rviz`
(`use_sim_time:=true` ile).

## Paketler

- `pushbot_description` – `urdf/pushbot.urdf.xacro`: robot, DiffDrive, LiDAR, kamera, sabit itici.
- `pushbot_bringup` – `worlds/competition_world.sdf`, ROS–Gazebo köprüsü, SLAM/AMCL/Nav2 launch ve parametreleri, haritalar.
- `pushbot_autonomy` – `color_detector`, `odom_tf_broadcaster`, `cmd_vel_mux`, `task_manager`, `coverage_explorer`, `field_geometry`.
- `tools/` – çevrimdışı doğrulama ve harita üretimi (ROS gerekmez).

## Robot (PDF §3)

Şasi 0.40×0.30×0.20 m, tekerlek ⌀0.10 m, iz genişliği 0.30 m, iki tahrikli tekerlek + bir pasif arka denge tekerleği.
`base_link` tekerlek aksı ortasındadır; şasi aksın 0.08 m arkasındadır, böylece ağırlık merkezi tekerlekler ile arka
tekerlek arasında kalır (iticiye yük binince öne yatmaz). LiDAR taraması zeminden **0.25 m**, kamera 0.33 m yükseklikte
ve 0.45 rad aşağı eğimlidir. İtici (plaka + iki kanat) 0.035–0.105 m yüksekliktedir, LiDAR düzleminin altında kalır.
Hız limitleri: 0.8 m/s, 1.5 rad/s (Gazebo DiffDrive'da sınırlandırılmıştır; Nav2 pratikte 0.35 m/s'yi aşmaz).

## Mimari

```
Gazebo (DiffDrive, gpu_lidar, camera) ──ros_gz_bridge──> /scan /odom /camera/image /camera/camera_info /clock
/odom ──odom_tf_broadcaster──> TF odom->base_link          robot_state_publisher: base_link->lidar/camera/…
map_server + AMCL: map->odom        SLAM Toolbox (haritalama sırasında): map->odom
Nav2: controller/behavior -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed ┐
task_manager (itme)  ------------------------------> /cmd_vel_task (öncelikli)  ───┴─> cmd_vel_mux -> /cmd_vel -> DiffDrive
color_detector: /camera/image -> /detections/{red,green,blue} (PointStamped, base_link)
task_manager: Nav2 NavigateToPose (action) + TF + algılama
```

### Görev mantığı (`task_manager.py`, plan `field_geometry.PLAN`)

Küpler 0.18 m olduğundan LiDAR (0.25 m) görmez; Nav2 onları engel saymaz. Bu yüzden her küp için doğrusal itme ayakları
kullanılır: duvar açıklıklarından (x=-0.35 ve x=0.90) geçmek için kırmızı/mavi küpler 3, yeşil küp 1 ayakta itilir.
Her ayak: (1) ara nokta/yaklaşma poseuna Nav2 ile git (küpün arkasında, 0.45 m mesafe), (2) kamera küpü ±25 cm içinde
görürse konumu düzeltir, görmezse sabit saha konumu kullanılır, (3) yerinde dön, (4) 0.12 m/s ile AMCL pozundan
çizgi takibi yaparak it; küp merkezi (itici geometrisinden: taban + 0.235 m) hedefe gelince dur, (5) 0.25 m geri çekil.
Teslim ölçütü: küp merkezi hedef karenin merkezine ±0.21 m içinde (küpün tamamı içeride). Başarısız küp atlanır.
Kamera yalnızca küp itici ile temastayken görünmez (alt kenar görüntü dışında); bu nedenle itme anında poz tabanlıdır.

## Doğrulama (ROS/Gazebo gerekmez)

```bash
python3 tools/validate_plan.py            # rotalar duvarlara/küplere çarpıyor mu?
python3 tools/test_detector_geometry.py   # kamera piksel -> zemin geometrisi
python3 tools/test_mission_logic.py       # tüm görevin kinematik kuru çalıştırması (< 480 s, 3/3 küp)
python3 tools/make_maps.py                # haritaları yeniden üretir
```

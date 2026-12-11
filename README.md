# Otonom Nesne İtme Yarışması — ROS 2 Projesi

Bu workspace, CSE412/BYM412 proje föyündeki sabit 6 m × 4 m yarışma sahası için hazırlanmış simülasyon projesidir.

**Hedef yazılım eşleşmesi:** Ubuntu 24.04 LTS + ROS 2 Jazzy + Gazebo Harmonic. Bu eşleşme, föyde izin verilen seçeneklerden biridir ve Gazebo'nun güncel ROS kurulum belgelerinde önerilen varsayılan eşleşmedir.

## İçerik

- `pushbot_description`: Xacro/URDF diferansiyel sürüşlü robot; tekerlekler, pasif denge tekerleği, sabit itici, 2D LiDAR ve RGB kamera.
- `pushbot_bringup`: sabit parkur SDF dünyası, Gazebo/ROS köprüsü, SLAM Toolbox, Nav2 yapılandırması ve başlangıç referans haritası.
- `pushbot_autonomy`: HSV tabanlı kırmızı/yeşil/mavi küp algılama, odometri TF yayını ve Nav2 + kontrollü itme görev yöneticisi.
- `install_ubuntu.sh`: gerekli Ubuntu/ROS/Gazebo bağımlılıklarını kuran betik.
- `build.sh`, `run_*.sh`, `save_map.sh`: derleme, simülasyon, haritalama, harita kaydetme, navigasyon ve otonom görevi çalıştırma betikleri.

## Hızlı kurulum

Ubuntu 24.04 üzerinde proje klasöründe:

```bash
chmod +x *.sh
./install_ubuntu.sh
./build.sh
```

Kurulum betiği ROS 2 Jazzy, Gazebo Harmonic için `ros-jazzy-ros-gz`, Nav2, SLAM Toolbox, Xacro, cv_bridge, OpenCV ve derleme araçlarını yükler. Sistem Ubuntu 24.04 değilse betik güvenlik için kurulumu durdurur.

## Hızlı çalıştırma

Her komut ayrı bir terminalde çalıştırılabilir. İlk terminal:

```bash
./run_simulation.sh
```

İkinci terminalde, **önce haritalama**:

```bash
./run_mapping.sh
```

Üçüncü terminalde robotu klavyeyle gezdirin (yalnızca haritalama / hazırlık aşamasında):

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Harita yeterli kapsama ulaştığında dördüncü terminalden kaydedin:

```bash
./save_map.sh
```

Bu komut `src/pushbot_bringup/maps/competition_map.yaml` ve `.pgm` dosyalarını üretir. Ardından SLAM terminalinde `Ctrl+C` ile SLAM düğümünü durdurabilirsiniz. Gazebo açık kalabilir.

Yeni terminalde Nav2'yi başlatın. Varsayılan olarak SLAM Toolbox ile kaydettiğiniz
`competition_map.yaml` haritası kullanılır:

```bash
./run_navigation.sh
```

Bu harita SLAM başlatılırken robotun başlangıç pozunu yaklaşık `(0, 0)` kabul eden
map koordinat sistemindedir; AMCL başlangıç pozu buna göre ayarlanmıştır. Paketle gelen
sentetik referans haritayı ayrıca denemek için:

```bash
./run_navigation.sh src/pushbot_bringup/maps/reference_map.yaml
```

`run_navigation.sh`, `reference_map.yaml` seçildiğinde dünya koordinatlarıyla uyumlu
ayrı AMCL parametre dosyasını otomatik seçer. Kendi haritanızın YAML/PGM dosyalarını
`save_map.sh` ile ürettikten sonra görev başlatılmalıdır.

Nav2 tamamen aktif olduğunda otonom görev:

```bash
./run_task.sh
```

**Not:** Hızlı deneme için `run_navigation.sh` varsayılan olarak projeyle gelen `reference_map.yaml` haritasını kullanır. Föyde istenen teslim akışında SLAM Toolbox ile kendi haritanızı oluşturup `save_map.sh` ile kaydedin; ardından `./run_navigation.sh src/pushbot_bringup/maps/competition_map.yaml` biçiminde kaydettiğiniz haritayı verin.

## Parkur ve robot ölçüleri

- Saha: 6.0 × 4.0 m; orijin merkezde; +X sağa, +Y yukarı.
- Robot başlangıcı: (-2.4, -1.4), yaw=0.
- Kırmızı küp: (-1.6, 1.2); yeşil: (-1.6, 0.0); mavi: (-1.6, -1.2).
- Hedefler: (2.35, 1.2), (2.35, 0.0), (2.35, -1.2); her biri 0.60 × 0.60 m.
- Küpler: 0.18 m kenar; robot şasisi: 0.40 × 0.30 × 0.20 m; tekerlek çapı 0.10 m; tekerlek merkezleri arası 0.30 m.
- LiDAR düzlemi zeminden 0.25 m; küp yüksekliği 0.18 m olduğundan küpler 2D taramada statik engel olarak görünmez.
- Nav2 hızları bu projede güvenli varsayılanlarla daha düşük tutulmuştur; föydeki 0.8 m/s ve 1.5 rad/s sınırlarını aşmaz.

## ROS 2 veri akışı

| Arayüz | Tip | Amaç |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Gazebo diferansiyel sürüş komutu |
| `/odom` | `nav_msgs/Odometry` | Gazebo odometrisi |
| `/tf` | TF | `odom → base_link` odom TF'si ve robot sabit eklemleri |
| `/scan` | `sensor_msgs/LaserScan` | 2D LiDAR |
| `/camera/image` | `sensor_msgs/Image` | RGB kamera |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Kamera kalibrasyonu |
| `/detections/red`, `/detections/green`, `/detections/blue` | `geometry_msgs/PointStamped` | Kameradan çıkarılan küp merkezinin `base_link` içindeki yaklaşık konumu |
| `navigate_to_pose` | Nav2 action | Yaklaşma pozlarına otonom navigasyon |

`odom_tf_broadcaster` Gazebo'nun `/odom` verisinden `odom → base_link` dönüşümünü üretir. `robot_state_publisher`, Xacro'dan robot bağlantı TF'lerini yayınlar. SLAM Toolbox haritalama sırasında `map → odom`, AMCL ise harita tabanlı localization sırasında `map → odom` dönüşümünü sağlar.

## Otonom görev mantığı

Görev yöneticisi üç rengin her biri için küpün başlangıç koordinatını kullanarak küpün arkasındaki yaklaşma pozuna Nav2 ile gider. Görev başında, robotun bilinen yarışma başlangıç pozu `(-2.4, -1.4, 0)` ile TF üzerinden okunan `map → base_link` pozu karşılaştırılır ve dünya-koordinatı / map-koordinatı arasındaki 2B rijit dönüşüm hesaplanır. Böylece yerel SLAM haritası ve dünya koordinatlarında hazırlanmış referans harita aynı görev koduyla kullanılabilir. Robot göreve başlamadan önce yarışmanın başlangıç pozunda olmalıdır.

Son yaklaşmada HSV tabanlı kamera algılamasıyla küp merkezini düzeltir. Robot, sabit pasif ön iticiyle küpü düşük hızda iter ve algılanan küp merkezini harita koordinatlarında izler. Ara itme noktalarında rota toleransı kullanılır; son hedefte ise 0.60 m × 0.60 m hedef bölgesi ve 0.18 m küp boyutu dikkate alınarak küp merkezinin her iki eksende de hedef merkezine 0.20 m'den yakın olması ve bunun üç taze kamera ölçümüyle doğrulanması gerekir. Görev yöneticisi ayrıca tüm görev için 480 saniyelik bir toplam süre sınırı uygular.

Hız komutları ayrı kanallarda tutulur: Nav2 `cmd_vel_smoothed`, görev yöneticisi `cmd_vel_task` yayınlar. `cmd_vel_mux` görev komutlarına öncelik verir ve seçilen komutu Collision Monitor girişine (`cmd_vel_mux`) iletir. Collision Monitor `/cmd_vel` yayınlayan tek düğüm olarak kalır; böylece görev itmesi de güvenlik katmanından geçer. Görev komutu kesilirse mux Nav2 komutlarına geri döner; iki kaynağın aynı topic üzerinde yarışması önlenir.

İç duvarlar ve başlangıç küp konumları nedeniyle önce yeşil küp temizlenir. Mavi ve kırmızı küpler önce x=-1.6 doğrusu üzerinde orta geçide taşınır; ardından ortak koridorda x=1.5 noktasına kadar ilerletilir, sağ bölmede kendi hedef Y koordinatına yönlendirilir ve son olarak x=2.35 hedefine itilir. Böylece yeşil hedefte bırakılan küple çarpışacak şekilde aynı hattın sonuna kadar itilmezler. Her itme ayağında yön Nav2 ile yeniden hizalanır. Sağ bölmedeki son yatay itmelerde yaklaşma mesafesi 0.30 m seçilerek şasinin x=0.90 m iç duvarına taşması önlenir; kırmızı küpün üst bölmeye dönüş yaklaşması da x=1.50 m koridorundan yapılır. Robot resmî görev sırasında teleoperasyon kullanmaz.

Algılama derinliği, RGB görüntüsünde küpün bilinen 0.18 m genişliğinden pinhole kamera modeliyle yaklaşık hesaplanır. Bu, simülasyon ve sabit boyutlu küpler için bir yaklaşım yöntemidir; ışıklandırma, kamera açısı ve küpün görüntüde kısmen kapanması algılama doğruluğunu etkileyebilir. Görev yöneticisi algılama güncel değilse itişi durdurur.

## Önemli notlar / doğrulama

SLAM başlatma dosyası, upstream `slam_toolbox/online_async_launch.py` dosyasını kullanır; böylece SLAM Toolbox lifecycle düğümü otomatik configure/activate edilir. Bu paket kaynak kodu ve başlatma yapılandırmalarını sağlar. ROS 2, Gazebo Harmonic ve Nav2 bu çalışma ortamında kurulu olmadığı için burada gerçek Gazebo koşusu/colcon derlemesi yürütülemedi. Ubuntu üzerinde kurulumdan sonra ilk yapılacak doğrulama `./build.sh`, ardından `./run_simulation.sh` ve SLAM/Nav2 akışıdır. Paket içinde sentetik bir referans harita vardır; gerçek simülasyonda SLAM Toolbox ile yeniden haritalama önerilir.

## Klasör yapısı

```text
ros2_autonomous_pusher/
├── install_ubuntu.sh
├── build.sh
├── run_simulation.sh
├── run_mapping.sh
├── save_map.sh
├── run_navigation.sh
├── run_task.sh
└── src/
    ├── pushbot_description/
    ├── pushbot_bringup/
    └── pushbot_autonomy/
```

## Sorun giderme

- `gz sim` açılmıyorsa ekran kartı sürücüsü / OGRE2 render desteğini kontrol edin; GUI'siz sunucu için Gazebo headless yapılandırması gerekebilir.
- Nav2 `navigate_to_pose` action'ı görünmüyorsa `run_navigation.sh` terminalindeki lifecycle düğümlerinin `active` olmasını bekleyin.
- SLAM ile kaydedilmiş `competition_map.yaml` için başlangıç map pozu `(0, 0, 0)`; paket içindeki `reference_map.yaml` için başlangıç dünya pozu `(-2.4, -1.4, 0)` kullanılır. Harita tipine göre `run_navigation.sh` ilgili Nav2 parametre dosyasını seçer.
- `collision_monitor` aktif değilse `nav2_params.yaml` içindeki `collision_monitor` parametrelerini, `/scan` topic'ini ve `/cmd_vel_smoothed → /cmd_vel` komut zincirini kontrol edin.
- Kamera topiclerini `ros2 topic hz /camera/image` ve `ros2 run rqt_image_view rqt_image_view` ile kontrol edin.
- Küp algılaması için `/detections/<renk>` topiclerini `ros2 topic echo` ile kontrol edin.
- Teleop yalnızca SLAM haritalama veya resmî görev başlamadan önceki hazırlık içindir; otonom görev sırasında kullanmayın.


### Build troubleshooting (Ubuntu 24.04 / ROS 2 Jazzy)

`ament_python` is a ROS build type supplied by the ROS installation. Some rosdep database snapshots do not expose it as an OS dependency key, so `build.sh` skips only that key during rosdep resolution; colcon still builds the Python packages normally.

The simulation launch passes `robot_description` explicitly as a string (`ParameterValue(..., value_type=str)`). Xacro diagnostics are logged as warnings rather than causing launch to abort solely because stderr contains a warning. A genuine Xacro/XML error will still result in an invalid robot description and must be fixed.


## Otonom keşif ve haritayı kaydetme

Haritayı klavyeyle sürmeden oluşturmak için:

```bash
./build.sh
./explore_and_save.sh
```

Betik Gazebo'yu, SLAM Toolbox'ı ve LiDAR tabanlı otonom keşif sürücüsünü sırayla başlatır.
Robot engelleri algılayarak ileri gider, önünde engel veya tarama süresi sınırı olduğunda
daha açık tarafa döner. `/map` yayını geldikten sonra keşif süresi boyunca harita
güncellenir ve `competition_map.yaml` / `competition_map.pgm` dosyalarına kaydedilir.

**Not:** Bu ilk sürüm Nav2 frontier hedeflemesi değil, LiDAR tabanlı reaktif alan taramasıdır.
İç duvarların oluşturduğu karmaşık koridorlarda tam kapsama garantisi vermez; keşif süresi
ve hızlar `coverage_explorer.py` parametrelerinden ayarlanabilir. Harita kaydedilmeden önce
`/map` yayınının oluşması zorunludur. Ardından yarışma aşamasını kayıtlı haritayla başlatmak
için `./run_navigation.sh src/pushbot_bringup/maps/competition_map.yaml` kullanın.

## Cube detector update (v3)

The RGB detector now treats HSV color as a candidate mask only. It rejects thin
colored field/target borders using bounding-box aspect ratio, fill ratio,
convex-hull solidity and minimum pixel dimensions, then requires a spatially
stable candidate across three consecutive camera frames before publishing a
cube centre. This prevents the blue target outline from being treated as the
blue cube. A visual diagnostic stream is available at
`/camera/detections/debug`; open it in `rqt_image_view` to see accepted cube
candidates and their confirmation count. If a cube is outside the camera
field of view, no detection is intentionally published.

After rebuilding, inspect the debug stream and detections while the robot is
at the cube approach pose. Camera calibration and the physical camera angle
must still be verified in Gazebo; this environment cannot run ROS 2/Gazebo.

### Nav2 Jazzy: docking server intentionally disabled

The competition task does not include charging-dock operations. The navigation
bringup therefore uses the package-local `navigation_no_docking.launch.py`
instead of Nav2's stock `navigation_launch.py`. It starts the standard
controller, smoother, planner, behavior, BT navigator, waypoint follower,
velocity smoother, and collision monitor, but deliberately does not launch
`opennav_docking` or add `docking_server` to the navigation lifecycle manager.
This avoids a startup failure when no charging-dock plugins are configured.

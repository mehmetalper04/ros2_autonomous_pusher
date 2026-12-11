# ROS 2 Autonomous Pusher

ROS 2 Jazzy + Gazebo Harmonic üzerinde çalışan, diferansiyel sürüşlü sanal küp itici robot.
Proje fiziksel robot sürücüsü veya gerçek donanım bağlantısı başlatmaz.

## Gereksinimler

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Gazebo Harmonic (`ros-jazzy-ros-gz`)
- Nav2, SLAM Toolbox, Xacro, `cv_bridge`, OpenCV
- Grafik oturumu için sistemdeki `libGL.so.1` çalışma zamanı kütüphanesi

**Grafik sınırı:** Proje Mesa paketleri, NVIDIA/AMD donanım sürücüleri veya fiziksel robot sürücüleri kurmaz/başlatmaz. Gazebo'nun görüntü oluşturması için sistemde çalışan bir OpenGL sağlayıcısı ve `libGL.so.1` bulunmalıdır. Kurulum betiği `ros-jazzy-ros-base` kullanır; `ros-jazzy-desktop` veya ek Mesa sürücü paketi kurmaz.

## Kurulum ve derleme

```bash
chmod +x ./*.sh
./install_ubuntu.sh
./build.sh
```

Kurulum betiği Ubuntu 24.04 + ROS 2 Jazzy içindir.

## Tek komutla çalıştırma (önerilen)

```bash
./run_autonomous.sh
```

Bu komut sırasıyla:

1. Gazebo Harmonic yarışma dünyasını ve sanal robotu açar.
2. LiDAR ve odometri verisinin geldiğini kontrol eder.
3. Referans haritayla AMCL + Nav2'yi başlatır.
4. Nav2 eylem sunucusu ve AMCL konumu hazır olana kadar bekler.
5. Otonom görev yöneticisini başlatır: yeşil → mavi → kırmızı küp.

Gazebo penceresi açık kalır. Tüm sistemi durdurmak için komut terminalinde `Ctrl+C` kullanın.
Simülasyon ve navigasyon günlükleri `logs/simulation.log` ve `logs/navigation.log` dosyalarına yazılır.

Kendi SLAM haritanızı kullanmak için:

```bash
./run_autonomous.sh src/pushbot_bringup/maps/competition_map.yaml
```

İkinci argümanla farklı Nav2 parametre dosyası da verilebilir:

```bash
./run_autonomous.sh <harita.yaml> <nav2_parametreleri.yaml>
```

## Ayrı çalıştırma (isteğe bağlı)

```bash
# Terminal 1
./run_simulation.sh

# Terminal 2 — hazır referans haritayla
./run_navigation.sh

# Terminal 3 — Nav2 ve AMCL hazır olduktan sonra
./run_task.sh
```

Haritalama yapmak için:

```bash
./run_mapping.sh
# Robotu teleop ile gezdirin, ardından:
./save_map.sh
```

## Navigasyon ve hız komutu mimarisi

- Nav2 controller ve behavior server `/cmd_vel_nav` yayınlar.
- Velocity smoother `/cmd_vel_nav` girişini alıp `/cmd_vel_smoothed` üretir.
- `cmd_vel_mux`, taze görev komutlarına (`/cmd_vel_task`) öncelik verir; aksi durumda yumuşatılmış Nav2 komutunu kullanır.
- Mux'ın tek simülasyon çıkışı `/cmd_vel`'dir.
- Gazebo DiffDrive `/cmd_vel` alır ve `/odom` üretir.
- `odom_tf_broadcaster`, `/odom` üzerinden `odom → base_link` TF'sini yayınlar.
- `robot_state_publisher`, robotun sabit bağlantı TF'lerini yayınlar.
- AMCL `map → odom` dönüşümünü sağlar.

Nav2 Regulated Pure Pursuit kullanır. Costmap footprint'i sabit ön iticiyi de kapsar. Hızlar simülasyonda kontrollü hareket için sınırlandırılmıştır.

## Paketler

- `pushbot_description`: Xacro/URDF robot modeli, Gazebo DiffDrive, LiDAR ve kamera.
- `pushbot_bringup`: dünya, köprüler, SLAM, AMCL ve Nav2 başlatma dosyaları.
- `pushbot_autonomy`: renkli küp algılama, odom TF ve otonom itme görevi.

## Not

Otonom görevün tamamı simülasyon, harita, sensör algılaması ve Nav2 planının başarılı olmasına bağlıdır. Fiziksel ortamda test edildiği iddia edilmez. Görev yöneticisi algılama veya güvenli navigasyon başarısız olduğunda ilgili küpü atlar; tehlikeli biçimde körlemesine itmeye devam etmez.

# Autonomous-Route-Optimization-for-the-Lunar-Surface

Bu proje, Ay yüzeyi benzeri zorlu bir ortamda otonom rota optimizasyonu ve görev yürütme yaklaşımını uçtan uca göstermeyi hedefleyen bir geliştirme ve demo altyapısıdır.

Proje; ROS 2 (Jazzy), Gazebo Sim, Nav2, SLAM Toolbox, ROS-Gazebo bridge katmanı, gerçek zamanlı görev kontrol arayüzü ve ek olarak MATLAB üzerinde A* + spline tabanlı rota planlama gösterimini bir araya getirir.

## Proje Amacı

Temel amaç, bir rover platformunun:

- Simülasyon ortamında güvenli şekilde gezinmesini,
- Harita üretip (SLAM) konum kestirimini sürdürebilmesini,
- Otonom görev akışını yönetebilmesini,
- Operatöre web tabanlı bir Mission Control ekranı üzerinden canlı durum aktarabilmesini,
- Rota planlamayı görsel ve algoritmik olarak açıklayabilmesini

sağlamaktır.

## Öne Çıkan Yetenekler

- Gazebo üzerinde Ay ortamı ve rover modeli ile simülasyon
- ROS 2 düğümleri ile kontrol, sensör akışı ve dönüşüm yönetimi
- Nav2 tabanlı otonom gezinme
- SLAM Toolbox ile haritalama
- WebSocket köprüsü üzerinden canlı telemetri, harita ve olay akışı
- React + Vite tabanlı Mission Control UI
- Görev servisleri:
  - /mission/start
  - /mission/stop
  - /mission/reset_navigation
  - /mission/emergency_stop
- MATLAB scripti ile A* arama + spline yumuşatma + görsel görev animasyonu

## Görsel Anlatım

Bu bölüm, sistemin üç kritik yönünü görsel olarak açıklar: algoritma tarafı, simülasyon algısı ve saha davranışı.

### 1) A* ve Yumuşatılmış Rota Sonucu

Bu görsel, MATLAB tarafında üretilen ham A* yolunun spline ile yumuşatılmış versiyona nasıl dönüştüğünü anlatır. Operasyonel açıdan bu adım, aracın daha az keskin manevra ile daha stabil ilerlemesine yardımcı olur.

![A* ve yumuşatılmış rota](docs/images/a_star_rota_planlama.png)

### 2) Lidar Algısı ve Engel Farkındalığı

Bu görsel, Gazebo ortamındaki lidar algısını ve engel yoğunluğu olan bölgelerde sensör temelli karar üretimini temsil eder. Nav2 ve yerel kaçınma davranışları için kritik veri kaynağıdır.

![Gazebo lidar görünümü](docs/images/gazebo_lidar.png)

### 3) Otonom Rover Görev Koşusu

Bu görsel, roverın Ay yüzeyi benzeri arazide görev akışını sürdürdüğü simülasyon anını gösterir. Haritalama, hedefe yönelim ve görev sürekliliği aynı sahnede takip edilebilir.

![Gazebo otonom rover görünümü](docs/images/gazebo_otonom_rover.png)

## Mimari Genel Bakış

Sistem katmanlı olarak çalışır:

1. Simülasyon katmanı:
- Gazebo simülasyonu (moon.sdf gibi dünya dosyaları)
- Rover modeli ve sensör yayınları

2. Orta katman (ROS-GZ bridge):
- Gazebo topic'lerini ROS topic'lerine dönüştürür
- Örnek: lazer, IMU, odometri, kamera ve TF akışları

3. Otonomi katmanı:
- Nav2 + SLAM + EKF
- Sürekli görev yöneticisi (continuous_nav2_manager.py)
- Engel kaçınma, kurtarma ve acil durdurma davranışları

4. Operasyon katmanı:
- live_bridge.py ile ROS verilerini WebSocket snapshot formatına çevirir
- Mission Control UI bu snapshot verisini canlı izler

## Dizin Yapısı (Özet)

- gz_ws/: Ana ROS 2 çalışma alanı
  - src/ardupilot_gazebo/: Gazebo plugin/model/world içeriği
  - src/rover_bringup/: Launch dosyaları, Nav2/SLAM/EKF konfigürasyonları
  - mission_control_ui/: React arayüz + Python canlı köprü backend
  - run_demo.sh: Tek komutla demo başlatma
  - stop_demo.sh: Güvenli kapatma ve temizlik
- matlab/A_star_optimum_rota_planlama.m: MATLAB üzerinde rota planlama görselleştirmesi

Not: Depoda build/, install/, log/ ve mission_control_ui/node_modules gibi geliştirme çıktıları da yer alıyor.

## Teknoloji Yığını

- ROS 2 Jazzy
- Gazebo Sim (gz sim)
- Nav2 (navigation2, nav2_bringup)
- SLAM Toolbox
- robot_localization (EKF)
- ros_gz_bridge
- Python (rclpy, websockets, Pillow)
- React + TypeScript + Vite
- MATLAB (A* planlama görselleştirme scripti)

## Ön Koşullar

En azından aşağıdaki bileşenlerin kurulu olması beklenir:

- Ubuntu (önerilen: 22.04/24.04, ROS 2 Jazzy ile uyumlu)
- ROS 2 Jazzy
- Gazebo Sim
- colcon
- Node.js ve npm
- Python 3 ve sanal ortam desteği
- MATLAB (matlab/A_star_optimum_rota_planlama.m için)

Proje scriptleri özellikle şu dosya/komutları bekler:

- /opt/ros/jazzy/setup.bash
- gz_ws/install/setup.bash
- gz_ws/.venv/bin/python
- npm, node, ss, pgrep

## Kurulum ve Hazırlık

### 1) Depoyu klonlayın

```bash
git clone https://github.com/asikarastallion/TUA-HACKATHON.git
cd TUA-HACKATHON
```

### 2) ROS çalışma alanını derleyin

```bash
cd gz_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

### 3) UI bağımlılıklarını kurun

```bash
cd mission_control_ui
npm install
```

### 4) Bridge için Python ortamını hazırlayın

live_bridge.py, websockets ve Pillow kullanır. Projede .venv beklenir.

```bash
cd ../
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install websockets pillow
```

Not: rclpy paketleri genellikle ROS kurulumundan gelir. Sanal ortamda ROS ortam değişkenlerini source etmek gerekir.

## Hızlı Başlatma (Önerilen)

Proje, tek komutla çalıştırma için script içerir:

```bash
cd gz_ws
chmod +x run_demo.sh stop_demo.sh
./run_demo.sh
```

Scriptin yaptığı işlemler:

- Ön kontrolleri yapar (dosya, komut, port, çakışan süreç)
- ROS ortamını temiz ve kontrollü şekilde source eder
- full_autonomy.launch.py başlatır
- live bridge başlatır (WebSocket)
- Frontend geliştirme sunucusunu başlatır
- Port dinleme ve snapshot doğrulaması yapar

Başarılı başlatma sonrası tipik erişimler:

- UI: http://127.0.0.1:4173
- Bridge WS: ws://127.0.0.1:8765/ws

## Durdurma

```bash
cd gz_ws
./stop_demo.sh
```

Bu script, süreçleri PID dosyası ve pattern bazlı güvenli şekilde sonlandırır; ayrıca ROS tarafında sorun çıkarabilen paylaşımlı bellek kalıntılarını temizler.

## Ortam Yapılandırması (.env.example)

gz_ws/.env.example dosyasında örnek parametreler bulunur:

- BRIDGE_HOST
- BRIDGE_PORT
- UI_HOST
- UI_PORT
- VITE_MISSION_BRIDGE_URL (opsiyonel)
- VITE_MISSION_BRIDGE_PORT (opsiyonel)

Yerel kullanım için 127.0.0.1, ağdan erişim için 0.0.0.0 yaklaşımı kullanılabilir.

## Launch Akışı (Özet)

- full_autonomy.launch.py:
  - Gazebo (GUI/headless)
  - Nav2 + SLAM yığını
  - continuous_nav2_manager.py
  - kapanışta graceful_shutdown_helper.py

- nav2_prep.launch.py:
  - ROS-GZ bridge
  - statik TF yayıncıları
  - robot_localization EKF

- gz_bridge.launch.py:
  - lazer, imu, odom, tf, kamera, clock eşlemeleri

## Mission Control UI ve Canlı Köprü

mission_control_ui içinde:

- Frontend: React + TypeScript + Vite
- Backend bridge: backend/live_bridge.py

Bridge tarafı:

- ROS topic ve servislerini dinler
- 0.5 sn aralıklarla snapshot yayınlar
- UI komutlarını command_result ile cevaplar

Komut örnekleri:

- start_autonomous_mission
- stop_autonomous_mission
- reset_navigation
- emergency_stop

UI tarafında görülebilen başlıca veri grupları:

- health (ros2, gazebo, map, nav2, odom, sensors, tf, cameras)
- telemetry (hız, yön, poz, hedef durumu)
- map (görüntü, yol, hedef, kapsama)
- events (bilgi, uyarı, hata)

## MATLAB A* Scripti

matlab/A_star_optimum_rota_planlama.m dosyası:

- 100x100 grid üzerinde krater engelleri tanımlar
- A* ile ham yol üretir
- Spline interpolasyon ile yolu yumuşatır
- Aracın yumuşatılmış rota üzerindeki hareketini animasyonla gösterir
- Görsel HUD üzerinden durum mesajları yayınlar

Bu script, ROS/Gazebo akışından bağımsız olarak algoritmik rota planlamayı görsel biçimde sunmak için uygundur.

## Sorun Giderme

1) Port çakışması (8765 veya 4173):
- stop_demo.sh çalıştırın
- Gerekirse pgrep/ss ile çakışan süreçleri kontrol edin

2) ROS paket görünmüyor:
- /opt/ros/jazzy/setup.bash ve gz_ws/install/setup.bash dosyalarını doğru source ettiğinizden emin olun

3) Bridge snapshot alınamıyor:
- gz_ws/.demo_runtime/logs/probe.log dosyasını kontrol edin
- .venv içinde websockets ve pillow paketlerinin kurulu olduğunu doğrulayın

4) Simülasyon çakışması:
- Aynı anda ikinci bir autonomy stack açılmasına karşı launch guard vardır
- Önce stop_demo.sh ile mevcut oturumu kapatın

## Güvenlik ve Operasyon Notları

- emergency_stop komutu mission service üzerinden veya doğrudan cmd_vel sıfırlaması ile aracı durdurur.
- graceful_shutdown_helper kapanışta hedef iptal ve hız kesme adımı uygular.
- Sürekli yöneticide engel kaçınma ve tip hazard (yatma/önden kalkma riski) davranışları bulunur.

## Lisans

Bu depoda birden fazla bileşen ve farklı lisanslar yer alabilir.

- Rover bringup bileşenleri: Apache-2.0
- ardupilot_gazebo bileşeni: LGPL-3.0
- Alt klasörlerdeki lisans dosyalarını ayrıca inceleyin.

## Geliştirme İçin Öneriler

- build/, install/, log/, node_modules ve benzeri çıktıları ayrı bir temizlik politikası ile yönetmek
- Kök seviyede daha kapsamlı bir .gitignore uygulamak
- CI üzerinde temel launch/smoke testleri eklemek
- UI için production build + servisleme adımlarını netleştirmek

---

Bu README, mevcut depo yapısı ve script akışına göre hazırlanmıştır. Proje büyüdükçe özellikle kurulum adımları, bağımlılık listesi ve çalışma profilleri (yerel/ağ/CI) bölümlerinin güncellenmesi önerilir.

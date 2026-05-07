# SENTRİO V1 - WSL ROS 2 Kurulum Rehberi

Bu rehber, sıfırdan bir Windows + WSL (Ubuntu 24.04) bilgisayarına Sentrio ROS 2 ortamını kurmak için hazırlanmıştır.

## 1. Hazırlık (Windows Tarafı)
- WSL'in kurulu olduğundan emin olun (`wsl --install` komutu ile kurulabilir).
- Sentrio kodlarının bulunduğu klasörün yolunu not edin (Örn: `C:\Users\ishak\sentrio-frontend`).

## 2. Otomatik Kurulum Scripti (WSL Tarafı)
Bu proje klasörünün içinde `install_ros2_sentrio.sh` adında bir otomatik kurulum dosyası bulunmaktadır. Bu dosya şunları yapar:
1. Gerekli ROS 2 Jazzy paketlerini kurar.
2. Micro-ROS ajanını indirip derler.
3. Windows'taki kodlarınız ile WSL arasında "Canlı Köprü (Symlink)" kurar. (Yani Windows'ta kod değiştirdiğinizde anında WSL'e yansır).

**Nasıl Çalıştırılır?**
WSL terminalini (Ubuntu) açın ve şu komutları sırasıyla yapıştırın:

```bash
# 1. Windows diskindeki proje klasörüne gidin (Kendi kullanıcı adınıza göre değiştirin)
cd /mnt/c/Users/ishak/sentrio-frontend

# 2. Script'e çalıştırma izni verin
chmod +x install_ros2_sentrio.sh

# 3. Scripti çalıştırın
./install_ros2_sentrio.sh
```

Kurulum yaklaşık 5-10 dakika sürebilir. Bittiğinde sistem tamamen hazır olacaktır.

## 3. Derleme (Build)
Eğer gelecekte `CMakeLists.txt` veya `package.xml` dosyalarında değişiklik yaparsanız, veya yeni bir C++ kodu eklerseniz şu komutla sistemi tekrar derlemelisiniz:

```bash
cd ~/sentrio_ws
colcon build --symlink-install
```
*(Python (.py) dosyalarındaki değişiklikler symlink sayesinde derleme gerektirmez, anında yansır.)*

# Limelight: Sadece Pose Estimation

Limelight 3 yalnızca robotun saha üzerindeki konumunu düzeltmek için kullanılır (MegaTag2).
Otomatik hizalama / tag'e yanaşma **yoktur**.

| Dosya | Ne yapar |
|---|---|
| `LimelightHelpers.java` | Limelight'ın resmi kütüphanesi. **Değiştirmeyin.** |
| `subsystems/Vision.java` | MegaTag2 pose'unu alır, drivetrain'in pose estimator'ına ekler. |

## Limelight ayarları (http://limelight.local:5801, olmazsa 10.90.28.11:5801)

- [ ] Firmware LLOS 2026 veya üstü
- [ ] Team Number 9028, Hostname `limelight` (değişirse `Vision.kLimelightName`'i de değiştir)
- [ ] Pipeline AprilTag / Fiducial, tag family 36h11, 2026 saha haritası yüklü
- [ ] Exposure düşük, tag'ler hareket ederken bulanıksız görünmeli
- [ ] **Kamera konumu (Robot Space Pose) metreyle gerçekten ölçülerek girilmeli.** Yanlışsa pose ve PathPlanner autoları kayar.

## Doğrulama

- [ ] Gyro'yu sıfırla (X veya LB), robotun önü karşı ittifak duvarına baksın.
- [ ] `Vision/HasTarget`, `Vision/TagId`, `Vision/MeasurementAccepted` doğru çalışmalı.
- [ ] `Pose/robotPose` (Field2d) robotun gerçek konumuyla örtüşmeli.

## Vision.java ayarları

- `kMaxTagDistanceMeters` (4 m): daha uzaktaki tag'ler reddedilir.
- `kMaxYawRateDegPerSec` (720): bundan hızlı dönerken ölçüm reddedilir.
- Güven (std dev) mesafe arttıkça düşer; açı her zaman gyro'dan alınır.

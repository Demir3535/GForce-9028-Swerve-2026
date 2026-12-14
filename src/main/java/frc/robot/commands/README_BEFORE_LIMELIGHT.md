# Limelight Auto Align: Kullanmadan Önce Oku

Bu kod, Limelight 3 ile bir AprilTag'in önüne otomatik ve yumuşak şekilde yanaşmayı sağlar.
**Kod tek başına yetmez.** Aşağıdaki adımlar yapılmadan robot yanlış yere gidebilir.
Robotta RB'ye basmadan önce listeyi sırayla bitirin.

## Ne eklendi?

| Dosya | Ne yapar |
|---|---|
| `LimelightHelpers.java` | Limelight'ın resmi kütüphanesi (v1.14, LLOS 2026+). **Değiştirmeyin.** |
| `subsystems/Vision.java` | Limelight'tan MegaTag2 pose'unu alır, drivetrain'in odometrisine ekler. |
| `commands/AlignToTag.java` | Görülen tag'in önüne, tag'e bakacak şekilde, profilli (yumuşak) yanaşır. |
| `RobotContainer.java` | Vision eklendi, komut **RB (sağ bumper)** tuşuna bağlandı. |

**Kullanım:** RB'ye **basılı tut**. Robot Limelight'ın o an gördüğü tag'e yanaşır ve varınca kendisi durur.
**RB'yi bırakmak = acil durdurma.** Hareket anında iptal olur.

---

## 1. Limelight'a erişim

- [ ] Limelight'ı robota bağla: güç (PoE veya 12V) ve Ethernet (radyo veya switch).
- [ ] Robot ağına bağlan, tarayıcıdan `http://limelight.local:5801` adresini aç. Açılmazsa `10.90.28.11:5801` dene.
- [ ] Firmware **LLOS 2026 veya üstü** olmalı. Değilse Limelight Hardware Manager ile güncelle.

## 2. Limelight ayarları (web arayüzü)

- [ ] Settings → **Team Number: 9028**
- [ ] Settings → **Hostname: `limelight`**. Farklı bir isim verirsen `Vision.java` içindeki `kLimelightName`'i de değiştir.
- [ ] IP'yi sabit yap (öneri: `10.90.28.11`).
- [ ] Pipeline tipi **AprilTag / Fiducial** olsun.
- [ ] **2026 saha haritası** (field map) yüklü olsun.
- [ ] Tag family **36h11** olsun, tag boyutu 2026 kurallarına uysun.
- [ ] Exposure'ı düşür, gain'i ayarla. Robot hareket ederken tag'ler net ve bulanıksız görünmeli.
- [ ] **Kamera konumunu (Robot Space Pose) gir.** Ölçüler robot merkezinden alınır, birimi **metre**:
  - **Forward:** merkezden ne kadar önde (gerideyse negatif)
  - **Side:** merkezden sağa/sola kayıklık (işareti arayüzdeki açıklamaya göre gir)
  - **Up:** yerden yükseklik
  - **Pitch:** yukarı/aşağı açı
  - **Yaw:** sağa/sola dönüklük
  - **Roll:** genelde 0
- [ ] ⚠️ **Ölçüleri metreyle gerçekten ölç, tahmin etme.** En kritik adım bu. Yanlış girilirse robot tag'in önüne değil, kaymış bir yere gider.

## 3. Kamera montajı

- [ ] Kamera sağlam monte edilmiş olsun, titremesin. Montaj oynarsa 2. adımdaki konumu yeniden ölç.
- [ ] Kamera robotun **önüne**, tag'leri görecek yükseklik ve açıyla baksın.
- [ ] Lensin önünde kablo, bumper ya da mekanizma olmasın.

## 4. Pose doğrulama (RB'ye basmadan ÖNCE)

- [ ] Kodu deploy et, Elastic veya AdvantageScope'u aç.
- [ ] Robotu tag'li alanda bilinen bir yere koy.
- [ ] **Gyro'yu sıfırla:** robotun önü karşı ittifak duvarına baksın, **X** veya **LB**'ye bas.
  MegaTag2 robotun yönünü gyro'dan alır. Gyro yönü yanlışsa pose da yanlış olur.
  (Önce auto çalıştırıldıysa PathPlanner yönü zaten ayarlar.)
- [ ] `Vision/HasTarget` **true** olmalı, `Vision/TagId` doğru ID'yi göstermeli.
- [ ] `Vision/MeasurementAccepted` **true** olmalı.
- [ ] Field2d'de (`Pose/robotPose`) robot sahada gerçekte nerede duruyorsa orada görünmeli.
  Birkaç santimden fazla fark varsa 2. adımdaki kamera konumuna geri dön.
- [ ] Robotu elle biraz it ve döndür. Pose düzgün takip etmeli, zıplamamalı.

## 5. İlk hizalama testi

- [ ] `AlignToTag.java` içinde `kMaxDriveVelocity` değerini önce **`1.0`** yap.
- [ ] Etrafı boşalt. Robotu tag'e yaklaşık 2 m uzağa, hafif çapraz koy.
- [ ] RB'ye **basılı tut**, parmağın bırakmaya hazır olsun.
- [ ] Kontrol et: doğru tag'e mi gidiyor? Yüzü tag'e dönük mü? Mesafe doğru mu?
- [ ] Dashboard'da `Align/DistanceError`, `Align/AngleErrorDeg` ve `Align/Status` değerlerini izle.

## 6. Ayar (tuning)

Tüm ayarlar `AlignToTag.java` dosyasının en üstünde.

| Belirti | Çözüm |
|---|---|
| Hedefi geçip salınıyor | `kDriveP` / `kRotP` düşür |
| Hedefe yavaş geliyor, son santimlerde takılıyor | `kDriveP` / `kRotP` artır |
| Tag'e çok yakın / çok uzak duruyor | `kDefaultDistanceFromTag` değiştir (robot merkezi ile tag arası, metre) |
| Çok sert hızlanıyor | `kMaxDriveAcceleration` düşür |

- [ ] Her şey düzgünse hızı yavaş yavaş artır: 1.5 → 2.0 → 2.5. Her adımda test et.
- [ ] Farklı açılardan ve farklı tag'lerle dene.
- [ ] **Kırmızı ittifakta** da test et (Driver Station'dan alliance'ı değiştir).

**Sağ/sol hizalama lazım olursa:**
`new AlignToTag(drivetrain, vision, 0.55, 0.16)` tag'in 16 cm sağına yanaşır (sol için negatif değer ver).
Bunu `RobotContainer.java` içinde başka bir tuşa bağlayabilirsin.

## 7. Ekstra (önerilir)

- [ ] Drivetrain için SysId çalıştırıp drive gain'lerini tune et. Hizalama daha hassas olur.
- [ ] PathPlanner `settings.json` içindeki robot kütlesini (`robotMass`) ve MOI'yi gerçek değerlerle güncelle.
- [ ] Limelight'ın ısınmasına dikkat et.

---

### Sorun giderme

- **RB'ye basınca hiçbir şey olmuyor:** `Align/Status` "Tag yok" diyorsa Limelight tag görmüyor. `Vision/HasTarget` değerine ve kamera görüntüsüne bak.
- **Robot alakasız bir yere gidiyor:** Pose yanlış. Önce gyro sıfırlamayı, sonra kamera konumunu kontrol et (4. adım).
- **Robot tag'in önüne gidiyor ama hep birkaç cm kayık:** Kamera konumu ölçüsü hatalı (2. adım).
- **Vision/MeasurementAccepted hep false:** Tag 4 m'den uzakta olabilir ya da robot çok hızlı dönüyor olabilir. Limiti `Vision.java` içindeki `kMaxTagDistanceMeters` ile değiştirebilirsin.

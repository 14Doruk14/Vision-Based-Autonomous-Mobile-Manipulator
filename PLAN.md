# Bitirme planı (11.12.2026 – Mayıs 2027)

İki proje birleşiyor: **MK1 masa kolu** (RobotKol2, asgari katman) + **MK2 rover** (RobotKolV3, hedef katman).
Hız: simülasyon günde ~3 adım (çoğu önceki koddan uyarlama), donanım günde 1–1,5 adım.
**Ara hedef: 20 Ocak'ta çalışan taslak rover.** Teslim ~Mayıs sonu, Mayıs sadece rapor.

💻 laptop/sim · 🏠 donanım başında · ⭐ raporda ölçüm/sonuç

## A. MK1 robot kol, asgari katman (RobotKol2)
| # | İş | Yer | Durum |
|---|---|---|---|
| A1 | 3d Pi ↔ STM32 gerçek UART (`/dev/ttyAMA0`) | 🏠 | ⬜ |
| A2 | 4b Duruş kaydetme (K → CSV) | 🏠 | ⬜ |
| A3 | 6a Servo ↔ model eşlemesi + yeni servo sınırları | 🏠 | ⬜ |
| A4 | 6b Kıskaç açı ↔ açıklık · 6c taban sıfırı, tabla eğimi, kumpas ölçümleri | 🏠 | ⬜ |
| A5 | 7c Bilinen noktalara git + cetvelle hata ⭐ | 🏠 | ⬜ |
| A6 | 8a–8b Camera Module 3, odak/pozlama/beyaz dengesi kilidi + **lens bozulması kalibrasyonu** (dama tahtası, `calibrateCamera` + `undistort`; homografiden önce şart) | 🏠 | ⬜ |
| A7 | 9–10 gerçek kamerayla homografi + tespit ⭐ · **sabit kayma kalibrasyonu** (R2 bulgusu: bilinen yerlerde nesneler, ortalama kameraya-doğru kaymayı ölç ve geri ekle; simde 1,29 → 0,26 mm) · basılı nesne yüksekliğini kumpasla ölç | 🏠 | ⬜ |
| A8 | 11a–11c gerçek kolda görev, hata durumları, başarı oranı ⭐ + **kavrama doğrulama** (kol kalkınca kamerayla: nesne yerde kaldı mı → tekrar dene) | 🏠 | ⬜ |
| A9 | 12c–12d IK servisi, `al_birak` action, rosbag | 💻 | ⬜ |
| A10 | 14a–14e kule dizme, sıra optimizasyonu ⭐ | 💻+🏠 | ⬜ |
| A11 | 13c RL vs IK (500 hedef) ⭐: RL 465/500 (3 mm, 7 ms) · IK çok başlangıçlı Newton 444 → **489/500** (0,002 mm, 0,09 ms) · yol oranı 1,19 vs 1,14 · ulaşılamayan: IK durur, RL en iyi noktadan ort. 45 mm uzakta takılır · kalibrasyon ±3°: IK açık 9,8 mm, IK + 1 düzeltme 0,96 mm, RL ortanca 2,6 mm (başarı %98 → %94) | 💻 | ✅ |
| A11b | 13d RL algoritmaları: SAC, TD3 (aynı 500 hedef + öğrenme hızı), vakit kalırsa SAC + HER; eğitimler arkada | 💻 | ⬜ |
| A11c | 13e IK yöntemleri: DLS / Levenberg–Marquardt (ulaşılamayanda en yakın nokta, P3'e katkı), analitik Jakobiyen (hız); vakit kalırsa arama tablosu, RL + Newton karma | 💻 | ⬜ |
| A12 | RViz görselleştirme (MarkerArray): keşif haritası (sınıf rengi), planlı rota (tur tur), bırakma alanları, o anki durum yazısı; video/sunum için | 💻 | ⬜ |
| A13 | Rover görev action'ı `/topla` (başlat, geri bildirim: durum + alınan sayısı, iptal); A9 ile birlikte | 💻 | ⬜ |

## B. MK2 rover, hedef katman (RobotKolV3)
| # | İş | Yer | Durum |
|---|---|---|---|
| B1 | 4b Zemin homografisi: köşe hatası ort 0,05 mm; küp konumu ham 16–21 mm → yükseklik düzeltmesiyle 1,5–1,6 mm ⭐ | 💻 | ✅ |
| B2 | 4c Yaklaşma düğümü (**C++**, rclcpp) | 💻 | ✅ |
| B3 | 4d Yerden alma, yuvalı sepet (2 bölme × 3 yuva), RViz'de rover + odom | 💻 | ✅ |
| B4 | 4e Oda dünyası: 3×3 m oda, 5 küp + 5 silindir, 2 bırakma alanı (taban ±30°, r 263) + yerde ArUco (id 0, 120 mm, kameradan okundu) | 💻 | ✅ |
| B5 | 4f Keşif: 4 durak × 12 bakış, 217 s, **10/10 nesne, ort. hata 1,3 mm** (en büyük 1,7); ArUco yer 0,2–1,7 mm; dönme merkezi (60, 13) bulgusu (önce ort. 15 mm). Engel → B7 | 💻 | ✅ |
| B6 | 4g Planlama: kapasiteli en kısa rota (alt küme DP + tur içi permütasyon) vs açgözlü: oda 10 nesne **10,75 m vs 11,65 m (%7,7)**, plan 0,2 s; `pi/plan.py`, `pi/adim4g_plan.py`, `goruntuler/plan_kiyas.png` | 💻 | ✅ |
| B7 | 4h Durum makinesi (`toplama_dugumu`): KEŞİF → PLAN → TOPLA → DÖN → BOŞALT. P1 iskelet ✅, P2 TOPLA ✅ (yaklaş + kamerayla ince ayar 260–266 mm, kol ile al: 10/10, 252 s); P3 DÖN ✅ (ArUco ile odometri sıfırlama: yapay 52 mm/2° kayma → 1 mm; dönme merkezli yanaşma: depoda 0,7–4 mm); P4 BOŞALT ✅ (tam görev 10/10 doğru alanda, 355 s, konma sapması 0,5–0,9 mm; sepet tabanı 15 mm: kol 153 mm'de z 23'ün altına inemiyor); P5 depo koridoru ✅ (konmuş nesnelere ve duvara çarpma giderildi; tam görev 10/10, 411 s, konma 0,1–0,3 mm; yerinde dönüşte şasi dönme merkezinden 180 mm savrulur); P6 hata durumları ✅ (kaybolan nesne: 2 deneme, atla, görev sürer: 9/10) | 💻 | ✅ |
| B8 | Ölçüm: planlı vs açgözlü, 3'er tam görev: başarı 30/30 ikisinde; kâğıtta %7,7 → **sürülen yol 13,64 vs 14,18 m (%3,8), süre 404 vs 413 s (%2,1)**; kazanç dönüş yolundan (DÖN 65 vs 81 s), açgözlü TOPLA'da 7 s hızlı; `pi/adim4h_kiyas.py`, `goruntuler/b8_kiyas.png` | 💻 | ✅ |
| B8b | Görüntü (sim) ⭐: **küp yönüne göre yaklaşma** (`minAreaRect` açısı → rover küp yüzüne dik yaklaşır; bileksiz MK2'de taban = bilek) · **klasik şekil sınıflandırma** (köşelilik, dairesellik, `approxPolyDP`; şu an sınıf yer gerçeğinden) = B9'un taban çizgisi | 💻 | ✅ 18.12: zemine düzleştirilmiş üst yüz, 180 görüntüde şekil 180/180 (piksel uzayında MK1 yöntemi 109/180), küp açısı ort 0,10° en kötü 2,0° (`pi/adim4j_sekil.py`). P3: sınıf kameradan (keşifte oy, 10/10); küp yüzüne dik yaklaşma (`hizali_dur`, dönme merkezi hedeflenir, eşik 8°): tam görevde alış anında kıskaç–küp farkı 14–42° → **≤ 0,7°** (tek turda), 10/10, 488 s (hizalamasız ~406 s) |
| B9 | 4i YOLO 2 sınıf, Gazebo otomatik etiket, klasikle kıyas ⭐ + **alan rastgeleleştirme** (zemin dokusu, ışık, renk tonu, kamera açısı) + **ışık dayanıklılığı testi** (Gazebo ışığı değişirken tespit; gerekirse ArUco beyazından beyaz dengesi) | 💻 | ✅ 18.12: P1–P7: Gazebo yer gerçeğinden otomatik etiket (`pi/yolo_etiket.py`, 3B köşe izdüşümü), eğitim 600 rastgele duruş (510 train / 90 val), test = B8b 180. YOLO11n CPU'da 60 epoch 1,3 sa. Test: P 0,999 R 1,000 mAP50 0,995 mAP50-95 0,988; hedef sınıfı **klasik 180/180 9,6 ms, YOLO 180/180 22,6 ms** (laptop CPU). **P8** (5 zor koşul × 180 görüntü: los, yan ışık, desenli zemin, soluk, yeni renk; `ros2/kol3_ros/worlds/p8_varyantlar.py`): hedef sınıfı doğru **klasik 475/1080 (%44), YOLO 1068 (%98,9), YOLO-R 1080 (%100)**, hayalet hepsinde 0. YOLO-R = alan rastgeleleştirme (8 rastgele dünyadan +600 görüntü; 1020 train / 180 val), GPU'da 7 dk. Klasik test önce cömertti (hedef yeri biliniyordu), keşif yoluna çevrildi: desenli zemin 180 → 54. `pi/adim4i_kiyas.py`. Sınır: test koşulları rastgele aralıkların içinde; gerçek sınav A7 |
| B10 | 4j YOLO çıkarım düğümü (**C++**, Pi 5) + hız kıyası ⭐ | 💻+🏠 | 🟡 25.12 laptop kısmı ✅: `kol3_cpp/yolo_dugumu` (ONNX Runtime) `/rover_kamera` → `/yolo/tespitler`; Python ile 180/180 aynı sayı ve sınıf, kutu farkı en çok 0,49 px. 4'er iş parçacığında düğüm içi 26–29 ms, ROS gidiş-dönüş 48,8 ms, Python (ROS yok) 23,6 ms: C++ hız kazandırmıyor, ikisi de ONNX Runtime (`pi/adim4j_hiz.py`). Kalan: Pi 5'te hız 🏠, göreve bağlama (görev hâlâ klasik yöntemle) |
| B11 | MK2 baskı → montaj, aşağı L kıskaç ara parçası | 🏠 | 🟡 baskı |
| B12 | MG996R ayrı 5 V, STM32'de MK2 sınırları + eşleme + **watchdog**: STM32 500 ms komut almazsa servoları durdur | 🏠 | ⬜ |
| B13 | Şasi + enkoderli motorlar, STM32 enkoder/PWM, `V,sol,sag`, odometri + **watchdog** motorlar için + **acil durdurma düğmesi** (motor gücünü fiziksel keser) | 🏠 | ⬜ |
| B14 | ToF, ArUco, kamera direği + gerçek zemin homografisi + rover kamerasında lens kalibrasyonu | 🏠 | ⬜ |
| B15 | Gerçek görev uçtan uca, sim vs gerçek ⭐ + kavrama doğrulama | 🏠 | ⬜ |

## R. Rapor hazırlığı (sonuçlar var, toparlanacak)
| # | İş | Ne zaman | Durum |
|---|---|---|---|
| R1 | **Hata bütçesi** ⭐: konum hatasını kaynaklara ayır (homografi 0,05, paralaks 1,5, odometri 0–2, ArUco 0,2–1,7 mm, kol kalibrasyonu, servo boşluğu); gerçekte aynı tablo → sim/gerçek kaynak kaynak kıyas | sim kısmı şimdi, gerçek B15 sonrası | ⬜ |
| R2 | **Duyarlılık analizi**: kamera yüksekliği ±5 mm, eğim ±1°, dönme merkezi vb. yanlış ölçülürse hata ne olur (sim betiği); montajda dikkat edilecek ölçüler | donanımdan önce | ✅ 18.12 (`pi/r2_duyarlilik.py`): kamera konumu ±10 mm → hata en çok 3,0 mm (duyarsız); nesne yüksekliği en duyarlı (~1 mm/mm, +2 mm → en kötü 4,9). Bulgu: 1,3 mm hatanın tamamı kameraya doğru sabit kayma (yana 0) → kalibrasyonla 0,26 mm (A7). Eğim analiz edilmedi: homografi zeminden ölçüldüğü için eğim H'nin içinde |
| R3 | **Mimari + durum diyagramları**: düğüm/topic şeması (`rqt_graph` + temiz çizim), durum makinesi geçişleri | sim akşamları | ⬜ |
| R4 | **Tek komutla başlatma**: rover açılınca tek launch | B15'ten önce | ⬜ |
| R5 | **Demo senaryosu + video planı** (sahneler, açılar, RViz yan yana) | Nisan | ⬜ |

Kural (16.12): yeni iş eklemeden önce "bitirmeye ne katıyor, neyin önüne geçiyor?" diye bakılır.

## C. Ek (vakit kalırsa)
Lidar + SLAM + Nav2 (önce Gazebo) · AS5600 taban açı sensörü · humanoid simülasyonu (ayrı proje)
ROS ekleri (16.12): **Behavior Tree** (py_trees_ros) ile aynı görev, sözlüklü durum makinesiyle kıyas · **ros2_control** (Gazebo'da gerçek eklem denetleyicisi + STM32 için C++ donanım arayüzü; MK2 paralel çubuk zorluğu; 4/5 arasında seçilecekse bu) · **micro-ROS** STM32'de (UART protokolü yerine; donanım oturduktan sonra) · **launch_testing + GitHub Actions** (başsız Gazebo'da 'görev 10/10' testi). Büyükler Şubat–Nisan'da değerlendirilecek.
Görüntü ekleri (16.12): **Kalman filtresi** (harita konumu belirsizliğiyle; yakın bakış ağır basar) · **görsel servo** (ince ayar piksel hatasıyla, homografiyle kıyas) · **renksiz nesneler** (boş zemin farkı) · **engel tespiti** (bilinmeyen nesneler, P5'in genel hali) · **YOLO26n kıyası** (18.12: B9 YOLO11n ile; YOLO26 NMS'siz, B10 C++ çıkarımını basitleştirir mi, Pi 5'te hızı ne; aynı veriyle ~20 dk eğitim).

## Takvim
| Tarih | İş | Hedef |
|---|---|---|
| 12–16.12 💻 (en geç Per 17.12) | B3–B8: rover görevi sim'de (keşif, plan, toplama, ölçüm) | Planlı vs açgözlü sonucu |
| Kol haftası akşamları + 28.12 tamponu 💻 | B9–B10 (YOLO), A9, A10 (sim), A11 | Kalan sim işleri |
| 17/18.12 → 🏠 kol haftası | A1–A8 (günde 1–1,5) | **MK1 gerçek kolda görev = asgari katman** |
| 04–20.01 🏠 | B11–B14 (günde 1–1,5), A10 gerçek | **20.01: taslak rover** |
| Şubat–Nisan | B15, güvenilirlik, ölçümler, C | Gerçek görev + sonuçlar |
| Mayıs | Rapor, video, sunum | Yeni özellik yok |

Not (14.12): kalan sim işleri ~30 parça, 17.12'ye sığmıyor -> B3–B8 öncelikli, YOLO/A9–A11 ertelendi. B5, B6 ve B9 diğerlerinden büyük (her biri 1–2 gün); geride kalınırsa 28.12 haftası tampon.

## 17.12 Perşembe planı (sim → donanım geçişi)
**Gündüz 💻**
1. B8'i kapat: `pi/adim4h_kiyas.py` ile tablo + `goruntuler/b8_kiyas.png`, RAPOR_NOTLARI + README → **sim katmanı B1–B8 biter**
2. A2 kodu önceden: `adim4_klavye.py`'ye K tuşu → `duruslar.csv` (sahte STM32 ile test)
3. ✅ (17.12: `mk1/`, geçmişiyle; WSL `kol_ros` symlink'i mk1'e çevrildi, yedek listesinden RobotKol2 çıktı) **RobotKol2'yi RobotKolV3'e taşı** (kullanıcı kararı 16.12: tek depo daha temiz): `git subtree` ile geçmişiyle alt klasöre (ör. `mk1/`); `../pi` yolları, ROS paketleri, gece yedek betiğinin depo listesi güncellenir
4. Pi'ye kod aktarma: Pi'de birleşik depoyu `git clone`, sonra `git pull`

**Akşam 🏠**
| Sıra | İş | Ayrıntı |
|---|---|---|
| 1 | A1 Pi ↔ STM32 gerçek UART | Pi pin 8 → PA3, pin 10 → PA2, pin 6 → GND, `/dev/ttyAMA0` (serial0 değil); `kol_seri.py` ile ping, S, küçük M, X |
| 2 | A2 duruş kaydı | klavye kumandası + K ile birkaç duruş |
| 3 | A3 başlangıcı (vakit kalırsa) | hangi kanal hangi kol (eski not: kanal 2 = üst kol, kanal 1 = tahrik; `servo_esleme.py` tersini varsayıyor) |

Yanında: kol, Pi 5, STM32, servolar için ayrı 5 V adaptör, jumper, multimetre, kumpas, cetvel, kâğıt.
Güvenlik: oynamayan servo = sıkışma → önce fişi çek; küçük açılarla başla, uç değer deneme (sınırlar 6a'da).

**Hafta geri kalanı:** Cuma A3 eşleme + sınırlar, A4 kumpas ölçümleri · Hafta sonu A5 bilinen noktalar + cetvel ⭐, A6 kamera kilidi · Sonraki hafta A7 gerçek homografi/tespit, A8 gerçek görev ⭐ → **asgari katman tamam**. Akşamlar isteğe bağlı B9 vb.; 28.12 haftası tampon.

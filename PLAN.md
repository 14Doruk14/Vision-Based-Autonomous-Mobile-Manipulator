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
| A6 | 8a–8b Camera Module 3, odak/pozlama/beyaz dengesi kilidi | 🏠 | ⬜ |
| A7 | 9–10 gerçek kamerayla homografi + tespit ⭐ | 🏠 | ⬜ |
| A8 | 11a–11c gerçek kolda görev, hata durumları, başarı oranı ⭐ | 🏠 | ⬜ |
| A9 | 12c–12d IK servisi, `al_birak` action, rosbag | 💻 | ⬜ |
| A10 | 14a–14e kule dizme, sıra optimizasyonu ⭐ | 💻+🏠 | ⬜ |
| A11 | 13c RL vs IK (500 hedef) ⭐ | 💻 | ⬜ |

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
| B8 | Ölçüm: planlı vs açgözlü (yol, süre, başarı) ⭐ | 💻 | ⬜ |
| B9 | 4i YOLO 2 sınıf, Gazebo otomatik etiket, klasikle kıyas ⭐ | 💻 | ⬜ |
| B10 | 4j YOLO çıkarım düğümü (**C++**, Pi 5) + hız kıyası ⭐ | 💻 | ⬜ |
| B11 | MK2 baskı → montaj, aşağı L kıskaç ara parçası | 🏠 | 🟡 baskı |
| B12 | MG996R ayrı 5 V, STM32'de MK2 sınırları + eşleme | 🏠 | ⬜ |
| B13 | Şasi + enkoderli motorlar, STM32 enkoder/PWM, `V,sol,sag`, odometri | 🏠 | ⬜ |
| B14 | ToF, ArUco, kamera direği + gerçek zemin homografisi | 🏠 | ⬜ |
| B15 | Gerçek görev uçtan uca, sim vs gerçek ⭐ | 🏠 | ⬜ |

## C. Ek (vakit kalırsa)
Lidar + SLAM + Nav2 (önce Gazebo) · AS5600 taban açı sensörü · humanoid simülasyonu (ayrı proje)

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
3. **RobotKol2'yi RobotKolV3'e taşı** (kullanıcı kararı 16.12: tek depo daha temiz): `git subtree` ile geçmişiyle alt klasöre (ör. `mk1/`); `../pi` yolları, ROS paketleri, gece yedek betiğinin depo listesi güncellenir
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

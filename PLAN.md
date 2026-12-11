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
| B3 | 4d Yerden alma, yuvalı sepet (2 bölme × 3 yuva), RViz'de rover + odom | 💻 | ⬜ |
| B4 | 4e Oda dünyası: duvarlar, dağınık nesneler, 2 bırakma alanı + ArUco | 💻 | ⬜ |
| B5 | 4f Keşif: tarama, nesne haritası, birleştirme, ArUco başlangıç noktası, ToF engel | 💻 | ⬜ |
| B6 | 4g Planlama: kapasiteli en kısa rota + açgözlü strateji | 💻 | ⬜ |
| B7 | 4h Durum makinesi: al → yuva → dön → yanaş → tek tek boşalt | 💻 | ⬜ |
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
| 11–13.12 💻 | B1, B2, B3, B4 | Rover sim'de yerdeki küpü alıp sepete koyuyor |
| 14–20.12 🏠 kol haftası | A1–A8 (günde 1–1,5) | **MK1 gerçek kolda görev = asgari katman** |
| 21–27.12 💻 | B5, B6, B7, B8, A9 | Sim'de tam görev (keşif → plan → toplama → boşaltma) + kıyas |
| 28.12–03.01 💻 | B9, B10, A10 (sim kısmı), A11 | YOLO + C++ çıkarım, RL kıyası |
| 04–20.01 🏠 | B11–B14 (günde 1–1,5), A10 gerçek | **20.01: taslak rover** |
| Şubat–Nisan | B15, güvenilirlik, ölçümler, C | Gerçek görev + sonuçlar |
| Mayıs | Rapor, video, sunum | Yeni özellik yok |

Not: B5, B6 ve B9 diğerlerinden büyük (her biri 1–2 gün); geride kalınırsa 28.12 haftası tampon.

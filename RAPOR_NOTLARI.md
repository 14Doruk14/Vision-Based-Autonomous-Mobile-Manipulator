# Rapor notları: tasarım kararları ve gerekçeleri

Her adım bitince buraya eklenir. Biçim: **ne seçildi → alternatifler → neden → sonuç/ölçüm**.
Bu dosya raporun "Yöntem" ve "Tartışma" bölümleri için ham malzemedir; README yalnızca sonuçları tutar.

---

## 0. Genel mimari

### Kol: EEZYbotARM MK2 (rover), MK1 (masa)
- **Alternatifler:** MK1'i rover'a koymak; 5 serbestlik dereceli seri MG90S kol (thing 3808112).
- **Neden:** MK1 çok küçük, yerdeki nesneye uzanamıyor. 5DOF seri kolda omuz servosu bütün kolun ağırlığını taşıyor, MG90S bunu kaldıramaz. MK2'de paralelkenar yapısı ağırlığı tabana yakın tutuyor ve 3× MG996R yeterli tork veriyor. Çift paralelkenar sayesinde kıskaç açısı her duruşta sabit kalıyor; bu da yerden almayı kolaylaştırıyor.
- **Sonuç:** STL pim deliklerinden ölçülen MK2 boyutlarıyla erişim haritası çıkarıldı. Yere uzanabilmek için kıskaca ~100 mm'lik aşağı bakan L ara parçası gerekiyor (`KISKAC_DUSUS = 100`). Bununla yerde erişim bandı x 232–295 mm.

### Önce simülasyon (Gazebo + ROS 2), sonra donanım
- **Neden:** Donanım haftası kısıtlıydı, kol ve rover her zaman elde değil. Simülasyonda kamera, homografi, planlama ve durum makinesi gibi yazılımın tamamı denenip ölçülebiliyor. Gerçek donanımda sadece kalibrasyon ve ölçü farkları kalıyor.
- **Bedeli:** Gazebo'daki yer gerçeği (ground truth) ölçümleri kolaylaştırıyor ama gerçek dünyadaki gürültüyü (ışık, kayma, servo boşluğu) içermiyor. Raporda sim sonuçları ile gerçek sonuçlar ayrı tablolarda verilecek.

### Rover: 2 tahrikli teker + sarhoş teker (diferansiyel sürüş)
- **Alternatif:** 4WD kaymalı dönüş (skid steer).
- **Neden:** Diferansiyel sürüşte dönme merkezi tanımlı olduğu için odometri modeli basit kalıyor. Skid steer dönerken tekerleri kaydırıyor ve odometri hatası büyüyor.

### Lidar yok, konum kamera + odometri + ArUco ile bulunuyor
- **Alternatif:** Lidar + SLAM.
- **Neden:** Maliyet ve zaman. Görev alanı küçük (3×3 m), birkaç metrelik sürüşte odometri yeterli. Depoya her dönüşte yerdeki ArUco işaretiyle konum sıfırlanıyor, böylece hata birikmiyor.
- **Sonuç:** B5'te ArUco ile bulunan rover konumu gerçeğe 0,2–1,7 mm yakın çıktı. Lidar + SLAM "vakit kalırsa" listesinde.

---

## 1. Algılama

### Zemin homografisi (B1)
- **Ne:** Yerdeki satranç tahtasının köşelerinden kamera görüntüsü → zemin (mm) dönüşümü (3×3 H matrisi).
- **Alternatifler:** Kamera iç ve dış parametre kalibrasyonu ile tam 3B izdüşüm; derinlik kamerası.
- **Neden:** Nesneler hep düz zeminde duruyor, yani bilinmeyen tek şey zemindeki (x, y). Bu durumda düzlemden düzleme dönüşüm yeterli. Kalibrasyon tek görüntüyle yapılıyor ve derinlik sensörü gerekmiyor.
- **Sonuç:** Köşe hatası 0,05 mm.

### Yükseklik (paralaks) düzeltmesi
- **Sorun:** Homografi zemin düzlemi içindir. Nesnenin üst yüzü zeminden h kadar yüksekte olduğu için kameradan dışarı doğru kaymış görünüyor (ham hata 16–21 mm).
- **Çözüm:** Kameranın zemindeki dik izdüşümü K ve kamera yüksekliği HC ile `d = K + (p − K)·(HC − h)/HC`. Benzer üçgenlerden geliyor.
- **Sonuç:** Hata 16–21 mm'den 1,5–1,6 mm'ye indi.

### Klasik renk/şekil tespiti (YOLO sonra)
- **Neden:** Simülasyonda nesneler doygun renkte, zemin ve kol ise gri (kol siyah PLA'dan basıldı, renk doygunluğu düşük). HSV doygunluk eşiği nesneyi tek satırda ayırıyor; eğitim verisi gerekmiyor. YOLO (B9) bunun karşısına kıyas olarak konacak: aynı görüntülerde doğruluk ve hız.

### Eğik kamerada şekil ve küp açısı (B8b)
- **Sorun:** MK1'de kamera tepeden dik bakıyordu; dolgunluk (alan / en küçük dikdörtgen) piksel uzayında ölçülüyordu. Rover kamerası 42° eğik: kare görüntüde paralelkenar, dolgunluk düşüyor.
- **Çözüm:** Üst yüz konturunun her noktası homografi + yükseklik düzeltmesiyle zemine (mm) taşınıyor, dolgunluk ve `minAreaRect` açısı orada ölçülüyor (`ust_yuz_zeminde`, `sekil_ve_aci`).
- **Alternatifler:** Görüntüyü kuşbakışına çevirmek (`warpPerspective`, tüm görüntü, daha yavaş); `approxPolyDP` köşe sayma (eğikte de paralelkenar 4 köşe verir ama daire bazen 5-6); YOLO (B9).
- **Sonuç (180 etiketli Gazebo görüntüsü, 10 nesne (5 küp + 5 silindir) × 3 rover yönü (−30°, 0, +30°) × 2 uzaklık (263 ve 400 mm) × 3 yan kayma (−12, 0, +12 mm)):** piksel uzayında 109/180 (küp 19/90, silindir 90/90) → zeminde **180/180**. Dolgunluk: küp 0,932–0,975, silindir 0,771–0,801, eşik 0,89 (pay küp tarafında 0,042; orta nokta 0,866 gerçek kamerada yeniden ölçülüp seçilecek). Küp açısı hatası ort 0,10°, ortanca 0,05°, en kötü 2,0°.
- **Küp yüzüne dik yaklaşma (P3):** MK2'de bilek yok, kıskacın yönünü taban, onu da rover'ın yönü belirliyor. İnce ayardan sonra küp açısı okunuyor; fark = `sar90(küp − bakış)` (kare 90°'de bir kendine benzer, en yakın yüz seçilir). Fark ≥ 8° ise rover 150 mm geri çekilip küpün yeni doğrultuda 413 mm önüne gidiyor, dönüp ince ayar yapıyor (en çok 3 tur). Hedef nokta kol ekseni değil **dönme merkezi** (60, 13): yerinde dönüş onu oynatmadığı için son dönüşten sonra kol ekseni tam istenen yere oturuyor (kol ekseni hedeflenseydi 40° dönüşte ~41 mm kayardı).
- **Sonuç (tam görev, 10 nesne, Gazebo yer gerçeğiyle):** alış anında kıskaç–küp açı farkı 4 küpte −33,6 / 41,5 / 13,5 / −17,1° → **−0,4 / 0,4 / 0,7 / −0,5°**, hepsi tek turda; 5. küp 3,1° (eşik altı, dokunulmadı). 10/10 alındı, süre 488 s (hizalamasız ~406 s, +%20). Kameranın açı okumasında ~4°'ye varan hata görüldü (eşik 8° bu yüzden).

### Duyarlılık analizi (R2) ve sabit kayma
- **Soru:** Kamera ve nesne ölçüleri yanlış girilirse konum hatası ne olur? (`pi/r2_duyarlilik.py`, B8b'nin 180 görüntüsü)
- **Sonuç:** doğru ölçülerle ort 1,29 / en kötü 1,88 mm. Kamera yüksekliği ±10 mm → en kötü 3,0; kamera x/y ±10 mm → en kötü 2,6; nesne yüksekliği +2 mm → ort 3,66 / en kötü 4,91. Yani kamera konumu cetvelle ölçülebilir, **nesne yüksekliği kumpasla ölçülmeli** (~1 mm konum / mm yükseklik).
- **Bulgu ⭐:** Hata asimetrikti (kamera +10 mm yüksek girilince hata azalıyordu). Hata vektörü kamera yönünde ayrıştırılınca: **kameraya doğru 1,16–1,29 mm, yana 0,00–0,05 mm**; küp ve silindirde aynı, merkez hesabı yöntemine (nokta ortalaması / `moments` / `minAreaRect`) duyarsız (≤ 0,13 mm). Sistematik kayma: muhtemelen üst yüz maskesi kameraya bakan yan yüzden şerit alıyor ya da optik merkez `KAMERA` noktasından birkaç mm farklı.
- **Düzeltme:** kayma görüntülerin yarısında öğrenildi (1,10 mm), diğer yarısında denendi: ort 1,29 → **0,26 mm**, en kötü 1,88 → 0,56 mm. Simde koda eklenmedi (alma başarısını değiştirmez); gerçek kamerada A7'de kalibrasyon adımı olarak ölçülecek.
- **Eğim:** analiz edilmedi, çünkü homografi zemindeki tahtadan ölçülüyor ve kamera eğimini içeriyor; eğim yalnızca paralaks düzeltmesini etkiler, o da kamera konumu satırlarında var.

### YOLO11n ile klasik yöntem (B9)
- **Etiket:** elle değil, Gazebo yer gerçeğinden: her nesnenin 3B köşeleri (küp 8, silindir 32 nokta) rover'a göre çevrilip yükseklikleri kameradan bakışla yere düşürülüyor (`hc/(hc−z)`, paralaks düzeltmesinin tersi), homografinin tersiyle piksele; hepsini saran dikdörtgen = kutu. Kutunun %40'ından azı görüntüdeyse etiketlenmiyor, rover'ın 150 mm'den gerisi (şasi/sepet altı, kamera arkası; homografi orada işaret değiştiriyor) atılıyor.
- **Veri:** eğitim 600 rastgele rover duruşu (%10 boş zemin) → 510 train (küp 249, silindir 235) + 90 val; test = B8b'nin 180 görüntüsü (193 nesne, klasik yöntem de bunlarda ölçüldü).
- **Hazır COCO modeli:** küp ve silindir sınıfı yok; test görüntülerinde küpe "uçurtma", "dur işareti", silindire "uçak" dedi (9 görüntüde 14 yanlış, 0 doğru). Aktarımlı öğrenme: COCO gövdesi korunur, 80 sınıflı baş 2 sınıflıyla değiştirilir.
- **Eğitim:** YOLO11n (2,6 M parametre, Pi 5 için), 640 px, 60 epoch, CPU'da 1,3 saat (~67 s/epoch). En iyi epoch 58.
- **Sonuç (test):** P 0,999, R 1,000, mAP50 0,995, mAP50-95 0,988. Hedef nesnenin sınıfı: **klasik 180/180, 9,6 ms; YOLO 180/180, 22,6 ms** (laptop CPU, ısınma sonrası, görüntü okuma hariç).
- **Yorum:** temiz simülasyonda (sabit ışık, düz zemin, doygun renk) YOLO klasik yöntemi geçemiyor, 2,4 kat yavaş. Klasik yöntem iki varsayıma dayanıyor (nesne renkli: S > 100; üst yüz parlak: V > 180); YOLO'nun gerekçesi bu varsayımların bozulduğu koşullarda aranmalı → P8 (ışık, zemin dokusu, renk tonu).
- **P8 zor koşullar:** B8b'nin aynı 180 duruşu 5 değiştirilmiş dünyada yeniden çekildi (`ros2/kol3_ros/worlds/p8_varyantlar.py`; her dünya tek şeyi değiştirir): **los** (güneş 1/3, ortam ışığı düşük), **yan_isik** (alçak yandan güneş, uzun gölge), **desenli_zemin** (ahşap doku, doygunluk 60–140, klasik eşik 100'ün iki yanında), **soluk** (pastel nesneler, S ~ 65–75), **yeni_renk** (yeşil/sarı, eğitimde yok).
- **Klasik testin cömertliği (bulgu):** ilk kıyasta klasik yöntem, hedefin yerini bilerek yalnızca o lekeye bakıyordu; kenar ve alan süzgeçleri de atlanıyordu. Desenli zeminde 180/180 çıktı. Oysa keşifte zemin ile nesne tek dev lekeye birleşiyor (180 görüntünün 169'unda > 20000 px) ve süzgeç onu atıyor. Kıyas keşifteki gerçek yola (`harita.gorulen_sekiller`) çevrilince 54/180. Ders: taban çizgisi, sistemde gerçekten kullanılan yolla ölçülmeli.
- **Alan rastgeleleştirme (YOLO-R):** temiz 600 görüntüye 8 rastgele dünyadan 600 görüntü eklendi. Her dünyada ışık şiddeti 0,25–1, yön ve yükseklik, ortam ışığı 0,1–0,5, iki nesne rengi (her ton, S 0,2–1) ve zemin (düz / ahşap / karo, rastgele ton) rastgele. Bölünme: 1020 train / 180 val, test yine B8b 180. GPU'da (RTX 5070 Laptop) 60 epoch 7 dakika (CPU'dan ~23 kat hızlı).
- **Sonuç (hedef sınıfı doğru, 180 görüntü/koşul):**

| koşul | klasik | YOLO | YOLO-R |
|---|---|---|---|
| temiz | 180 | 180 | 180 |
| los | 0 | 180 | 180 |
| yan_isik | 61 | 180 | 180 |
| desenli_zemin | 54 | 176 | 180 |
| soluk | 0 | 180 | 180 |
| yeni_renk | 180 | 172 | 180 |
| **toplam** | **475 (%44)** | **1068 (%98,9)** | **1080 (%100)** |

  Hayalet (gerçek nesneye karşılık gelmeyen tespit): üç yöntemde de 0. B8b testinde YOLO-R: P 1,000, R 1,000, mAP50 0,995, mAP50-95 0,987 (temiz koşulda kayıp yok).
- **Yorum:** klasik yöntem tam da varsayımlarının bozulduğu yerde çöküyor: los ve soluk 0 (V ve S eşiği), yan ışıkta gölgeli yüz. Renk tonu yeni olsa da doygunsa (yeni_renk) etkilenmiyor, çünkü tona bakmıyor. Temiz veriyle eğitilen YOLO bile ışık değişimlerinde kayıpsız; kaybı yalnızca zemin dokusu ve yeni renkte (12 görüntü). Rastgeleleştirme bu ikisini kapatıyor.
- **Sınır (dürüstçe):** rastgele aralıklar test koşullarını **kapsayacak** şekilde seçildi. YOLO-R test görüntülerini görmedi ama test koşulları eğitim dağılımının içinde; %100, görülmüş dağılıma genelleme demek. Aynı oda, aynı nesne boyları; tamamen yeni bir duruma genellemenin sınavı gerçek kamera (A7).

---

### C++ YOLO düğümü (B10)
- **Ne:** `yolo_dugumu` kamera karesini alır, 640×640'a oranı bozmadan sığdırır (letterbox), ONNX Runtime ile çalıştırır, eşik + sınıf başına NMS uygular, `/yolo/tespitler` olarak yayınlar. Mesajın `header`'ı kameranınki: tespitin hangi kareden geldiği belli.
- **Neden ONNX Runtime:** OpenCV 4.6 DNN (Ubuntu 24.04) YOLO11'in ONNX dosyasını okuyamadı. ONNX Runtime'ın Pi 5 için aarch64 sürümü de var, PyTorch gerekmiyor.
- **Kare kaybı bulgusu:** `SensorDataQoS` (best effort) ile 2,7 MB'lık karelerin 20'de 2'si ulaştı; `QoS(1)` (reliable, kuyrukta tek kare) ile 20/20.
- **Doğruluk (laptop, 180 görüntü):** Python/ultralytics ile 180/180 aynı sayı ve sınıf, kutu farkı ortanca 0,00, en çok 0,49 px.
- **Hız (laptop CPU, ikisi de 4 iş parçacığı):** düğüm içi 26–29 ms (düğüm kaydından birkaç örnek), ROS gidiş-dönüş ortanca 48,8 ms (%95 61,1), Python ROS'suz ortanca 23,6 ms (%95 26,6). C++ hızlandırmadı: sürenin çoğu ağın kendisi, onu iki tarafta da ONNX Runtime çalıştırıyor. Gidiş-dönüşteki fark görüntünün ROS'ta taşınması.
- **Adil kıyas notu:** ultralytics kendi haline bırakılınca 16 parçacık açıp 125 ms'ye çıkıyordu; bu sayı kıyas olarak kullanılmadı. Gazebo açıkken alınan süreler de kullanılmadı.
- **Kalan:** Pi 5'te aynı ölçüm; göreve bağlama.

## 2. Konum ve keşif (B5)

### Dönme merkezi (60, 13) bulgusu ⭐
- **Gözlem:** Keşif duraklarında konum hatası 4–26 mm çıkıyordu ama rover başlangıca dönünce hata 0,1 mm'ye iniyordu. Yani hata birikmiyordu, bu bir kayma (drift) değildi.
- **Analiz:** Hata vektörleri R(θ)·c − c biçimine birebir uyuyordu. Bu, Gazebo'nun odometrisinin kol ekseninden farklı bir noktayı izlediği anlamına geliyor. Uydurulan nokta c = (60, 13) mm: teker aksı (60) ve aksın 13 mm solu (kamera direği tek tarafta olduğu için asimetri).
- **Düzeltme:** `orijin = odom + c − R(θ)·c`
- **Sonuç:** Durak hatası 0,1 mm'ye, nesne haritası hatası ortalama 15 mm'den **1,3 mm'ye** (en fazla 1,7) indi. 10/10 nesne bulundu, hayalet nesne çıkmadı.
- **Raporda:** Gözlem, hipotez, test ve düzeltme sırası iyi bir hata ayıklama örneği. Gerçek rover'da da aynı ölçüm yapılmalı: dönme merkezi tekerlerin ortası olmayabilir.

### Keşif: 4 durak × 12 bakış (30° adım)
- **Neden:** Kamera eğik baktığı için görüş alanı dar. Her durakta 360° dönmek, odayı az sürüşle taramayı sağlıyor. Kenara değen ve çok büyük lekeler atılıyor (yarım görünen nesneler, bırakma alanı yamaları).
- **Sonuç:** 217 s.

---

## 3. Planlama (B6)

### Sorun
Sepette 3 küp + 3 silindir yeri var. 10 nesne en az 2 turda toplanabilir. Soru şu: **hangi nesneler hangi turda, hangi sırayla** toplanmalı ki toplam yol en kısa olsun? Bu, kapasiteli araç rotalama probleminin (CVRP) küçük bir örneği.

### Taban çizgisi: açgözlü yöntem ("hep en yakına git")
- **Neden kıyas olarak seçildi:** İnsanın aklına ilk gelen yöntem bu, kodlaması da en kolayı. Planlamanın getirisini ölçmek için doğal bir karşılaştırma noktası.
- **Zayıf yanı:** Sadece bir sonraki adıma bakıyor. Yakındaki nesneleri toplarken sepet doluyor ve geride kalan dağınık nesneler için uzun bir ikinci tur gerekiyor.

### Planlı yöntem: kesin çözüm (alt küme dinamik programlama)
1. **`gecerli_turlar`:** Sepete sığan her nesne grubu için (≤3 küp, ≤3 silindir) bütün ziyaret sıraları deneniyor, en kısası seçiliyor (`itertools.permutations`; grup en fazla 6 nesne, 6! = 720 sıra).
2. **`planli`:** "Hepsini topla = bir tur seç + kalanı en kısa yoldan topla" özyinelemesi. Aynı kalan küme tekrar tekrar çözülmesin diye sonuçlar `hafiza` sözlüğünde saklanıyor (memoization). Tekrarları önlemek için yalnızca en küçük numaralı kalan nesneyi içeren turlar deneniyor.
- **Alternatifler:** Sezgisel yöntemler (Clarke–Wright tasarrufları, genetik algoritma), OR-Tools.
- **Neden kesin çözüm:** Nesne sayısı küçük (≤ ~12), kesin çözüm 0,2 saniyede bulunuyor. Sezgisel yöntemlerin "yaklaşık iyi" cevabı yerine en iyi çözüm elde ediliyor ve kıyas da tartışmasız oluyor. Bedeli: nesne sayısıyla üstel büyüyor (2ⁿ küme). 15–20 nesnenin üstünde sezgisel bir yönteme geçmek gerekir. Raporda bu sınır belirtilmeli.
- **Uzaklık ölçüsü:** Düz çizgi (Öklid). Engelsiz oda varsayımı. Engel eklenince (B7) gerçek yol daha uzun olacak.

### Sonuç
| Durum | Açgözlü | Planlı | Kazanç |
|---|---|---|---|
| Çizgi örneği (5 nesne) | 9,00 m | 6,00 m | %33 |
| Oda (10 nesne) | 11,65 m | 10,75 m | **%7,7** |
| 30 rastgele oda (ön deneme) | — | — | ort. %12,1, en fazla %26,5 |

- Planlama süresi ~0,2 s. Rover'ın sürüş süresi yanında önemsiz.
- Odada açgözlü yöntem önce alt yarıyı topluyor, ikinci turda üst yarıdaki dağınık nesneler için odayı boydan boya geçiyor. Planlı yöntem odayı üst ve alt yarı diye iki tura bölüyor (`goruntuler/plan_kiyas.png`).
- B8'de tam görevde ölçüldü (bölüm 5). Rastgele odalarda tam görev ölçümü yapılmadı (tek oda dünyası).

---

## 4. Durum makinesi: topla, dön, boşalt (B7)

### Yapı
`toplama_dugumu.py`, keşif düğümünden kalıtım alıyor (`Toplama(Kesif)`): sürüş, dönme, kamera ve odometri tekrar yazılmadı. Durumlar KEŞİF → PLAN → TOPLA → DÖN → BOŞALT; her durum fonksiyonu işini yapıp sıradaki durumun adını döndürüyor, tek bir sözlüklü döngü (`calis`) bunları yürütüyor. Neden: geçişler tek yerde; yeni durum ya da ölçüm (süre, yol) tek yere ekleniyor.

### Bulgular ve kararlar (sırayla)
- **Yaklaşma + kamerayla ince ayar:** Rover nesnenin 263 mm önünde duruyor (yerden alma bandı 232–295'in ortası); kamera nesneyi rover'a göre gördüğü için düzeltme odometri hatasından etkilenmiyor. Sonuç: nesne (263, 0) ± 5 mm.
- **ArUco ile odometri sıfırlama:** Odometri ham haliyle saklanıyor, üstüne bir düzeltme dönüşümü (açı + kaydırma) uygulanıyor; her depo dönüşünde ArUco'dan yeniden hesaplanıyor. Yapay 52–73 mm / 2° kayma → 0,6–1,4 mm. Sadece konumu eşitlemek yetmezdi: açı hatası kalırsa 2 m'de 87 mm yan hata yeniden birikir.
- **Dönme merkezli yanaşma:** Yerinde dönüşte kol ekseni değil dönme merkezi (60, 13) sabit kalıyor; eski yöntem (0,0'a git, dön) kol eksenini 100–140 mm geride bırakıyordu. Rover, dönünce kol ekseni (0,0)'a gelecek noktaya sürülüyor; depoda 0,7–4 mm.
- **Sepet tabanı 15 mm:** Ters kinematik taraması: kol 183 mm'de en az z 16, 153 mm'de z 23'e inebiliyor; tabanda (z 12) duran nesne alınamıyordu. Taban 15 mm (nesne ortası 25 mm) ile 6 yuva × 5 bırakma yeri = 30 yolun hepsi erişilebilir.
- **Bırakma:** Alan odada sabit; hedef, rover'ın gerçek duruşuna göre yeniden hesaplanıyor. Konma sapması 0,1–0,9 mm.
- **Depo koridoru:** Düz çıkışta rover (±128 mm şerit) yere konmuş nesnelere çarpıyordu (2. turda odometri 35–61 mm kaydı). Depoya hep arkadan, x ekseni boyunca giriliyor. İlk denemede (x = −300) dönüşte duvara çarpıldı: 180° yönle gelince dönme merkezi 61 mm geride kalıyor ve şasi köşesi merkezden 180 mm savruluyor → x = −220.
- **Hata durumları:** Nesne görünmezse geri çekil, bir kez daha dene, sonra atla; görev sürer. Testte kaybolan nesneyle 9/10.

### Sonuç
Tam görev (simülasyon): 10/10 nesne doğru alanda, ~410 s, alışlarda odometri hatası 0–2 mm, depoda 2–3 mm, konma 0,1–0,3 mm.

---

## 5. Ölçüm: planlı ve açgözlü rota tam görevde (B8)

### Yöntem
Aynı oda, aynı keşif haritası (`kesif_atla`), iki strateji sırayla 3'er kez, her koşu taze Gazebo. Düğüm her görev sonunda `olcumler/gorev_ozet.csv`'ye bir satır yazıyor: planın kâğıt üstündeki uzunluğu, TOPLA+DÖN'de sürülen yol (ham odometri: dönme merkezinin izi, gerçek robotta da ölçülebilir), durum durum süre, başarı.

### Sonuç
| | Planlı | Açgözlü | Kazanç |
|---|---|---|---|
| Plan (kâğıt) | 10,75 m | 11,65 m | %7,7 |
| Sürülen yol | 13,64 m | 14,18 m | %3,8 |
| Toplam süre | 404 s | 413 s | %2,1 |
| TOPLA / DÖN / BOŞALT | 251 / 65 / 89 s | 244 / 81 / 88 s | −%2,9 / %19,8 / 0 |
| Başarı | 30/30 | 30/30 | |

- Kazanç gerçek görevde küçülüyor: iki stratejide de aynı olan işler (depo koridoru, 263 mm önde durma, ince ayar, her alış ve bırakmada ~9 s kol) toplamın çoğu. Rota yalnızca sürüşü kısaltıyor.
- Açgözlü TOPLA'da 7 s hızlı (hep en yakına kısa atlamalar) ama turu odanın uzak köşesinde bitiriyor; dönüşte 16 s kaybediyor. Planlı yöntemin kazancı dönüş yolundan.
- Koşular arası fark 0,01 m ve 1 s: simülasyon neredeyse deterministik; gerçek robotta daha çok koşu gerekir.
- Sonuç cümlesi: "Planlama, kâğıt üstündeki %7,7'lik yol kazancının yaklaşık yarısını sürüşe, dörtte birini toplam süreye taşıyor; nesne sayısı ve oda büyüdükçe (B6: rastgele odalarda ort. %12, en fazla %26) bu pay artar."

---

## 6. RL ile IK (A11 / 13c, MK1 kolu)

### Yöntem
Aynı 500 görülmemiş hedef (tohum 1000+), PPO (13b, 600 bin adım) ile ters kinematik (Newton). Başarı eşiği 3 mm (RL'nin ödül tanımı).

### Sonuçlar
| Ölçü | RL (PPO) | IK |
|---|---|---|
| Başarı | 465/500 | 444/500 → **489/500** (çok başlangıçlı) |
| Hata | ort. 3,0 mm (3 mm'de durmayı öğrendi) | 0,002 mm |
| Süre | 7 ms, 44 adım | 0,09 ms |
| Yol / düz çizgi | 1,19 | 1,14 (eklem uzayında düz geçiş de yay çizer) |
| Eklem hareketi | 175° | 151° |
| Ulaşılamayan hedef (100) | durur ama en yakın noktadan ort. 45 mm uzakta; 10 mm içinde 22/100 | 100/100 "çözüm yok", kol kıpırdamaz |
| Kalibrasyon ±1/2/3° | ortanca 2,6 mm sabit, başarı %98 → %94 | açık döngü 3,3 / 6,3 / 9,8 mm; **+1 düzeltme 0,13 / 0,43 / 0,96 mm** |

### Bulgular
- ⭐ **Karşılaştırma IK'deki bir eksikliği buldu:** Tek başlangıçlı Newton, taban eksenine yakın (r < 60 mm) erişilebilir hedeflerin 56/500'ünde yakınsamıyordu (kaba tahmin yanlış çekim havzasında). 4×4 başlangıç ızgarası ile 489/500; kalan 11'i kol ekseninin arkasında ya da tepesinde (öne bakan kolla ulaşılamaz). 2B gidiş-dönüş testi 2627 → 2986/3000, eski görev planları değişmedi.
- RL zikzak çizmiyor (yol IK'den ~%4 uzun) ama eklemleri %16 fazla oynatıyor (küçük düzeltmeler).
- Eğitim dağılımı dışında (ulaşılamayan hedef) RL öngörülemez: salınmıyor ama en iyi yeri de bulmuyor, sınırda yerel bir noktada takılıyor. Çözüm: eğitime ulaşılamayan hedef eklemek ya da DLS (13e).
- Kalibrasyon hatasında RL'nin üstünlüğü her adımda ucun gerçek yerini görmesinden; IK'ye tek bir ölçüm verilince (kamerayla bir kez bak, hedefi kaydır, yeniden çöz) 1 mm'nin altına iniyor ve RL'yi geçiyor. Sonuç: "Doğru model + bir kez geri bildirim, öğrenilmiş politikadan hem hassas hem hızlı."

---

## Olası jüri soruları (kısa cevaplarla)
Her adımda yenileri eklenir. Cevabın ayrıntısı yukarıdaki bölümlerde.

| Soru | Kısa cevap |
|---|---|
| Neden lidar kullanmadınız? | Alan küçük (3×3 m), odometri kısa yolda yeterli; her depo dönüşünde ArUco ile sıfırlanıyor, ölçülen konum hatası 0,2–1,7 mm. Lidar + SLAM maliyet/zaman nedeniyle "vakit kalırsa". |
| Homografi neden yeterli, 3B kalibrasyon neden yok? | Nesneler düz zeminde; bilinmeyen sadece zemindeki (x, y). Yükseklikten gelen kayma benzer üçgenlerle düzeltildi (16–21 → 1,5 mm). |
| Odometri hatası 26 mm'ye çıkıyordu, nasıl düzelttiniz? | Hata birikmiyordu (başa dönünce 0,1 mm), yani kayma değil yanlış referans noktasıydı. Hata vektörlerinden dönme merkezi (60, 13) bulundu; düzeltmeyle 1,3 mm. |
| Neden YOLO değil de renk eşiği? | Önce eğitim verisi gerektirmeyen klasik yöntem; YOLO aynı görüntülerde kıyas olarak ekleniyor (B9), doğruluk + hız. |
| Planlama neden kesin çözüm, sezgisel değil? | ≤12 nesnede kesin çözüm 0,2 s; en iyi çözümle kıyas tartışmasız. 2ⁿ büyüdüğü için ~15–20 nesnenin üstünde sezgisel yönteme geçilir. |
| Planlamanın faydası ne kadar? | Kâğıtta %7,7 (rastgele odalarda ort. %12, en fazla %26); tam görevde sürülen yol %3,8, süre %2,1, çünkü kol süresi ve sabit manevralar iki stratejide aynı. |
| Açgözlü neden toplarken daha hızlı? | Hep en yakına kısa atlamalar; ama turu uzakta bitirip dönüşte kaybediyor (81 vs 65 s). Planlama turun bitişini de hesaba katıyor. |
| Uzaklığı düz çizgiyle hesaplamak gerçekçi mi? | Engelsiz odada evet; engel eklenince gerçek yol uzar. Sınır olarak belirtiliyor. |
| Neden MK2, neden 6 serbestlik dereceli kol değil? | Paralelkenar ağırlığı tabana taşıyor, ucuz servolarla yeterli tork; kıskaç açısı sabit kaldığı için yerden alma basit. Görev için 4 eksen yeterli. |
| Odometri kayarsa ne oluyor? | Nesneyi alırken kamera rover'a göre baktığı için etkilenmiyor; depoya her dönüşte ArUco ile sıfırlanıyor (yapay 52 mm / 2° → ~1 mm). |
| Simülasyonda nesneler sepette neden havada? | Statik nesne + set_pose gecikmesi sepet duvarıyla çarpışıp rover'ı itiyordu; görsel taviz verildi (2 mm yetmedi, 10 mm yetti), ölçümle doğrulandı. Gerçek robotu etkilemez. |
| Sepet derinliği neye göre seçildi? | Kolun erişim haritasıyla: 153 mm'de en alçak erişim z 23 → taban 15 mm. |
| Rover neden depoya hep arkadan giriyor? | Önde yere konmuş nesneler var; yerinde dönerken şasi dönme merkezinden 180 mm savruluyor, duvar payı buna göre (x = −220). |
| Nesne bulunamazsa? | 150 mm geri çekilip bir kez daha bakıyor, yine yoksa atlayıp devam ediyor; sonuçta başarı oranı raporlanıyor. |
| RL mi IK mi? | Bilinen modelde IK: 1500 kat hassas, 80 kat hızlı, ulaşılamayan hedefi tanır. RL'nin artısı ucu sürekli görmesi; ama IK'ye tek bir kamera düzeltmesi verince kalibrasyon hatasında da IK kazanıyor (±3°: 0,96 vs 2,6 mm). |
| RL ulaşılamayan hedefte ne yapıyor? | Duruyor ama en yakın noktadan ort. 45 mm uzakta; eğitimde hiç görmediği bir durum. |
| Simülasyon sonuçları gerçeği ne kadar yansıtıyor? | Gürültü, ışık, servo boşluğu ve kavrama fiziği yok; bu yüzden sim ve gerçek sonuçlar ayrı tablolarda veriliyor. |
| Rover kamerasında neden MK1'in şekil yöntemi çalışmadı? | Eğik bakışta kare paralelkenar görünüyor, piksel dolgunluğu düşüyor (küp 19/90). Üst yüzü önce zemine düzleştirince 180/180. |
| Küp açısı neden lazım? | MK2'de bilek yok; kıskaç küpe yüzüne dik gelmeli, bunu rover'ın yaklaşma yönü sağlıyor: alış anında açı farkı 14–42° → ≤ 0,7°. |
| Neden YOLO, klasik yöntem zaten 180/180 değil mi? | Temiz simde evet, ve 2,4 kat hızlı. Ama 5 zor koşulda klasik toplam %44, YOLO %98,9, rastgeleleştirilmiş YOLO %100 (los ve soluk ışıkta klasik 0/180). |
| YOLO-R %100: aşırı iyi değil mi, test sızmış mı? | Test görüntüleri eğitimde yok (ayrı duruşlar, ayrı dünyalar). Ama rastgele aralıklar test koşullarını kapsayacak seçildi, yani görülmüş dağılıma genelleme. Gerçek sınav gerçek kamera (A7). |
| Klasik yöntem desenli zeminde neden önce 180/180 çıktı? | Test kodu hedefin yerini biliyordu ve süzgeçleri atlıyordu. Keşifteki gerçek yolla 54/180: zemin ve nesne tek lekeye birleşip süzgeçte atılıyor. Taban çizgisi sistemdeki gerçek yolla ölçülmeli. |
| Rastgeleleştirmenin bedeli var mı? | Temiz testte kayıp yok (mAP50-95 0,988 → 0,987), hayalet 0. Veri 2 kat, eğitim GPU'da 7 dk. |
| Etiketleri elle mi çizdiniz? | Hayır: Gazebo'da nesnelerin ve rover'ın yeri biliniyor; 3B köşeler kameraya izdüşürüldü. 780 görüntü saniyeler içinde, kontrol çizimiyle doğrulandı. |
| Neden hazır YOLO kullanılmadı? | COCO'da küp/silindir sınıfı yok; hazır model küpü 'uçurtma' sandı. Aktarımlı öğrenmeyle 510 görüntü yetti. |
| C++ düğümü Python'dan hızlı mı? | Hayır: aynı iş parçacığı sayısında 26–29 ms'ye 24 ms. İkisi de ağı ONNX Runtime'da çalıştırıyor. C++'ın artısı ROS düğümünün PyTorch/ultralytics olmadan çalışması. |
| Neden YOLO11n, neden daha büyük model değil? | Pi 5'in CPU'su sınır; n'de doğruluk zaten 0,995. Büyük model ~3 kat yavaş, kazandıracağı bir şey yok. |
| Hizalamada neden kol ekseni değil dönme merkezi hedefleniyor? | Yerinde dönüşte sabit kalan nokta dönme merkezi (60, 13); onu hedefleyince son dönüş konumu bozmuyor. Kol eksenini hedefleseydik 40° dönüşte ~41 mm kayardı. |
| Hizalama ne kadar zaman alıyor? | Tam görevde +%20 (406 → 488 s). Eşik 8° altındaki küplere dokunulmuyor. |
| Hangi ölçüyü yanlış yaparsam hata en çok büyür? | Nesne yüksekliği (~1 mm/mm). Kamera konumu ±10 mm'de hata en çok 3 mm. |
| 1,3 mm'lik hata neden sıfır değil? | Tamamı kameraya doğru sabit bir kayma (yana 0); bilinen yerlerle ölçülüp geri eklenince 0,26 mm. Gerçek kamerada aynı kalibrasyon yapılacak. |

## Açık sorular / raporda belirtilecek sınırlar
- Simülasyonda nesne yükseklikleri sınıftan biliniyor (h = 20 mm). Gerçekte farklı boyda nesneler gelirse paralaks düzeltmesi için yükseklik tahmini gerekir.
- Planlama Öklid uzaklığı kullanıyor, engelleri hesaba katmıyor.
- Gazebo'da nesneler `static`; kavrama fiziği yok (nesne kıskaca "yapıştırılıyor"). Gerçek kavrama başarısı donanımda ölçülecek.
- Sınıf (küp/silindir) görevde klasik yöntemle kameradan alınıyor (B8b P3). YOLO (B9) şimdilik çevrimdışı kıyasta; C++ düğümü (B10) tespitleri yayınlıyor ama göreve henüz bağlanmadı; hız Pi 5'te ölçülmedi.
- B9 YOLO-R'nin %100'ü simülasyonda ve eğitim aralıklarının içinde; gerçek kamerada ölçülmedi (A7).
- Bırakma alanında nesneler arası 6 mm; gerçek kıskaç parmakları yan nesneye değebilir (A6/B11'de ölçülecek, gerekirse sıra atlanır).
- Atlanan nesne yeniden plana alınmıyor.

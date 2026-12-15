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

---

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
- **B8'de yapılacak:** Rastgele odalarda sistematik ölçüm (yol, süre, başarı oranı) ve simülasyonda gerçek sürüş süresiyle kıyas.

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
| Planlamanın faydası ne kadar? | Oda: %7,7; rastgele odalarda ort. %12, en fazla %26 (B8'de sistematik). Fayda, nesneler dağınık olunca artıyor. |
| Uzaklığı düz çizgiyle hesaplamak gerçekçi mi? | Engelsiz odada evet; engel eklenince gerçek yol uzar. Sınır olarak belirtiliyor. |
| Neden MK2, neden 6 serbestlik dereceli kol değil? | Paralelkenar ağırlığı tabana taşıyor, ucuz servolarla yeterli tork; kıskaç açısı sabit kaldığı için yerden alma basit. Görev için 4 eksen yeterli. |
| Simülasyon sonuçları gerçeği ne kadar yansıtıyor? | Gürültü, ışık, servo boşluğu ve kavrama fiziği yok; bu yüzden sim ve gerçek sonuçlar ayrı tablolarda veriliyor. |

## Açık sorular / raporda belirtilecek sınırlar
- Simülasyonda nesne yükseklikleri sınıftan biliniyor (h = 20 mm). Gerçekte farklı boyda nesneler gelirse paralaks düzeltmesi için yükseklik tahmini gerekir.
- Planlama Öklid uzaklığı kullanıyor, engelleri hesaba katmıyor.
- Gazebo'da nesneler `static`; kavrama fiziği yok (nesne kıskaca "yapıştırılıyor"). Gerçek kavrama başarısı donanımda ölçülecek.

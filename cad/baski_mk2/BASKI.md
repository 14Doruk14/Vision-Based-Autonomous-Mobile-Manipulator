# EEZYbotARM MK2 baskısı (Ender 3 V4, siyah PLA+)

20 parça, 4 tabla. Parçaların hepsi STL'de zaten yassı yüzü aşağıda duruyor; döndürmeye gerek yok
(tek istisna `009_trialinkfront`: slicer'da "yüzeye yatır" ile en geniş yüzüne yatırılabilir).
En uzun parça `006_horarm` 214 mm → tablanın Y yönüne (ön-arka) koy.

| Tabla | Parçalar | Not |
|---|---|---|
| 1 gövde | 012_mainbase, 013_lower_base | büyük, uzun baskı |
| 2 taban | 001_base, 011_gearmast, 019_drive_cover, 010_gearservo | dişliler: aşağıya bak |
| 3 kollar | 006_horarm__, 006_horarm_plate, 002_mainarm | 214 mm, Y yönüne; brim |
| 4 çubuklar + kıskaç | 003, 004, 005, 007, 008, 009, 014–018 | ince çubuklara brim |

Tümü dolu olsa ~540 cm³; aşağıdaki ayarlarla yaklaşık **300–380 g**, 1 kg makara yeter.

## Ayarlar (PLA+)
- Nozul 215 °C (205–225 arasında, makaranın etiketine bak), tabla 60 °C, fan 2. katmandan sonra %100
- Katman 0.2 mm (kıskaç dişlileri 016/018 için 0.12 mm daha temiz olur)
- Duvar 4, üst/alt 5 katman
- Doluluk: kollar ve gövde %30 gyroid; dişliler (010, 011, 016, 018) %60+ ya da 6 duvar
- Destek: kapalı başla, önizlemede kırmızı sarkma görürsen (özellikle 001 ve 012) sadece o tablaya "ağaç destek"
- Brim 5 mm: tabla 3 ve 4 (uzun ince parçalar köşeden kalkmasın)
- İlk baskıda bir çubuğun (ör. 004) pim deliğine cıvatayı dene; dar ise "delik telafisi / XY hole compensation" +0.1 mm

## Basılmayanlar (bilerek)
- `010_gearservo_22DENTI`: farklı dişli oranı sürümü; dişli oranı kinematikte ~1:2 alındı (standart 010 + 011)
- `011_gearmast_full`: 011'in diğer sürümü, birini basmak yeter

## Henüz yok
- Kıskacı 100 mm aşağı indiren L ara parçası (`KISKAC_DUSUS`): tasarlanmadı, kol ilk kurulumda bunsuz denenir

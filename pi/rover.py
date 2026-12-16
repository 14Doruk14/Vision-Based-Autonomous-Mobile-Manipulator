"""Robot Kol V3 - rover ölçüleri (mm). Gazebo dünyası, URDF ve görev buradan okur.
Rover çerçevesi: başlangıç = kol tabanının dönme ekseninin YERDEKİ izdüşümü, x ileri, z yukarı.
Yerleşim (10.12 kararı): kol arkada öne bakar, sepet ortada (kol ekseninden 150-200 mm), küp önde yerde.
VARSAYIM: şasi kiti seçilince güncellenecek."""

import math


SASI_YUKSEKLIK = 30.0                 # kol tabanı (şasi üstü) yerden
SASI_X = (-60.0, 200.0)               # şasinin arka ve ön kenarı
SASI_GENISLIK = 200.0
SASI_KALINLIK = 3.0
TEKER_YARICAP = 32.5                  # 65 mm TT tekeri
TEKER_GENISLIK = 26.0
TEKER_X = 60.0                        # tahrik tekerlerinin aksı
TEKER_ARALIK = 230.0                  # iki teker merkezi arası (şasinin iki yanında)
DONME_Y = 13.0                        # ölçüldü (sim, 14.12): rover aksın ortasının değil, 13 mm solunun etrafında dönüyor
SARHOS_X = (-40.0, 175.0)             # arka ve ön sarhoş teker (bilye)
SEPET = (168.0, 0.0)                  # sepetin merkezi, kol ekseninden 168 mm
SEPET_IC = (60.0, 100.0)              # iç ölçü x, y: 2 sıra x 3 yuva, her yuva 30 x 33 mm
SEPET_YUKSEKLIK = 25.0                # kenar yüksekliği (şasi üstünden)
SEPET_TABAN = 15.0                     # yuva tabanı şasiden yukarıda: kol 153 mm'de en az z 23'e inebiliyor (16.12)
KAMERA = (40.0, -100.0, 280.0)        # direğin tepesi: kolun yanında; sepetin üstünden x 263 bölgesini görür
KAMERA_EGIM = 42.0                    # aşağı bakış (derece): görüş yerde ~x 190 (şasi ucu) .. ~730 mm

# Adım 4b: zemin homografisi için yere konan satranç tahtası (sadece kalibrasyon dünyasında)
ZEMIN_KARE_MM = 30.0
ZEMIN_KARE_SAYISI = 8
ZEMIN_TAHTA_X0 = 250.0                # kola yakın kenar: daha yakında sepet köşeyi kapatıyor
ZEMIN_TAHTA_Y = -100.0                # tahtanın orta çizgisi = kameranın y'si (görüntünün ortasına düşsün)

# Adım 4d: yuvalı sepet. Ön sıra küpler, arka sıra silindirler; her sırada 3 yuva (sol, orta, sağ)
SIRA_X = {"kup": SEPET[0] + SEPET_IC[0] / 4, "silindir": SEPET[0] - SEPET_IC[0] / 4}
YUVA_Y = (SEPET_IC[1] / 3, 0.0, -SEPET_IC[1] / 3)


def yuvalar(sinif):
    """Bir sınıfın 3 yuvasının merkezi [(x, y)], kol eksenine göre mm."""
    return [(SIRA_X[sinif], SEPET[1] + y) for y in YUVA_Y]

# Adım 4e: oda görevi. Rover'ın başlangıç duruşu = yanaşma duruşu = oda orijini (0, 0, 0°).
# Yanaşınca kol nesneleri sürmeden iki alana bırakır: yer bandının ortası, taban ±30°.
BIRAKMA_R = 263.0                                 # kol ekseninden uzaklık (yer bandı 232-295)
BIRAKMA_ACI = {"kup": 30.0, "silindir": -30.0}    # sol küp, sağ silindir (taban açısı, derece)
BIRAKMA_ALAN = (60.0, 130.0)                      # alan boyu: radyal x teğet (mm), 5 nesne yan yana
ARUCO_ID = 0                                      # sözlük DICT_4X4_50
ARUCO_KENAR = 120.0                               # siyah çerçeve dahil dış kenar (mm)
ARUCO_MERKEZ = (480.0, -100.0)                    # yerde, kameranın tam önünde (kameranın y'si)


def birakma_merkezi(sinif):
    """Bir sınıfın bırakma alanının merkezi (x, y), kol eksenine göre mm."""
    a = math.radians(BIRAKMA_ACI[sinif])
    return (BIRAKMA_R * math.cos(a), BIRAKMA_R * math.sin(a))

BIRAKMA_ARALIK = 26.0                             # alanda yan yana iki nesne arası (20 mm nesne + 6 mm boşluk)


def birakma_noktasi(sinif, sira):
    """Bırakma alanındaki sira'ıncı yer (0..4), kol eksenine göre mm.
    Merkezden teğet yönde (alanın uzun kenarı boyunca) -52, -26, 0, +26, +52 mm."""
    a = math.radians(BIRAKMA_ACI[sinif])
    mx, my = birakma_merkezi(sinif)
    t = (sira - 2) * BIRAKMA_ARALIK
    return (mx - t * math.sin(a), my + t * math.cos(a))

"""Robot Kol V3 - rover ölçüleri (mm). Gazebo dünyası, URDF ve görev buradan okur.
Rover çerçevesi: başlangıç = kol tabanının dönme ekseninin YERDEKİ izdüşümü, x ileri, z yukarı.
Yerleşim (10.12 kararı): kol arkada öne bakar, sepet ortada (kol ekseninden 150-200 mm), küp önde yerde.
VARSAYIM: şasi kiti seçilince güncellenecek."""
SASI_YUKSEKLIK = 30.0                 # kol tabanı (şasi üstü) yerden
SASI_X = (-60.0, 200.0)               # şasinin arka ve ön kenarı
SASI_GENISLIK = 200.0
SASI_KALINLIK = 3.0
TEKER_YARICAP = 32.5                  # 65 mm TT tekeri
TEKER_GENISLIK = 26.0
TEKER_X = 60.0                        # tahrik tekerlerinin aksı
TEKER_ARALIK = 230.0                  # iki teker merkezi arası (şasinin iki yanında)
SARHOS_X = (-40.0, 175.0)             # arka ve ön sarhoş teker (bilye)
SEPET = (172.0, 0.0)                  # sepetin merkezi, kol ekseninden 172 mm
SEPET_IC = (50.0, 70.0)               # iç ölçü x, y
SEPET_YUKSEKLIK = 25.0                # kenar yüksekliği (şasi üstünden)
KAMERA = (40.0, -100.0, 280.0)        # direğin tepesi: kolun yanında; sepetin üstünden x 263 bölgesini görür
KAMERA_EGIM = 42.0                    # aşağı bakış (derece): görüş yerde ~x 190 (şasi ucu) .. ~730 mm

# Adım 4b: zemin homografisi için yere konan satranç tahtası (sadece kalibrasyon dünyasında)
ZEMIN_KARE_MM = 30.0
ZEMIN_KARE_SAYISI = 8
ZEMIN_TAHTA_X0 = 250.0                # kola yakın kenar: daha yakında sepet köşeyi kapatıyor
ZEMIN_TAHTA_Y = -100.0                # tahtanın orta çizgisi = kameranın y'si (görüntünün ortasına düşsün)
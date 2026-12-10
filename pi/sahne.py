"""Robot Kol V3 - masa sahnesinin ölçüleri (mm). Gazebo dünyası, homografi, tespit ve görev hepsi buradan okur.
MK2'nin masa yüzeyine ulaştığı bant (aşağı L ara parçası, düşüş 80 mm, kütüphane sınırları): kol ekseninden
~217-309 mm, taban ±45°. Tahta bu bandı ortalayacak şekilde konur; nesneler bandın içindeki karelerde.
VARSAYIM: ölçüler gerçek düzenekten ölçülünce güncellenecek."""
KARE_MM = 25.0
KARE_SAYISI = 8
TAHTA_KALINLIK = 3.0
TAHTA_X0 = 163.0                                    # tahtanın kola yakın kenarı
TAHTA_ORTA = (TAHTA_X0 + KARE_MM * KARE_SAYISI / 2, 0.0)
KAMERA = (TAHTA_ORTA[0], 0.0, 450.0)                # tahtanın ortasının 45 cm üstü, dik aşağı
KUTU = {"kup": (122.0, -118.0), "silindir": (122.0, 118.0)}   # tepsiler: tahtanın kola yakın köşelerinin yanında
KUTU_KENAR = 70.0


def kare_merkezi(sutun, satir):
    """Karenin (x, y) merkezi: satır ileri (x), sütun yanlara (y)."""
    return (TAHTA_X0 + (satir + 0.5) * KARE_MM, (sutun + 0.5 - KARE_SAYISI / 2) * KARE_MM)

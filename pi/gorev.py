"""Robot Kol V3 - görev planı. Saf fonksiyonlar: nesne bilgisi alır, ara nokta / açı listesi döndürür.
RobotKol2 pi/gorev.py ile aynı akış; kinematik MK2, ölçüler sahne.py."""
from kinematik_mk2 import ters_3b
from sahne import KUTU, TAHTA_KALINLIK
import rover as r

Z_GUVENLI = 70.0                                              # nesnelerin üstünden geçiş yüksekliği
Z_BIRAK = 60.0                                                # tepsinin üstünde bırakma yüksekliği
KISKAC_ACIK, KISKAC_KAPALI = 85.0, 25.0                       # VARSAYIM: kıskaç servo açısı, ölçülecek


def ara_noktalar(nesne):
    """Nesneyi alıp tepsisine bırakmak için sıralı [(ad, (x, y, z), kıskaç açısı)] listesi."""
    x, y = nesne["xy"]
    z_tut = TAHTA_KALINLIK + nesne["h"] / 2                   # nesnenin ortasından tut
    kx, ky = KUTU[nesne["sinif"]]
    return [
        ("ustune", (x, y, Z_GUVENLI), KISKAC_ACIK),
        ("in", (x, y, z_tut), KISKAC_ACIK),
        ("kapat", (x, y, z_tut), KISKAC_KAPALI),
        ("kaldir", (x, y, Z_GUVENLI), KISKAC_KAPALI),
        ("kutuya", (kx, ky, Z_BIRAK), KISKAC_KAPALI),
        ("birak", (kx, ky, Z_BIRAK), KISKAC_ACIK),
    ]

def yerden_ara_noktalar(xy, h, sinif, yuva):
    """Yerdeki nesneyi alıp sepetin yuvasına bırakmak için sıralı ara noktalar (kol tabanına göre mm)."""
    x, y = xy
    z_tut = h / 2 - r.SASI_YUKSEKLIK                          # yer, kol tabanından 30 mm aşağıda
    yx, yy = r.yuvalar(sinif)[yuva]                           # yuva: 0 sol, 1 orta, 2 sağ
    z_yuva = r.SEPET_YUKSEKLIK + h / 2 + 5                    # nesnenin altı, kenarın 5 mm üstünde
    return [
        ("ustune", (x, y, Z_GUVENLI), KISKAC_ACIK),
        ("in", (x, y, z_tut), KISKAC_ACIK),
        ("kapat", (x, y, z_tut), KISKAC_KAPALI),
        ("kaldir", (x, y, Z_GUVENLI), KISKAC_KAPALI),
        ("yuvaya", (yx, yy, Z_GUVENLI), KISKAC_KAPALI),
        ("in_yuva", (yx, yy, z_yuva), KISKAC_KAPALI),
        ("birak", (yx, yy, z_yuva), KISKAC_ACIK),
        ("cik", (yx, yy, Z_GUVENLI), KISKAC_ACIK),
    ]

def yuvadan_ara_noktalar(sinif, yuva, hedef, h):
    """Sepetin yuvasındaki nesneyi alıp yerde hedef (x, y)'ye bırakmak için sıralı ara noktalar (kol tabanına göre mm).
    yerden_ara_noktalar'ın tersi."""
    yx, yy = r.yuvalar(sinif)[yuva]
    z_al = r.SEPET_TABAN + h / 2                              # nesnenin ortası: yuva tabanının h/2 üstü
    hx, hy = hedef
    z_yer = h / 2 - r.SASI_YUKSEKLIK                          # yer, kol tabanından 30 mm aşağıda
    return [
        ("ustune", (yx, yy, Z_GUVENLI), KISKAC_ACIK),
        ("in_yuva", (yx, yy, z_al), KISKAC_ACIK),
        ("kapat", (yx, yy, z_al), KISKAC_KAPALI),
        ("kaldir", (yx, yy, Z_GUVENLI), KISKAC_KAPALI),
        ("hedefe", (hx, hy, Z_GUVENLI), KISKAC_KAPALI),
        ("in_yer", (hx, hy, z_yer), KISKAC_KAPALI),
        ("birak", (hx, hy, z_yer), KISKAC_ACIK),
        ("cik", (hx, hy, Z_GUVENLI), KISKAC_ACIK),
    ]

def acilara_cevir(noktalar):
    """Ara noktaları [(ad, (taban, ust, tahrik, kiskac))] listesine çevirir; biri bile ulaşılamıyorsa None."""
    sonuc = []
    for ad, (x, y, z), kiskac in noktalar:
        a = ters_3b(x, y, z)
        if a is None:
            return None
        sonuc.append((ad, a + (kiskac,)))
    return sonuc

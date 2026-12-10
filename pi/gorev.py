"""Robot Kol V3 - görev planı. Saf fonksiyonlar: nesne bilgisi alır, ara nokta / açı listesi döndürür.
RobotKol2 pi/gorev.py ile aynı akış; kinematik MK2, ölçüler sahne.py."""
from kinematik_mk2 import ters_3b
from sahne import KUTU, TAHTA_KALINLIK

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


def acilara_cevir(noktalar):
    """Ara noktaları [(ad, (taban, ust, tahrik, kiskac))] listesine çevirir; biri bile ulaşılamıyorsa None."""
    sonuc = []
    for ad, (x, y, z), kiskac in noktalar:
        a = ters_3b(x, y, z)
        if a is None:
            return None
        sonuc.append((ad, a + (kiskac,)))
    return sonuc

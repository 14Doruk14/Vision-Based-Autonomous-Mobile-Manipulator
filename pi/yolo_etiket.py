"""B9: Gazebo yer gerçeğinden YOLO etiketi - her nesnenin 3B kutusunu kamera görüntüsüne izdüşür."""
import math
import numpy as np
import rover as r
import homografi as hg

NESNE_BOY = 20.0        # küp kenarı = silindir çapı = yükseklik (mm)


def kose_noktalari(sekil, x, y, donme):
    """Nesnenin dış hatlarını veren 3B noktalar: [((x, y), z), ...] mm, odaya göre.
    Küp: 4 taban köşesi, silindir: çember üstünde 16 nokta; her biri yerde (z 0) ve tepede (z 20)."""
    yari = NESNE_BOY / 2
    if sekil == "kup":
        a = math.radians(donme)
        taban = [(x + dx * math.cos(a) - dy * math.sin(a), y + dx * math.sin(a) + dy * math.cos(a))
                 for dx, dy in ((yari, yari), (yari, -yari), (-yari, -yari), (-yari, yari))]
    else:
        taban = [(x + yari * math.cos(t), y + yari * math.sin(t))
                 for t in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
    return [(p, z) for p in taban for z in (0.0, NESNE_BOY)]

def rovere_cevir(xy, rover_yeri):
    """Odaya göre (x, y) -> rover'a göre (x ileri, y sol) mm. harita.odaya_cevir'in tersi."""
    rx, ry, derece = rover_yeri
    a = math.radians(derece)
    dx, dy = xy[0] - rx, xy[1] - ry
    return (math.cos(a) * dx + math.sin(a) * dy,
            -math.sin(a) * dx + math.cos(a) * dy)


def yere_dusur(xy, z):
    """Rover'a göre z mm yükseklikteki nokta, kameradan bakınca yerde nereye düşer (mm).
    tespit.yukseklik_duzelt'in tersi: o 'görünen -> gerçek', bu 'gerçek -> görünen'."""
    kx, ky, hc = r.KAMERA
    oran = hc / (hc - z)
    return (kx + (xy[0] - kx) * oran, ky + (xy[1] - ky) * oran)

EN_YAKIN_X = 150.0      # rover'a göre bundan yakın nokta kameranın görüşünde değil (görüş yerde x ~190'dan başlar)


def kutu(sekil, x, y, donme, rover_yeri, H):
    """Nesnenin görüntüdeki kutusu (u0, v0, u1, v1) piksel. Bir noktası çok yakın/arkadaysa None."""
    pikseller = []
    for p, z in kose_noktalari(sekil, x, y, donme):         # 1. odadaki köşeler
        gx, gy = rovere_cevir(p, rover_yeri)                 # 2. rover'a göre
        if gx < EN_YAKIN_X:
            return None
        pikseller.append(yere_dusur((gx, gy), z))            # 3. kameradan bakınca yerdeki iz
    uv = np.array(hg.mm_piksel(H, pikseller)).reshape(-1, 2) # 4. piksel
    (u0, v0), (u1, v1) = uv.min(axis=0), uv.max(axis=0)
    return float(u0), float(v0), float(u1), float(v1)

SINIFLAR = ("kup", "silindir")     # YOLO sınıf numarası = bu listedeki sıra
EN_AZ_GORUNEN = 0.4                # kutunun en az bu kadarı görüntünün içinde olmalı


def yolo_satiri(k, sinif, genislik=1280, yukseklik=720):
    """Piksel kutusu -> YOLO satırı 'sınıf xc yc w h' (0-1). Görüntüye kırpar; çoğu dışarıdaysa None."""
    u0, v0, u1, v1 = k
    alan = (u1 - u0) * (v1 - v0)
    u0, u1 = max(u0, 0), min(u1, genislik)                  # görüntü kenarına kırp
    v0, v1 = max(v0, 0), min(v1, yukseklik)
    if u1 <= u0 or v1 <= v0 or (u1 - u0) * (v1 - v0) < EN_AZ_GORUNEN * alan:
        return None                                         # tamamen ya da çoğu dışarıda
    return (f"{SINIFLAR.index(sinif)} {(u0 + u1) / 2 / genislik:.6f} {(v0 + v1) / 2 / yukseklik:.6f} "
            f"{(u1 - u0) / genislik:.6f} {(v1 - v0) / yukseklik:.6f}")


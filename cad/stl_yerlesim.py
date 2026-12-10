"""MK2 STL parçalarını URDF çubuklarına oturtan dönüşümler.

Her parça için STL'deki iki pim deliği verilir (A = çubuğun eklemi, B = çubuk boyunca sonraki pim).
Dönüşüm: A -> çubuk çerçevesinin başlangıcı, A->B -> +x, pim ekseni -> y (çubukların dönme ekseni).
Pim ekseni etrafında iki çözüm var (parça ters çevrilmiş); 'ucuncu' noktası verilen parçalarda
o noktanın beklenen tarafa düştüğü çözüm seçilir.

Çalıştır:  python stl_yerlesim.py        -> yerlesim.json (xacro üretici bunu okur) + ekrana tablo
Ölçüler mm (STL), çıktı metre/radyan.
"""
import json
import math
import os
import numpy as np
import trimesh

BURASI = os.path.dirname(os.path.abspath(__file__))
STL = os.path.join(BURASI, "mk2_stl")

# parça: (stl, pim ekseni (0=x,1=y,2=z), A, B, üçüncü nokta ve beklenen işareti (z'si + ya da -) ya da None)
# A, B: pim ekseni dışındaki iki koordinat, artan eksen sırasıyla (ör. eksen 0 ise (y, z))
PARCALAR = {
    "ust_kol":       ("EBAmk2_002_mainarm.STL",        2, (16.0, 16.0), (16.0, 151.0), None),
    "tahrik_kolu":   ("EBAmk2_003_varm.STL",           2, (72.0, 15.0), (15.0, 15.0), None),
    "tahrik_cubugu": ("EBAmk2_004_link135.STL",        2, (7.0, 7.0), (7.0, 142.0), None),
    "on_kol":        ("EBAmk2_006_horarm__.STL",       0, (152.9, 30.4), (6.5, 17.6), ((152.9, 41.4), +1)),
    "on_kol_plaka":  ("EBAmk2_006_horarm_plate.STL",   0, (152.9, 30.2), (6.5, 17.4), ((152.9, 41.2), +1)),
    "pasif_cubuk":   ("EBAmk2_005_link135angled.STL",  2, (20.2, 7.6), (20.2, 142.6), None),
    # üçgen: x 5->3 (arka), 4 aşağıda kalmalı (5->4 = 5->3 açısı - 111.4)
    "ucgen":         ("EBAmk2_007_trialink.STL",       2, (41.9, 9.1), (6.4, 33.3), ((77.4, 33.4), -1)),
    "ust_cubuk":     ("EBAmk2_008_link147_new.STL",    2, (6.6, 6.6), (6.6, 153.6), None),
    # ön üçgen: x 7->6; kıskaç tabanı (alt yüz, z~0.5) çubuğun ALTINDA kalmalı
    "tabla":         ("EBAmk2_009_trialinkfront.STL",  1, (34.5, 7.0), (6.6, 39.7), ((20.0, 0.5), -1)),
}


def _uc_boyut(ax, iki, orta):
    """Pim ekseni dışındaki iki koordinat + eksendeki orta değer -> 3B nokta."""
    p = [0.0, 0.0, 0.0]
    diger = [i for i in range(3) if i != ax]
    p[diger[0]], p[diger[1]] = iki
    p[ax] = orta
    return np.array(p)


def _rpy(R):
    """URDF sabit-eksen roll-pitch-yaw (R = Rz(yaw) Ry(pitch) Rx(roll)); ±90° pitch kilidi scipy ile çözülür."""
    from scipy.spatial.transform import Rotation
    rpy = Rotation.from_matrix(R).as_euler("xyz")      # küçük harf = sabit eksenler = URDF rpy
    geri = Rotation.from_euler("xyz", rpy).as_matrix()
    assert np.allclose(geri, R, atol=1e-6), "rpy dönüşümü hatalı"
    return tuple(float(v) for v in rpy)


def yerlesim(stl, ax, A, B, ucuncu):
    m = trimesh.load(os.path.join(STL, stl))
    orta = (m.bounds[0][ax] + m.bounds[1][ax]) / 2.0
    a3, b3 = _uc_boyut(ax, A, orta), _uc_boyut(ax, B, orta)
    ex = (b3 - a3) / np.linalg.norm(b3 - a3)
    eks = np.zeros(3)
    eks[ax] = 1.0
    secenek = []
    for s in (+1.0, -1.0):
        ey = s * eks
        ez = np.cross(ex, ey)
        R = np.vstack([ex, ey, ez])          # satırlar: çubuk eksenleri STL koordinatında
        secenek.append(R)
    R = secenek[0]
    if ucuncu is not None:
        nokta, isaret = ucuncu
        c3 = _uc_boyut(ax, nokta, orta)
        for Rs in secenek:
            if np.sign((Rs @ (c3 - a3))[2]) == isaret:
                R = Rs
                break
    # çubuktaki nokta = R (STL noktası - A)  ->  URDF görseli: dönüş R, öteleme -R A
    t = -R @ a3
    return {"xyz": [round(float(v) / 1000.0, 5) for v in t], "rpy": [round(v, 5) for v in _rpy(R)],
            "uzunluk": round(float(np.linalg.norm(b3 - a3)) / 1000.0, 5)}


if __name__ == "__main__":
    sonuc = {}
    for ad, (stl, ax, A, B, uc) in PARCALAR.items():
        sonuc[ad] = dict(stl=stl, **yerlesim(stl, ax, A, B, uc))
        print(f"{ad:14s} uzunluk {sonuc[ad]['uzunluk'] * 1000:6.1f} mm  xyz {sonuc[ad]['xyz']}  rpy {sonuc[ad]['rpy']}")
    with open(os.path.join(BURASI, "yerlesim.json"), "w", encoding="utf-8") as f:
        json.dump(sonuc, f, indent=1)

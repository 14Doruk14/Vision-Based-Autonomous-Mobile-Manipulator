"""MK2 URDF'ini üretir ve bir yan görünüm önizlemesiyle kinematiğe karşı sınar.

Ölçüler tek yerden gelir: çubuk boyları ve pimler kinematik_mk2.py'den, STL yerleşimleri stl_yerlesim.py'den.
Çalıştır:  python urdf_olustur.py
  -> ../ros2/kol3_ros/urdf/kol3.urdf
  -> ../goruntuler/urdf_onizleme.png  (STL'ler + kinematik noktaları, 3 duruş)
Kapalı zincir: URDF ağaç olmalı, o yüzden pasif çubukların açıları eklem_yayinci'de ileri()'den hesaplanır.
"""
import math
import os
import sys
import numpy as np

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(BURASI, "..", "pi"))
import kinematik_mk2 as k          # noqa: E402
import rover as rv                 # noqa: E402  (rover ölçüleri; 'r' adı aşağıda renk için kullanılıyor)
from stl_yerlesim import PARCALAR, yerlesim   # noqa: E402

PAKET = "kol3_ros"
CIKTI = os.path.join(BURASI, "..", "ros2", PAKET, "urdf", "kol3.urdf")
CIKTI_ROVER = os.path.join(BURASI, "..", "ros2", PAKET, "urdf", "kol3_rover.urdf")

# Yan konumlar (m): kolun genişliğinde her çubuk hangi düzlemde (yaklaşık, sadece görüntü için)
Y_TAHRIK = 0.028        # tahrik kolu + tahrik çubuğu (ana kolun karşı tarafı)
Y_PASIF = -0.024        # arka çubuk, üçgen, üst çubuk (001_base'deki 2 pimi bu yanda)


def _mm(v):
    return v / 1000.0


def eklemler():
    """(ad, ebeveyn, (x, y, z) m, eksen) listesi; çocuk çubuk eklemin adından '_eklem' atılmış hali."""
    p1, p2 = k.P1, k.P2
    a54 = math.radians(math.degrees(math.atan2(p2[1] - p1[1], p2[0] - p1[0])) - k.UCGEN_TEPE
                       - math.degrees(math.atan2(p2[1] - p1[1], p2[0] - p1[0])))
    d12 = math.dist(p1, p2)
    return [
        ("ust_kol", "donen_taban", (0.0, 0.0, _mm(p1[1]))),
        ("tahrik_kolu", "donen_taban", (0.0, Y_TAHRIK, _mm(p1[1]))),
        ("tahrik_cubugu", "tahrik_kolu", (_mm(k.L["1-V"]), 0.0, 0.0)),
        ("on_kol", "ust_kol", (_mm(k.L["1-5"]), 0.0, 0.0)),
        ("pasif_cubuk", "donen_taban", (_mm(p2[0]), Y_PASIF, _mm(p2[1]))),
        ("ucgen", "ust_kol", (_mm(k.L["1-5"]), Y_PASIF, 0.0)),
        # üçgen çerçevesinde x = 5->3; 4 ondan UCGEN_TEPE kadar saat yönünde
        ("ust_cubuk", "ucgen", (_mm(d12 * math.cos(a54)), -Y_PASIF, _mm(d12 * math.sin(a54)))),
        ("tabla", "on_kol", (_mm(k.L["5-7"]), 0.0, 0.0)),
    ]


def _yon(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def eklem_acilari(taban_deg, ust_deg, tahrik_deg):
    """kinematik_mk2.urdf_eklem_acilari -> {çubuk adı: açı} (eklem_yayinci aynı fonksiyonu kullanır)."""
    q = k.urdf_eklem_acilari(taban_deg, ust_deg, tahrik_deg)
    return {ad.replace("_eklem", ""): v for ad, v in zip(k.URDF_EKLEMLER, q)}


# ---------- sabit parçalar (taban) ve kıskaç: STL -> çubuk dönüşümleri (mm) ----------
def _T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


# 001_base: dönme ekseni STL (40, 46), ileri = STL +y, omuz pimi z 43 -> kol tabanından 92 (49 yukarı kaydır)
T_DONEN = _T(np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], float), [-46.0, 40.0, k.P1[1] - 43.0])
# 012_mainbase: dönme ekseni STL (34, 45), uzun tarafı (servo dişlisi) geride
T_ANA = _T(np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1]], float), [34.0, 45.0, 0.0])
# 014_claw_base, 009 ön üçgenin altına (yaklaşık: vida çizgisi x 20.5 <-> 17.4, ortalı, üst yüz 009 tabanına)
T_009_KISKAC = _T(np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1]], float), [17.4 + 20.5, 11.3 + 12.6, -24.7])


def _rpy(R):
    from scipy.spatial.transform import Rotation
    return [float(v) for v in Rotation.from_matrix(R).as_euler("xyz")]


def _T_yer(y):
    """stl_yerlesim çıktısı -> 4x4 (mm)."""
    from scipy.spatial.transform import Rotation
    return _T(Rotation.from_euler("xyz", y["rpy"]).as_matrix(), np.array(y["xyz"]) * 1000.0)


def gorseller():
    """{çubuk: [(stl, 4x4 mm STL->çubuk, renk)]}"""
    g = {}
    for ad, (stl, ax, A, B, uc) in PARCALAR.items():
        cubuk = "on_kol" if ad == "on_kol_plaka" else ad
        g.setdefault(cubuk, []).append((stl, _T_yer(yerlesim(stl, ax, A, B, uc)), "turuncu"))
    g["base_link"] = [("EBAmk2_012_mainbase.STL", T_ANA, "gri")]
    g["donen_taban"] = [("EBAmk2_001_base.STL", T_DONEN, "gri")]
    g["tabla"].append(("EBAmk2_014_claw_base.STL", g["tabla"][0][1] @ T_009_KISKAC, "koyu"))
    return g


def kiskac_ucu():
    """Tutma noktası M, tabla çerçevesinde (m). Tabla x'i = 7->6 yönü."""
    p = k.ileri(80.0, 200.0)
    a76 = _yon(p[7], p[6])
    o = k.kiskac_ofseti()
    c, s = math.cos(-a76), math.sin(-a76)
    return (_mm(c * o[0] - s * o[1]), 0.0, _mm(s * o[0] + c * o[1]))

def rover_gorselleri():
    """Rover gövdesi basit şekillerle: (ad, geometri, (x, y, z) mm, rpy, renk). Ölçüler rover.py'den."""
    x0, x1 = rv.SASI_X
    h, kal = rv.SASI_YUKSEKLIK, rv.SASI_KALINLIK
    (sx, sy), (ix, iy) = rv.SEPET, rv.SEPET_IC
    kx, ky, kz = rv.KAMERA

    def kutu(a, b, c):
        return f'<box size="{_mm(a):.4f} {_mm(b):.4f} {_mm(c):.4f}"/>'

    teker = f'<cylinder radius="{_mm(rv.TEKER_YARICAP):.4f}" length="{_mm(rv.TEKER_GENISLIK):.4f}"/>'
    return [
        ("sasi", kutu(x1 - x0, rv.SASI_GENISLIK, kal), ((x0 + x1) / 2, 0, h - kal / 2), (0, 0, 0), "gri"),
        ("sol_teker", teker, (rv.TEKER_X, rv.TEKER_ARALIK / 2, rv.TEKER_YARICAP), (math.pi / 2, 0, 0), "koyu"),
        ("sag_teker", teker, (rv.TEKER_X, -rv.TEKER_ARALIK / 2, rv.TEKER_YARICAP), (math.pi / 2, 0, 0), "koyu"),
        ("sepet", kutu(ix + 4, iy + 4, rv.SEPET_YUKSEKLIK), (sx, sy, h + rv.SEPET_YUKSEKLIK / 2), (0, 0, 0), "sepet"),
        ("direk", kutu(12, 12, kz - h), (kx, ky, (h + kz) / 2), (0, 0, 0), "koyu"),
    ]

def urdf_yaz(rover=False):
    renk = {"turuncu": "1.0 0.45 0.05 1", "gri": "0.55 0.55 0.55 1", "koyu": "0.2 0.2 0.2 1", "sepet": "0.55 0.55 0.55 0.4"}
    g = gorseller()
    out = ['<?xml version="1.0"?>', '<!-- urdf_olustur.py ÜRETTİ, elle değiştirme -->', '<robot name="robot_kol_v3">']
    for ad, rgba in renk.items():
        out.append(f'  <material name="{ad}"><color rgba="{rgba}"/></material>')
    if rover:                                   # kök: rover (yerde, kol ekseninin altı); kol şasinin üstüne sabit
        out.append('  <link name="rover">')
        for ad, geo, (x, y, z), rpy, renk_adi in rover_gorselleri():
            out.append(f'    <visual name="{ad}"><origin xyz="{_mm(x):.4f} {_mm(y):.4f} {_mm(z):.4f}" '
                       f'rpy="{rpy[0]:.4f} {rpy[1]:.4f} {rpy[2]:.4f}"/>'
                       f'<geometry>{geo}</geometry><material name="{renk_adi}"/></visual>')
        out.append('  </link>')
        out.append(f'  <joint name="rover_kol" type="fixed"><parent link="rover"/><child link="base_link"/>'
                   f'<origin xyz="0 0 {_mm(rv.SASI_YUKSEKLIK):.4f}"/></joint>')

    def link(ad):
        out.append(f'  <link name="{ad}">')
        for stl, T, r in g.get(ad, []):
            xyz = " ".join(f"{v / 1000.0:.5f}" for v in T[:3, 3])
            rpy = " ".join(f"{v:.5f}" for v in _rpy(T[:3, :3]))
            out.append(f'    <visual><origin xyz="{xyz}" rpy="{rpy}"/>'
                       f'<geometry><mesh filename="package://{PAKET}/meshes/{stl}" scale="0.001 0.001 0.001"/></geometry>'
                       f'<material name="{r}"/></visual>')
        out.append('  </link>')

    link("base_link")
    link("donen_taban")
    lo, hi = (math.radians(v) for v in k.TABAN_ARALIK)
    out.append(f'  <joint name="taban_eklem" type="revolute"><parent link="base_link"/><child link="donen_taban"/>'
               f'<axis xyz="0 0 1"/><limit lower="{lo:.4f}" upper="{hi:.4f}" effort="1" velocity="1"/></joint>')
    for ad, ebeveyn, (x, y, z) in eklemler():
        link(ad)
        out.append(f'  <joint name="{ad}_eklem" type="revolute"><parent link="{ebeveyn}"/><child link="{ad}"/>'
                   f'<origin xyz="{x:.5f} {y:.5f} {z:.5f}"/><axis xyz="0 -1 0"/>'
                   f'<limit lower="-6.3" upper="6.3" effort="1" velocity="1"/></joint>')
    m = kiskac_ucu()
    out.append('  <link name="kiskac_ucu"/>')
    out.append(f'  <joint name="kiskac_ucu_eklem" type="fixed"><parent link="tabla"/><child link="kiskac_ucu"/>'
               f'<origin xyz="{m[0]:.5f} {m[1]:.5f} {m[2]:.5f}"/></joint>')
    out.append('</robot>')
    cikti = CIKTI_ROVER if rover else CIKTI
    os.makedirs(os.path.dirname(cikti), exist_ok=True)
    with open(cikti, "w", encoding="utf-8") as f:
        f.write("\n".join(out) + "\n")
    return cikti


# ---------- önizleme: URDF ağacını kendimiz dolaşıp STL'leri yerleştiriyoruz ----------
def _rot_y_eksi(q):
    """'0 -1 0' ekseni etrafında q: x'i z'ye doğru çevirir (yan düzlemde saat yönünün tersi)."""
    c, s = math.cos(q), math.sin(q)
    return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


def cubuk_konumlari(taban, ust, tahrik):
    """Her çubuğun dünya dönüşümü (4x4, mm)."""
    q = eklem_acilari(taban, ust, tahrik)
    T = {"base_link": np.eye(4)}
    c, s = math.cos(q["taban"]), math.sin(q["taban"])
    T["donen_taban"] = _T(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), [0, 0, 0])
    for ad, ebeveyn, xyz in eklemler():
        T[ad] = T[ebeveyn] @ _T(np.eye(3), np.array(xyz) * 1000.0) @ _T(_rot_y_eksi(q[ad]), [0, 0, 0])
    m = np.array(kiskac_ucu()) * 1000.0
    T["kiskac_ucu"] = T["tabla"] @ _T(np.eye(3), m)
    return T


def onizleme(duruslar, dosya):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import trimesh
    g = gorseller()
    agler = {stl: trimesh.load(os.path.join(BURASI, "mk2_stl", stl)) for v in g.values() for stl, _, _ in v}
    renk = {"turuncu": "#ff7310", "gri": "#8a8a8a", "koyu": "#333333"}
    fig, axs = plt.subplots(1, len(duruslar), figsize=(6 * len(duruslar), 6))
    en_buyuk = 0.0
    for ax, (u, t) in zip(axs, duruslar):
        T = cubuk_konumlari(0.0, u, t)
        for cubuk, liste in g.items():
            for stl, Tv, r in liste:
                v = agler[stl].vertices[::3]
                w = (T[cubuk] @ Tv @ np.c_[v, np.ones(len(v))].T).T
                ax.scatter(w[:, 0], w[:, 2], s=0.2, color=renk[r], alpha=0.15)
        p = k.ileri(u, t)
        for ad in (1, 2, 3, 4, 5, 6, 7, "V", "R"):
            ax.plot(*p[ad], "o", color="tab:blue", ms=4)
            ax.annotate(str(ad), p[ad], textcoords="offset points", xytext=(4, 4), fontsize=8, color="tab:blue")
        # URDF'teki eklem yerleri kinematikle aynı mı?
        for ad, nokta in (("on_kol", 5), ("tabla", 7), ("ust_cubuk", 4), ("pasif_cubuk", 2)):
            en_buyuk = max(en_buyuk, math.dist((T[ad][0, 3], T[ad][2, 3]), p[nokta]))
        uc = (T["tahrik_cubugu"] @ _T(np.eye(3), [k.L["V-R"], 0, 0]))[[0, 2], 3]
        en_buyuk = max(en_buyuk, math.dist(uc, p["R"]))
        uc = (T["pasif_cubuk"] @ _T(np.eye(3), [k.L["1-5"], 0, 0]))[[0, 2], 3]
        en_buyuk = max(en_buyuk, math.dist(uc, p[3]))
        uc = (T["ust_cubuk"] @ _T(np.eye(3), [k.L["5-7"], 0, 0]))[[0, 2], 3]
        en_buyuk = max(en_buyuk, math.dist(uc, p[6]))
        m = k.tutma_noktasi(u, t)
        ax.plot(*m, "x", color="red", ms=10)
        ax.plot(T["kiskac_ucu"][0, 3], T["kiskac_ucu"][2, 3], "+", color="green", ms=14)
        en_buyuk = max(en_buyuk, math.dist((T["kiskac_ucu"][0, 3], T["kiskac_ucu"][2, 3]), m))
        ax.set_title(f"ana kol {u:.0f}°, tahrik {t:.0f}°")
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        ax.set_xlim(-120, 360)
        ax.set_ylim(-20, 330)
    fig.suptitle("MK2 URDF önizleme (yandan): turuncu = STL'ler, mavi = kinematik pimleri, "
                 "kırmızı x = M (kinematik), yeşil + = kiskac_ucu (URDF)")
    plt.tight_layout()
    plt.savefig(dosya, dpi=110)
    return en_buyuk


if __name__ == "__main__":
    print("yazıldı:", os.path.normpath(urdf_yaz()))
    print("yazıldı:", os.path.normpath(urdf_yaz(rover=True)))
    duruslar = []
    for u in (60.0, 90.0, 115.0):
        lo, hi = k.on_kol_sinir(u)
        duruslar.append((u, (lo + hi) / 2 + 180.0))
    hata = onizleme(duruslar, os.path.join(BURASI, "..", "goruntuler", "urdf_onizleme.png"))
    print(f"URDF eklemleri ile kinematik noktaları arasındaki en büyük fark: {hata:.2f} mm")

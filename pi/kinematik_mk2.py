"""Robot Kol V3 - EEZYbotARM MK2 geometrisi, ileri ve ters kinematik.
Sadece sayı alır, sayı döndürür (ekran, seri port, kamera yok).
RobotKol2/pi/kinematik.py ile AYNI arayüz: ileri, tutma_noktasi, ters, ters_3b, tutma_noktasi_3b.

Koordinatlar mm, yan düzlemde: x = ileri (taban açısı 0 iken), z = kol tabanının altından yukarı.
Noktalar: 1 = omuz (ana kol servosu ekseni), 5 = dirsek, 7 = bilek (ön kolun ucu),
          V = tahrik kolunun ucu, R = ön kolun arka ucu, M = kıskacın tutma noktası.

Kaynaklar:
- Çubuk uzunlukları: MK2 STL'lerinden delik merkezleri (cad/mk2_stl, 10.12.2026 ölçümü).
- L1 (omuz yüksekliği), uç ofseti, eklem sınırları: easyEEZYbotARM kinematic_model.py (EEZYbotARM_Mk2).
Bilek zinciri (STL ölçümü 10.12): taban pimleri 1-2 = 43, üçgen (007) 43/43/71, tepe açısı 111.4°,
ön üçgen (009) pimleri 43 -> iki paralelkenar. Sonuç: kıskaç her duruşta AYNI açıda kalır,
ama bu açı yatay değil: STL'lere göre ~9° (KISKAC_EGIM). Kesin değer ve yön montajdan sonra ölçülecek
(pim boşlukları birkaç derece daha ekleyebilir).
"""
import math

# Ana zincir: 1-V-R-5 paralelkenar (STL: 57.5 / 135.0 / 57.0 / 135.1)
L = {
    "1-5": 135.1,   # ana kol (EBAmk2_002_mainarm)
    "1-V": 57.5,    # tahrik kolu (EBAmk2_003_varm)
    "V-R": 135.0,   # tahrik çubuğu (EBAmk2_004_link135)
    "R-5": 57.0,    # ön kolun arka parçası (EBAmk2_006_horarm)
    "5-7": 147.0,   # ön kol (EBAmk2_006_horarm)
}
P1 = (0.0, 92.0)            # omuz: tabanın dönme ekseninde, kol tabanının altından 92 mm
# Bilek zinciri (pasif): 2 = arka çubuğun tabandaki pimi (001_base: omuzdan 37.9 geri, 20.2 yukarı)
P2 = (P1[0] - 37.9, P1[1] + 20.2)
UCGEN_TEPE = 111.4          # dirsek üçgeninin (007) tepe açısı; 5->4 = 5->3 açısı - bu
ON_UCGEN_ACI = 130.5        # ön üçgende (009) 7->6 pim çizgisinin kıskaç tabanına göre açısı (ileri = 0)

# Kıskaç: bilekten (7) tutma noktasına (M), kıskaç yatayken
KISKAC_ILERI = 87.0         # ileri (kütüphanedeki L4)
KISKAC_DUSUS = 100.0        # aşağı L ara parçası (V3 kıskacı, masa ve rover aynı; yerde 63 mm bant); standart ~0. Ölçülecek
KISKAC_EGIM = -9.0          # kıskacın yatayla sabit açısı (derece, eksi = burnu aşağı). STL tahmini, ÖLÇÜLECEK

# Eklem sınırları (kütüphane, deneysel)
UST_ARALIK = (39.0, 120.0)          # ana kolun yatayla açısı
TABAN_ARALIK = (-45.0, 45.0)        # taban dişli oranı ~1:2 -> 180 derecelik servo ile ±45


def on_kol_sinir(ust_deg):
    """Ön kolun (5->7) yatayla açısının alt/üst sınırı; ana kol açısına bağlı.
    Kütüphanedeki q3 sınırları göreli (q3 = ön kol - ana kol); burada mutlak açıya çevrildi."""
    q3_min = -0.6755 * ust_deg - 70.768
    q3_max = -0.7165 * ust_deg - 13.144
    return ust_deg + q3_min, ust_deg + q3_max


def aci_gecerli(ust_deg, tahrik_deg):
    """Ana kol ve tahrik açıları sınırların içinde mi? (tahrik = 1->V yönü, ön kol = tahrik + 180)"""
    if not UST_ARALIK[0] <= ust_deg <= UST_ARALIK[1]:
        return False
    on = _aci_normalle(tahrik_deg + 180.0)
    lo, hi = on_kol_sinir(ust_deg)
    return lo <= on <= hi


def _aci_normalle(a):
    """Açıyı -180..180 aralığına getir."""
    return (a + 180.0) % 360.0 - 180.0


def _polar(r, aci_deg):
    a = math.radians(aci_deg)
    return (r * math.cos(a), r * math.sin(a))


def ileri(ust_deg, tahrik_deg):
    """Model açılarından ana zincirin noktaları {ad: (x, z)}.
    ust_deg    = 1->5 ana kolun yatayla açısı
    tahrik_deg = 1->V tahrik kolunun yatayla açısı (paralelkenar: ön kol 5->7 bunun tam tersi yönde)"""
    p = {1: P1}
    u = _polar(L["1-5"], ust_deg)
    p[5] = (P1[0] + u[0], P1[1] + u[1])
    v = _polar(L["1-V"], tahrik_deg)
    p["V"] = (P1[0] + v[0], P1[1] + v[1])
    r = _polar(L["R-5"], tahrik_deg)
    p["R"] = (p[5][0] + r[0], p[5][1] + r[1])
    on = _polar(L["5-7"], tahrik_deg + 180.0)
    p[7] = (p[5][0] + on[0], p[5][1] + on[1])
    # bilek zinciri: iki paralelkenar -> 5->3 hep 1->2'ye, 7->6 hep 5->4'e paralel
    d12 = (P2[0] - P1[0], P2[1] - P1[1])
    p[2] = P2
    p[3] = (p[5][0] + d12[0], p[5][1] + d12[1])
    a54 = math.degrees(math.atan2(d12[1], d12[0])) - UCGEN_TEPE
    d54 = _polar(math.hypot(*d12), a54)
    p[4] = (p[5][0] + d54[0], p[5][1] + d54[1])
    p[6] = (p[7][0] + d54[0], p[7][1] + d54[1])
    return p


def kiskac_egimi_geometriden():
    """Kıskacın yatayla açısı, pimlerden: 7->6 çizgisinin açısı - parçadaki açısı. Ölçüm: ~-9 derece."""
    d12 = (P2[0] - P1[0], P2[1] - P1[1])
    a76 = math.degrees(math.atan2(d12[1], d12[0])) - UCGEN_TEPE
    return a76 - (180.0 - ON_UCGEN_ACI)


def kiskac_ofseti(dusus=None, egim=None):
    """7'den M'ye vektör (dx, dz). Kıskacın açısı sabit (paralelkenarlar), bu yüzden ofset de sabit:
    kıskaç çerçevesindeki (ileri, -düşüş) noktası eğim açısı kadar döndürülür."""
    d = KISKAC_DUSUS if dusus is None else dusus
    e = math.radians(KISKAC_EGIM if egim is None else egim)
    return (KISKAC_ILERI * math.cos(e) + d * math.sin(e),
            KISKAC_ILERI * math.sin(e) - d * math.cos(e))


def tutma_noktasi(ust_deg, tahrik_deg, dusus=None):
    """Kıskaç tutma noktası M (x, z) = bilek 7 + sabit ofset."""
    p7 = ileri(ust_deg, tahrik_deg)[7]
    o = kiskac_ofseti(dusus)
    return (p7[0] + o[0], p7[1] + o[1])


def ters(x, z, dusus=None):
    """M'nin (x, z)'de olması için (ust_deg, tahrik_deg); ulaşılamıyor ya da sınır dışıysa None.
    Kıskaç açısı sabit -> önce 7'nin yeri bulunur, sonra iki çubuklu (ana kol + ön kol) kapalı çözüm."""
    o = kiskac_ofseti(dusus)
    x7, z7 = x - o[0], z - o[1]
    dx, dz = x7 - P1[0], z7 - P1[1]
    r = math.hypot(dx, dz)
    a, b = L["1-5"], L["5-7"]
    if r > a + b or r < abs(a - b) or r < 1e-9:
        return None
    # kosinüs teoremi: omuzdaki iç açı; dirsek YUKARIDA olan çözüm
    ic = math.acos(max(-1.0, min(1.0, (a * a + r * r - b * b) / (2 * a * r))))
    ust = math.degrees(math.atan2(dz, dx) + ic)
    p5 = (P1[0] + a * math.cos(math.radians(ust)), P1[1] + a * math.sin(math.radians(ust)))
    on = math.degrees(math.atan2(z7 - p5[1], x7 - p5[0]))
    tahrik = _aci_normalle(on + 180.0)
    return (ust, tahrik) if aci_gecerli(ust, tahrik) else None


def ters_3b(x, y, z, dusus=None):
    """M'nin (x, y, z)'de olması için (taban_deg, ust_deg, tahrik_deg); yoksa None."""
    taban = math.degrees(math.atan2(y, x))
    if not TABAN_ARALIK[0] <= taban <= TABAN_ARALIK[1]:
        return None
    duzlem = ters(math.hypot(x, y), z, dusus)
    return None if duzlem is None else (taban,) + duzlem


def tutma_noktasi_3b(taban_deg, ust_deg, tahrik_deg, dusus=None):
    """Üç açıdan M'nin (x, y, z) konumu."""
    m = tutma_noktasi(ust_deg, tahrik_deg, dusus)
    a = math.radians(taban_deg)
    return (m[0] * math.cos(a), m[0] * math.sin(a), m[1])


# ---------- URDF (RViz/Gazebo) için ----------
URDF_EKLEMLER = ["taban_eklem", "ust_kol_eklem", "tahrik_kolu_eklem", "tahrik_cubugu_eklem", "on_kol_eklem",
                 "pasif_cubuk_eklem", "ucgen_eklem", "ust_cubuk_eklem", "tabla_eklem"]


def _yon(a, b):
    """a'dan b'ye giden çizginin yataydan açısı (radyan)."""
    return math.atan2(b[1] - a[1], b[0] - a[0])


def urdf_eklem_acilari(taban_deg, ust_deg, tahrik_deg):
    """3 servo açısından URDF'teki 9 eklemin açısı (radyan, URDF_EKLEMLER sırasıyla).
    URDF'te her eklem ebeveynine göre döner: çocuk mutlak açısı - ebeveyn mutlak açısı.
    Kapalı zincir URDF'e sığmaz, pasif çubukların açıları burada ileri()'den hesaplanır."""
    p = ileri(ust_deg, tahrik_deg)
    u, t = math.radians(ust_deg), math.radians(tahrik_deg)
    a53, a57 = _yon(p[5], p[3]), _yon(p[5], p[7])
    return [math.radians(taban_deg), u, t,
            _yon(p["V"], p["R"]) - t,      # tahrik çubuğu, tahrik kolunun ucunda
            a57 - u,                       # ön kol, ana kolun ucunda
            _yon(p[2], p[3]),              # arka pasif çubuk, tabanda
            a53 - u,                       # dirsek üçgeni, ana kolun ucunda
            _yon(p[4], p[6]) - a53,        # üst çubuk, üçgenin 4 piminde
            _yon(p[7], p[6]) - a57]        # ön üçgen (kıskaç tablası), ön kolun ucunda

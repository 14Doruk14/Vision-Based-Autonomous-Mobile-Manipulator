"""Adım 4j (B8b): rover kamerasında şekil ve küp açısı, 180 etiketli görüntüde."""
import os
import csv
import cv2
import numpy as np
import tespit
import rover

KLASOR = os.path.dirname(os.path.abspath(__file__))
VERI = os.path.join(KLASOR, "..", "olcumler", "b8b")
H = np.load(os.path.join(KLASOR, "zemin_H.npy"))

with open(os.path.join(VERI, "etiketler.csv"), encoding="utf-8") as f:
    etiketler = list(csv.DictReader(f))
print(len(etiketler), "görüntü, ilki:", etiketler[0])

NESNE_H = 20.0              # küp ve silindir boyu (mm)
AYAK = rover.KAMERA[:2]     # kameranın zemindeki dik izdüşümü (x, y)
HC = rover.KAMERA[2]        # kameranın zeminden yüksekliği (mm)


def ust_yuz_bul(goruntu, hedef_xy):
    """Etiketteki yere en yakın nesnenin zemine düzleştirilmiş üst yüzü ve uzaklığı (mm)."""
    en_iyi, en_yakin = None, float("inf")
    for leke in tespit.nesneleri_bul(tespit.nesne_maskesi(goruntu)):
        nokta = tespit.ust_yuz_zeminde(goruntu, leke["kontur"], H, NESNE_H, AYAK, HC)
        if nokta is None:
            continue
        uzaklik = np.hypot(*(nokta.mean(axis=0) - hedef_xy))
        if uzaklik < en_yakin:
            en_iyi, en_yakin = nokta, uzaklik
    return en_iyi, en_yakin

sonuclar = []    # (etiket satırı, bulunan sınıf, dolgunluk, açı hatası)
for satir in etiketler:
    g = cv2.imread(os.path.join(VERI, satir["dosya"]))
    nokta, uzaklik = ust_yuz_bul(g, (float(satir["x_mm"]), float(satir["y_mm"])))
    if nokta is None:
        sonuclar.append((satir, None, 0.0, None))
        continue
    sinif, dolgunluk, aci = tespit.sekil_ve_aci(nokta)
    aci_hata = None
    if satir["sinif"] == "kup":
        aci_hata = abs((aci - float(satir["kup_aci"]) + 45) % 90 - 45)
    sonuclar.append((satir, sinif, dolgunluk, aci_hata))

dogru = sum(1 for s, sinif, _, _ in sonuclar if sinif == s["sinif"])
print("sınıf doğru:", dogru, "/", len(sonuclar))

print()
print(f"{'sınıf':<9}{'adet':>5}{'doğru':>6}{'dolgunluk en az':>17}{'en çok':>8}")
for ad in ("kup", "silindir"):
    grup = [(sinif, dol) for s, sinif, dol, _ in sonuclar if s["sinif"] == ad]
    d = [dol for _, dol in grup]
    dogru_ad = sum(1 for sinif, _ in grup if sinif == ad)
    print(f"{ad:<9}{len(grup):>5}{dogru_ad:>6}{min(d):>17.3f}{max(d):>8.3f}")
print("eşik:", tespit.DOLGUNLUK_ESIK)

hatalar = [h for _, _, _, h in sonuclar if h is not None]
print(f"küp açısı hatası: ortalama {np.mean(hatalar):.2f}°, ortanca {np.median(hatalar):.2f}°, en kötü {max(hatalar):.2f}°")

def piksel_sinifi(goruntu, hedef_xy):
    """MK1 yöntemi: aynı nesnenin sınıfı, üst yüze piksel uzayında bakarak (düzleştirmeden)."""
    en_iyi, en_yakin = None, float("inf")
    for leke in tespit.nesneleri_bul(tespit.nesne_maskesi(goruntu)):
        nokta = tespit.ust_yuz_zeminde(goruntu, leke["kontur"], H, NESNE_H, AYAK, HC)
        if nokta is None:
            continue
        uzaklik = np.hypot(*(nokta.mean(axis=0) - hedef_xy))
        if uzaklik < en_yakin:
            en_iyi, en_yakin = leke["kontur"], uzaklik
    if en_iyi is None:
        return None
    return tespit.sinifla(tespit.ust_yuz_maskesi(goruntu, en_iyi))[0]


eski_dogru = {"kup": 0, "silindir": 0}
for satir in etiketler:
    g = cv2.imread(os.path.join(VERI, satir["dosya"]))
    if piksel_sinifi(g, (float(satir["x_mm"]), float(satir["y_mm"]))) == satir["sinif"]:
        eski_dogru[satir["sinif"]] += 1
print()
print("piksel uzayında (MK1):", eski_dogru, "toplam", sum(eski_dogru.values()), "/ 180")
print("zemine düzleştirilmiş (B8b):", dogru, "/ 180")

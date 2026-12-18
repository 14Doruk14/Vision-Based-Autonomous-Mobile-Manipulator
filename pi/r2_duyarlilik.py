"""R2 duyarlılık analizi: kamera ölçüleri yanlış ölçülürse konum hatası ne olur (180 rover görüntüsü)."""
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


def hata_olc(ayak, hc, h=20.0):
    """Verilen kamera ölçüleriyle 180 görüntüde nesne merkezinin etiketten uzaklığı (mm): (ortalama, en büyük)."""
    hatalar = []
    for s in etiketler:
        g = cv2.imread(os.path.join(VERI, s["dosya"]))
        hedef = (float(s["x_mm"]), float(s["y_mm"]))
        en_yakin = float("inf")
        for leke in tespit.nesneleri_bul(tespit.nesne_maskesi(g)):
            nokta = tespit.ust_yuz_zeminde(g, leke["kontur"], H, h, ayak, hc)
            if nokta is not None:
                en_yakin = min(en_yakin, np.hypot(*(nokta.mean(axis=0) - hedef)))
        hatalar.append(en_yakin)
    return np.mean(hatalar), np.max(hatalar)


x0, y0, hc0 = rover.KAMERA
denemeler = [("doğru ölçüler", (x0, y0), hc0, 20.0)]
for d in (-10, -5, 5, 10):
    denemeler.append((f"kamera yüksekliği {d:+d} mm", (x0, y0), hc0 + d, 20.0))
for d in (-10, 10):
    denemeler.append((f"kamera x {d:+d} mm", (x0 + d, y0), hc0, 20.0))
    denemeler.append((f"kamera y {d:+d} mm", (x0, y0 + d), hc0, 20.0))
for d in (-2, 2):
    denemeler.append((f"nesne yüksekliği {d:+d} mm", (x0, y0), hc0, 20.0 + d))

print(f"{'yanlış ölçü':<28}{'ortalama':>10}{'en büyük':>10}")
for ad, ayak, hc, h in denemeler:
    ortalama, en_buyuk = hata_olc(ayak, hc, h)
    print(f"{ad:<28}{ortalama:>10.2f}{en_buyuk:>10.2f}")


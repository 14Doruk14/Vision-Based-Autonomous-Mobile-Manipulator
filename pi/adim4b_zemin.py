"""Robot Kol V3 adım 4b - rover kamerasının zemin homografisi.
Yerdeki tahtanın görüntüsünden piksel -> rover (x, y) mm matrisini bulur, köşe hatasını ölçer, H'yi kaydeder."""
import os

import cv2
import numpy as np

import homografi as hg
import rover as r

KLASOR = os.path.dirname(os.path.abspath(__file__))
GORUNTU = os.path.join(KLASOR, "..", "goruntuler", "zemin_tahta.png")
H_DOSYA = os.path.join(KLASOR, "zemin_H.npy")

n, k = r.ZEMIN_KARE_SAYISI, r.ZEMIN_KARE_MM
# köşe 0 = görüntüde sol üst = en uzak iç köşe sırası (+x), sol uç (+y)
KOSE0 = (r.ZEMIN_TAHTA_X0 + (n - 1) * k, r.ZEMIN_TAHTA_Y + (n / 2 - 1) * k)

goruntu = cv2.imread(GORUNTU)
koseler = hg.kose_bul(goruntu)
if koseler is None:
    raise SystemExit("tahta bulunamadı")
if koseler[0][1] > koseler[-1][1]:          # köşe 0 altta çıktıysa sıra ters: çevir
    koseler = koseler[::-1]

mm = hg.tahta_noktalari(kare=k, kose0=KOSE0)
H = hg.homografi_bul(koseler, mm)
hata = np.linalg.norm(hg.piksel_mm(H, koseler) - mm, axis=1)
print(f"{len(koseler)} köşe, hata ort {hata.mean():.3f} mm, en çok {hata.max():.3f} mm")
print("görüntü alt orta ->", hg.piksel_mm(H, (640, 719)).round(1), " üst orta ->", hg.piksel_mm(H, (640, 0)).round(1))

np.save(H_DOSYA, H)
print("H kaydedildi:", H_DOSYA)
"""Robot Kol V3 adım 4b P4 - rover kamerasıyla yerdeki küplerin yeri: ham homografi vs yükseklik düzeltmesi."""
import os

import cv2
import numpy as np

import homografi as hg
import rover as r
import tespit as ts

KLASOR = os.path.dirname(os.path.abspath(__file__))
GORUNTU = os.path.join(KLASOR, "..", "goruntuler", "rover_kupler.png")
H = np.load(os.path.join(KLASOR, "zemin_H.npy"))
AYAK = r.KAMERA[:2]              # kameranın yerdeki dik izdüşümü (40, -100)
HC = r.KAMERA[2]                 # kameranın yerden yüksekliği (280)
KUP_YARI = 10.0                  # 20 mm küpün yarısı: lekenin ağırlık merkezi ~ küpün ortası
GERCEK = {"kup1": (600, 150), "kup3": (450, -350)}   # rover_dunya_olustur.py KUPLER, görüşte olanlar

goruntu = cv2.imread(GORUNTU)
nesneler = ts.nesneleri_bul(ts.nesne_maskesi(goruntu), en_az_alan=100)
print(len(nesneler), "nesne")
for n in nesneler:
    ham = hg.piksel_mm(H, n["merkez"])
    duz = np.array(ts.yukseklik_duzelt(ham, KUP_YARI, AYAK, HC))
    ad = min(GERCEK, key=lambda a: np.hypot(*(duz - GERCEK[a])))
    hata_ham = np.hypot(*(ham - GERCEK[ad]))
    hata_duz = np.hypot(*(duz - GERCEK[ad]))
    print(f"{ad}: ham {ham.round(1)} hata {hata_ham:.1f} mm -> düzeltilmiş {duz.round(1)} hata {hata_duz:.1f} mm")
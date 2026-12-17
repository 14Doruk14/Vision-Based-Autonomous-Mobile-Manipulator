import os, sys, csv, cv2, numpy as np
import harita
KLASOR = os.path.dirname(os.path.abspath(__file__))
H = np.load(os.path.join(KLASOR, "zemin_H.npy"))
VERI = os.path.join(KLASOR, "..", "olcumler", "b8b")

with open(os.path.join(VERI, "etiketler.csv"), encoding="utf-8") as f:
    s = list(csv.DictReader(f))[0]
g = cv2.imread(os.path.join(VERI, s["dosya"]))
yer = (float(s["rover_x"]), float(s["rover_y"]), float(s["rover_yaw"]))
for xy, sinif, aci in harita.gorulen_sekiller(g, H, yer):
    print(np.round(xy), sinif, round(aci, 1))


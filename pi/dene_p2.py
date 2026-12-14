import cv2
import numpy as np

import harita

H = np.load("zemin_H.npy")
goruntu = cv2.imread("../goruntuler/oda_poz2.png")
yer = (300, -400, -30)          # rover'ı koyduğumuz yer (şimdilik "kusursuz odometri")
for xy in harita.gorulen_nesneler(goruntu, H, yer):
    print(xy.round(1))

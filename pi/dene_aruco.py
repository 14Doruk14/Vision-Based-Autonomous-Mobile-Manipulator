import cv2
import numpy as np

import aruco
import homografi as hg

H = np.load("zemin_H.npy")
goruntu = cv2.imread("../goruntuler/oda_kamera.png")
olculen = hg.piksel_mm(H, aruco.aruco_bul(goruntu))    # rover'a göre mm
gercek = aruco.gercek_koseler()                         # odaya göre mm
print(olculen.round(1))
print(gercek)
print("hata mm:", np.hypot(*(olculen - gercek).T).round(2))
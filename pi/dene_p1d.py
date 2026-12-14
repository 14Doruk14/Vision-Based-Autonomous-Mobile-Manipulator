import cv2
import numpy as np

import aruco
import homografi as hg

H = np.load("zemin_H.npy")
goruntu = cv2.imread("../goruntuler/oda_poz1.png")
koseler = aruco.aruco_bul(goruntu)
print("köşeler:", koseler)
olculen = hg.piksel_mm(H, koseler)
print("rover yeri:", np.round(aruco.rover_konumu(olculen, aruco.gercek_koseler()), 1))

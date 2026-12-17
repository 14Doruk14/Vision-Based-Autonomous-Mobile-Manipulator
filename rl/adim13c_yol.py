"""Adım 13c P2: yol düzgünlüğü - uç noktanın izlediği yol / düz çizgi mesafesi, RL ve IK (eklem uzayında düz geçiş)."""
import os

import matplotlib.pyplot as plt
import numpy as np
from stable_baselines3 import PPO

from kol_ortam import KolOrtam, k

KLASOR = os.path.dirname(os.path.abspath(__file__))
HEDEF_SAYISI = 500
TOHUM0 = 1000                                   # P1 ile aynı hedefler
ARA = 50                                        # IK geçişini kaç noktada örnekleyelim

model = PPO.load(os.path.join(KLASOR, "kol_ppo"))
ortam = KolOrtam()


def yol_uzunlugu(iz):
    """Art arda noktalar arasındaki mesafelerin toplamı (mm)."""
    return float(np.sum(np.linalg.norm(np.diff(iz, axis=0), axis=1)))


def rl_yol(tohum):
    """PPO bölümünde uç noktanın izi ve eklemlerin toplam dönüşü. Döndürür: (iz, eklem derece, başarılı mı)."""
    gozlem, _ = ortam.reset(seed=tohum)
    iz, eklem = [ortam.uc.copy()], 0.0
    for _ in range(200):
        onceki = ortam.aci.copy()
        eylem, _ = model.predict(gozlem, deterministic=True)
        gozlem, _, basari, sure_doldu, _ = ortam.step(eylem)
        iz.append(ortam.uc.copy())
        eklem += float(np.sum(np.abs(ortam.aci - onceki)))
        if basari or sure_doldu:
            break
    return np.array(iz), eklem, basari


def ik_yol(bas_aci, hedef):
    """Başlangıç açılarından IK açılarına eklem uzayında düz geçiş. Döndürür: (iz, eklem derece) ya da None."""
    son = k.ters_3b(*hedef)
    if son is None:
        return None
    son = np.array(son)
    iz = [k.tutma_noktasi_3b(*(bas_aci + (son - bas_aci) * s)) for s in np.linspace(0, 1, ARA)]
    if any(p is None for p in iz):              # geçiş, kolun kurulamadığı bir duruştan geçiyor
        return None
    return np.array(iz), float(np.sum(np.abs(son - bas_aci)))


rl_oran, ik_oran, rl_eklem, ik_eklem = [], [], [], []
gecemez = 0
for i in range(HEDEF_SAYISI):
    ortam.reset(seed=TOHUM0 + i)
    bas_aci, bas_uc, hedef = ortam.aci.copy(), ortam.uc.copy(), ortam.hedef.copy()
    duz = np.linalg.norm(hedef - bas_uc)
    if duz < 10:                                # zaten hedefteyse oran anlamsız (0'a bölme)
        continue
    iz, eklem, basari = rl_yol(TOHUM0 + i)      # aynı tohum: aynı başlangıç ve hedef
    ik = ik_yol(bas_aci, hedef)
    if not basari or ik is None:                # ikisinin de ulaştığı hedeflerde kıyasla
        gecemez += ik is None
        continue
    rl_oran.append(yol_uzunlugu(iz) / duz)
    rl_eklem.append(eklem)
    ik_oran.append(yol_uzunlugu(ik[0]) / duz)
    ik_eklem.append(ik[1])

print(f"Kıyaslanan hedef: {len(rl_oran)}  (IK geçişi kurulamayan: {gecemez})")
print(f"Yol oranı  RL ort {np.mean(rl_oran):.2f} ortanca {np.median(rl_oran):.2f} | "
      f"IK ort {np.mean(ik_oran):.2f} ortanca {np.median(ik_oran):.2f}   (1.00 = düz çizgi)")
print(f"Eklem hareketi  RL ort {np.mean(rl_eklem):.0f}° | IK ort {np.mean(ik_eklem):.0f}°")

fig, ax = plt.subplots(figsize=(6, 3.5))
kutular = np.linspace(1.0, 2.5, 31)
ax.hist(np.clip(ik_oran, 1, 2.5), bins=kutular, histtype="step", linewidth=2, color="#257de0", label="IK (eklem uzayında düz)")
ax.hist(np.clip(rl_oran, 1, 2.5), bins=kutular, histtype="step", linewidth=2, color="#f47230", label="RL (PPO)")
ax.set_xlabel("yol / düz çizgi mesafesi (3'ün üstü 3'te)")
ax.set_ylabel("hedef sayısı")
ax.legend(frameon=False)
ax.spines[["top", "right"]].set_visible(False)
fig.tight_layout()
cikti = os.path.join(KLASOR, "..", "goruntuler", "rl_ik_yol.png")
fig.savefig(cikti, dpi=150)
print("Kaydedildi:", cikti)
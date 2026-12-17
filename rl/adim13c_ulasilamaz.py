"""Adım 13c P3: ulaşılamayan hedefte davranış - RL en yakın noktaya mı gidiyor, salınıyor mu? IK ne yapıyor?"""
import os

import numpy as np
from stable_baselines3 import PPO

from kol_ortam import KolOrtam, ARALIKLAR, k

KLASOR = os.path.dirname(os.path.abspath(__file__))
HEDEF_SAYISI = 100
model = PPO.load(os.path.join(KLASOR, "kol_ppo"))
ortam = KolOrtam()
uretec = np.random.default_rng(7)

# 1) Çalışma alanı: rastgele 200 bin geçerli duruşun uç noktaları (en yakın erişilebilir noktayı bulmak için)
acilar = uretec.uniform(ARALIKLAR[:, 0], ARALIKLAR[:, 1], size=(200_000, 3))
alan = np.array([p for p in (k.tutma_noktasi_3b(*a) for a in acilar) if p is not None])
print(f"Çalışma alanı: {len(alan)} nokta")


def en_yakin(hedef):
    """Çalışma alanında hedefe en yakın nokta ve uzaklığı."""
    d = np.linalg.norm(alan - hedef, axis=1)
    i = int(np.argmin(d))
    return alan[i], d[i]


# 2) Ulaşılamayan hedefler: geniş bir kutudan rastgele, en yakın erişilebilir noktaya > 10 mm olanlar
hedefler = []
while len(hedefler) < HEDEF_SAYISI:
    h = uretec.uniform([-50, -300, -50], [300, 300, 300])
    if en_yakin(h)[1] > 10:
        hedefler.append(h)

fark, salinim, ik_yok = [], [], 0
for i, hedef in enumerate(hedefler):
    gozlem, _ = ortam.reset(seed=2000 + i)              # başlangıç duruşu rastgele
    ortam.hedef = hedef                                 # hedefi ulaşılamayan noktayla değiştir
    ortam.mesafe = np.linalg.norm(hedef - ortam.uc)
    gozlem = ortam._gozlem()                            # gözlem yeni hedefe göre yeniden
    iz = []
    for _ in range(200):
        eylem, _ = model.predict(gozlem, deterministic=True)
        gozlem, *_ = ortam.step(eylem)
        iz.append(ortam.uc.copy())
    _, ideal = en_yakin(hedef)
    fark.append(ortam.mesafe - ideal)                   # 0 = gidilebilecek en yakın yere gitti
    son = np.array(iz[-50:])
    salinim.append(float(np.sum(np.linalg.norm(np.diff(son, axis=0), axis=1))))
    ik_yok += k.ters_3b(*hedef) is None

fark, salinim = np.array(fark), np.array(salinim)
print(f"{HEDEF_SAYISI} ulaşılamayan hedef")
print(f"IK : {ik_yok}/{HEDEF_SAYISI} 'çözüm yok' (kol kıpırdamaz)")
print(f"RL : en yakın noktadan fark ort {fark.mean():.1f} mm, ortanca {np.median(fark):.1f}, "
      f"10 mm içinde {np.sum(fark < 10)}/{HEDEF_SAYISI}")
print(f"RL : son 50 adımda uç hareketi ort {salinim.mean():.1f} mm, ortanca {np.median(salinim):.1f} "
      f"(0 = durdu, büyük = salınıyor)")
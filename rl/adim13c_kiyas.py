"""Adım 13c P1: RL (PPO) ile ters kinematiği (IK) aynı 500 hedefte karşılaştır: başarı, son hata, süre."""
import os
import time

import numpy as np
from stable_baselines3 import PPO

from kol_ortam import KolOrtam, YAKIN_MM, k       # k = kinematik (kol_ortam pi/ yolunu ekleyip import etti)

KLASOR = os.path.dirname(os.path.abspath(__file__))
HEDEF_SAYISI = 500
TOHUM0 = 1000                                     # 13b'deki 0..99 tohumlarından farklı: yeni hedefler

model = PPO.load(os.path.join(KLASOR, "kol_ppo"))
ortam = KolOrtam()


def rl_dene(tohum):
    """PPO'yu bir bölüm koştur. Döndürür: (son hata mm, adım sayısı, süre s)."""
    gozlem, _ = ortam.reset(seed=tohum)
    bas = time.perf_counter()
    for adim in range(1, 201):
        eylem, _ = model.predict(gozlem, deterministic=True)
        gozlem, _, basari, sure_doldu, bilgi = ortam.step(eylem)
        if basari or sure_doldu:
            break
    return bilgi["mesafe"], adim, time.perf_counter() - bas


def ik_dene(hedef):
    """Ters kinematikle hedefin açılarını bul, ileri kinematikle sağla. Döndürür: (son hata mm, süre s); yoksa None."""
    bas = time.perf_counter()
    aci = k.ters_3b(*hedef)
    sure = time.perf_counter() - bas
    if aci is None:
        return None
    uc = np.array(k.tutma_noktasi_3b(*aci))
    return np.linalg.norm(uc - hedef), sure


rl_hata, rl_adim, rl_sure, ik_hata, ik_sure = [], [], [], [], []
ik_yok = 0
for i in range(HEDEF_SAYISI):
    hata, adim, sure = rl_dene(TOHUM0 + i)            # reset hedefi kurar: IK de aynı hedefi alır
    rl_hata.append(hata); rl_adim.append(adim); rl_sure.append(sure)
    sonuc = ik_dene(ortam.hedef.copy())
    if sonuc is None:
        ik_yok += 1
    else:
        ik_hata.append(sonuc[0]); ik_sure.append(sonuc[1])

rl_hata, ik_hata = np.array(rl_hata), np.array(ik_hata)
print(f"{HEDEF_SAYISI} hedef, başarı eşiği {YAKIN_MM} mm")
print(f"RL : başarı {np.sum(rl_hata < YAKIN_MM)}/{HEDEF_SAYISI}, son hata ort {rl_hata.mean():.2f} mm "
      f"(ortanca {np.median(rl_hata):.2f}, en kötü {rl_hata.max():.1f}), ort {np.mean(rl_adim):.0f} adım, "
      f"hedef başı {1000 * np.mean(rl_sure):.1f} ms")
print(f"IK : başarı {np.sum(ik_hata < YAKIN_MM)}/{HEDEF_SAYISI} (çözümsüz {ik_yok}), son hata ort {ik_hata.mean():.4f} mm "
      f"(en kötü {ik_hata.max():.4f}), hedef başı {1000 * np.mean(ik_sure):.2f} ms")
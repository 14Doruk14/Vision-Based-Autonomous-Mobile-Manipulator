"""Adım 13c P4: kalibrasyon hatası - eklemler 0..3° kayıkken IK (açık/kapalı döngü) ve RL nereye gidiyor?"""
import os

import numpy as np
from stable_baselines3 import PPO

from kol_ortam import KolOrtam, k

KLASOR = os.path.dirname(os.path.abspath(__file__))
HEDEF_SAYISI = 200
SAPMALAR = [0.0, 1.0, 2.0, 3.0]                     # derece, her eklemde (işaret rastgele)
model = PPO.load(os.path.join(KLASOR, "kol_ppo"))
ortam = KolOrtam()
nominal = k.tutma_noktasi_3b                        # modelin bildiği kol (IK bununla hesaplar)
uretec = np.random.default_rng(11)

for sapma in SAPMALAR:
    rl_h, ik_h, ik2_h = [], [], []
    for i in range(HEDEF_SAYISI):
        s = uretec.choice([-1.0, 1.0], size=3) * sapma                   # bu kolun bilinmeyen sapması
        k.tutma_noktasi_3b = lambda a, b, c: nominal(a + s[0], b + s[1], c + s[2])   # "gerçek kol"
        gozlem, _ = ortam.reset(seed=3000 + i)      # ortam artık gerçek kolu taklit ediyor
        hedef = ortam.hedef.copy()
        for _ in range(200):                        # RL: her adımda ucun GERÇEK yerini görüyor
            eylem, _ = model.predict(gozlem, deterministic=True)
            gozlem, _, basari, sure_doldu, bilgi = ortam.step(eylem)
            if basari or sure_doldu:
                break
        aci = k.ters_3b(*hedef)                     # IK: nominal modelle (ters, tutma_noktasi_3b'yi kullanmaz)
        gercek = k.tutma_noktasi_3b(*aci) if aci else None
        if gercek is None:
            continue
        rl_h.append(bilgi["mesafe"])
        hata = np.array(gercek) - hedef
        ik_h.append(np.linalg.norm(hata))
        aci2 = k.ters_3b(*(hedef - hata))           # bir kez ölç, hatayı ters yöne kaydırıp yeniden çöz
        gercek2 = k.tutma_noktasi_3b(*aci2) if aci2 else None
        ik2_h.append(np.linalg.norm(np.array(gercek2) - hedef) if gercek2 is not None else np.nan)
    k.tutma_noktasi_3b = nominal                    # modeli eski haline getir
    print(f"sapma ±{sapma:.0f}°: IK açık döngü ort {np.mean(ik_h):5.2f} mm | IK + 1 düzeltme ort "
          f"{np.nanmean(ik2_h):5.2f} mm | RL ort {np.mean(rl_h):5.2f} mm (başarı {np.sum(np.array(rl_h) < 3)}/{len(rl_h)})")
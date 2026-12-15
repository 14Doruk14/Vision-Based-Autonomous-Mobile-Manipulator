"""Adım 4g (B6): oda nesneleri için açgözlü ve planlı toplama rotasını karşılaştır."""
import os
import sys
import time

KLASOR = os.path.dirname(os.path.abspath(__file__))                            # .../RobotKolV3/pi
sys.path.insert(0, os.path.join(KLASOR, "..", "ros2", "kol3_ros", "worlds"))  # ODA_NESNELER burada
import plan
from rover_dunya_olustur import ODA_NESNELER

nesneler = [(sekil, (x, y)) for _, sekil, _, x, y, _ in ODA_NESNELER]

acg = plan.acgozlu(nesneler)
acg_yol = sum(plan.tur_uzunlugu(t, nesneler) for t in acg)

bas = time.time()
pl_yol, pl = plan.planli(nesneler)
sure = time.time() - bas

print("Açgözlü:", acg, f"{acg_yol / 1000:.2f} m")
print("Planlı :", pl, f"{pl_yol / 1000:.2f} m", f"({sure:.2f} s)")
print(f"Kazanç : %{100 * (acg_yol - pl_yol) / acg_yol:.1f}")


import matplotlib.pyplot as plt

RENKLER = ["tab:blue", "tab:orange", "tab:green"]


def ciz(ax, turlar, yol, baslik):
    """Turları renk renk çiz: depo siyah kare, küp kare, silindir daire."""
    for t, tur in enumerate(turlar):
        noktalar = [plan.DEPO] + [nesneler[i][1] for i in tur] + [plan.DEPO]
        xs, ys = zip(*noktalar)
        ax.plot(xs, ys, "-", color=RENKLER[t], label=f"Tur {t + 1}")
    for i, (sinif, (x, y)) in enumerate(nesneler):
        ax.plot(x, y, "s" if sinif == "kup" else "o", color="gray", markersize=9)
        ax.annotate(str(i), (x, y), textcoords="offset points", xytext=(6, 6))
    ax.plot(*plan.DEPO, "ks", markersize=12)
    ax.set_title(f"{baslik}: {yol / 1000:.2f} m")
    ax.set_aspect("equal")
    ax.grid(True)
    ax.legend()

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 6))
ciz(ax1, acg, acg_yol, "Açgözlü")
ciz(ax2, pl, pl_yol, "Planlı")
fig.savefig(os.path.join(KLASOR, "..", "goruntuler", "plan_kiyas.png"), dpi=120)
plt.show()

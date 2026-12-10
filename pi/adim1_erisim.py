"""Adım 1: MK2 erişim haritası - masada ve rover üstünde (şasi 30 mm, sepet ortada, küp önde yerde).
Çalıştır:  python adim1_erisim.py   ->  goruntuler/erisim_mk2.png
"""
import os
import matplotlib.pyplot as plt
import kinematik_mk2 as k

SASI_MM = 30                    # kol tabanı yerden bu kadar yüksekte (rover)
KUP_YARI = 10                   # 20 mm küpün ortası yerden 10 mm yukarıda
SEPET_R = (150, 200)            # sepet, kol ekseninden bu aralıkta (şasinin ortası)
DUSUSLER = (0, 80, 100)          # kıskaç tutma noktasının bilek altına düşüşü (L ara parçası)
RENKLER = ("tab:blue", "tab:green", "tab:orange")


def erisim(dusus, adim=1.0):
    """Sınırlar içindeki bütün duruşlarda M noktaları [(x, z)]."""
    out = []
    ust = k.UST_ARALIK[0]
    while ust <= k.UST_ARALIK[1]:
        lo, hi = k.on_kol_sinir(ust)
        on = lo
        while on <= hi:
            out.append(k.tutma_noktasi(ust, on + 180.0, dusus))
            on += adim
        ust += adim
    return out


if __name__ == "__main__":
    hedef_z = KUP_YARI - SASI_MM            # yerdeki küpün ortası, kol tabanına göre
    fig, ax = plt.subplots(figsize=(11, 7))
    for d, renk in zip(DUSUSLER, RENKLER):
        n = erisim(d)
        xs, zs = zip(*n)
        ax.scatter(xs, zs, s=1, color=renk, alpha=0.25, label=f"düşüş {d} mm")
        yer = [x for x, z in n if z <= hedef_z]
        sepet = [z for x, z in n if SEPET_R[0] <= x <= SEPET_R[1]]
        print(f"düşüş {d:2d} mm: x {min(xs):.0f}..{max(xs):.0f}, z {min(zs):.0f}..{max(zs):.0f} | "
              f"yerdeki küp: {'x %.0f..%.0f mm' % (min(yer), max(yer)) if yer else 'ULAŞAMAZ'} | "
              f"sepet bölgesinde en alçak bırakma z {min(sepet):.0f} mm" if sepet else "sepete ulaşamaz")
    ax.axhline(0, color="k", lw=1.5)
    ax.text(5, 4, "şasinin üstü = kol tabanı (z = 0)", fontsize=8)
    ax.axhline(-SASI_MM, color="saddlebrown", lw=2)
    ax.text(5, -SASI_MM - 12, f"yer (şasi {SASI_MM} mm)", fontsize=8, color="saddlebrown")
    ax.plot([0, 0], [0, k.P1[1]], color="gray", lw=4)
    ax.axvspan(*SEPET_R, ymin=0, ymax=1, color="gray", alpha=0.12)
    ax.text(SEPET_R[0] + 3, 235, "sepet\nbölgesi", fontsize=8, color="gray")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("kol ekseninden ileri x (mm)")
    ax.set_ylabel("z (mm), kol tabanından")
    ax.set_title(f"EEZYbotARM MK2: kıskaç tutma noktasının erişimi (kütüphane sınırları, kıskaç eğimi {k.KISKAC_EGIM:.0f}°)")
    ax.legend(markerscale=10, loc="upper right")
    cikti = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "goruntuler", "erisim_mk2.png")
    plt.tight_layout()
    plt.savefig(cikti, dpi=130)
    print("kaydedildi:", os.path.normpath(cikti))

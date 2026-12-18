"""B9 P8c: alan rastgeleleştirmeli veri seti: temiz 600 + rastgele 600 -> olcumler/yolo_rastgele (test yine B8b)."""
import glob
import os

import adim4i_etiketle as ae
import adim4i_veri_seti as vs

if __name__ == "__main__":
    olcumler = os.path.join(ae.KLASOR, "..", "olcumler")
    ae.YOLO = os.path.join(olcumler, "yolo_rastgele")             # yeni klasör; ilk veri seti olduğu gibi kalır
    ae.etiketle(os.path.join(olcumler, "b9_egitim"), "train")     # temiz 600
    for klasor in sorted(glob.glob(os.path.join(olcumler, "p8_egitim", "r*"))):
        ae.etiketle(klasor, "train")                              # 8 rastgele dünya x 75
    ae.etiketle(os.path.join(olcumler, "b8b"), "test")            # test değişmiyor
    vs.val_ayir(vs.VAL_ORAN)
    vs.yaml_yaz()
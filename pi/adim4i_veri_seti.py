"""B9 P5: eğitim görüntülerini etiketle, train/val'e böl, YOLO'nun data.yaml dosyasını yaz."""
import os
import random

import adim4i_etiketle as ae

VAL_ORAN = 0.15


def val_ayir(oran, tohum=0):
    """train'den rastgele oran kadarını (görüntü + etiket) val'e taşı."""
    for tur in ("images", "labels"):
        os.makedirs(os.path.join(ae.YOLO, tur, "val"), exist_ok=True)
    dosyalar = sorted(os.listdir(os.path.join(ae.YOLO, "images", "train")))
    secilen = random.Random(tohum).sample(dosyalar, int(len(dosyalar) * oran))
    for d in secilen:
        os.replace(os.path.join(ae.YOLO, "images", "train", d), os.path.join(ae.YOLO, "images", "val", d))
        etiket = d[:-4] + ".txt"
        os.replace(os.path.join(ae.YOLO, "labels", "train", etiket), os.path.join(ae.YOLO, "labels", "val", etiket))
    print(f"val: {len(secilen)} görüntü, train: {len(dosyalar) - len(secilen)}")


def yaml_yaz():
    yol = os.path.abspath(ae.YOLO).replace("\\", "/")
    with open(os.path.join(ae.YOLO, "data.yaml"), "w", encoding="utf-8") as f:
        f.write(f"path: {yol}\ntrain: images/train\nval: images/val\ntest: images/test\n"
                f"names:\n  0: kup\n  1: silindir\n")


if __name__ == "__main__":
    ae.etiketle(os.path.join(ae.KLASOR, "..", "olcumler", "b9_egitim"), "train")
    val_ayir(VAL_ORAN)
    yaml_yaz()
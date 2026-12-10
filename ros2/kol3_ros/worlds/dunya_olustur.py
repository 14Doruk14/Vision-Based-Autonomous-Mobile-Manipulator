"""Robot Kol V3 - Gazebo dünyası üretici: satranç tahtası, küp/silindirler, tepsiler, tepe kamera.
Ölçüler pi/sahne.py'den (mm) gelir, burada metreye çevrilir."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", "pi"))
import sahne  # noqa: E402

KARE = sahne.KARE_MM / 1000
KARE_SAYISI = sahne.KARE_SAYISI
TAHTA_X0 = sahne.TAHTA_X0 / 1000
TAHTA_KALINLIK = sahne.TAHTA_KALINLIK / 1000
KAMERA = tuple(v / 1000 for v in sahne.KAMERA)
KAMERA_GORUS = math.radians(66)                             # Camera Module 3 yatay görüş açısı
NESNELER = [  # (ad, tür, renk, kare sütunu, kare satırı, ölçü m, dönme derece)
    # hepsi erişim bandında (satır 2 ve 4) ve aralarında en az bir boş kare var (lekeler birleşmesin)
    ("kup1", "kup", "kirmizi", 2, 2, 0.020, 0), ("kup2", "kup", "kirmizi", 5, 4, 0.030, 0),
    ("kup3", "kup", "kirmizi", 0, 2, 0.020, 0),
    ("silindir1", "silindir", "mavi", 3, 4, 0.030, 0), ("silindir2", "silindir", "mavi", 6, 2, 0.030, 0),
]
NESNELER_10C = NESNELER + [   # zor test: renk tür ile ters, bir küp dönük
    ("silindir3", "silindir", "kirmizi", 1, 4, 0.030, 0),
    ("kup4", "kup", "mavi", 7, 4, 0.030, 0),
    ("kup5", "kup", "kirmizi", 4, 2, 0.025, 30),
]
KUTULAR = [(f"{tur}_kutusu", x / 1000, y / 1000) for tur, (x, y) in sahne.KUTU.items()]
KUTU_BOYUT = tuple(v / 1000 for v in sahne.KUTU_BOYUT)
RENK = {"siyah": "0.05 0.05 0.05 1", "beyaz": "0.95 0.95 0.95 1",
        "kirmizi": "0.85 0.1 0.1 1", "mavi": "0.1 0.3 0.9 1",
        "gri": "0.5 0.5 0.5 1"}


def malzeme(renk):
    return f"<material><ambient>{RENK[renk]}</ambient><diffuse>{RENK[renk]}</diffuse></material>"


def kare_merkezi(sutun, satir):
    """Karenin (x, y) merkezi, metre (sahne.kare_merkezi mm verir)."""
    x, y = sahne.kare_merkezi(sutun, satir)
    return (x / 1000, y / 1000)

def tahta():
    parcalar = []
    for satir in range(KARE_SAYISI):
        for sutun in range(KARE_SAYISI):
            x, y = kare_merkezi(sutun, satir)
            renk = "siyah" if (satir + sutun) % 2 == 0 else "beyaz"
            parcalar.append(f"""
        <visual name="kare_{satir}_{sutun}">
          <pose>{x:.4f} {y:.4f} {TAHTA_KALINLIK / 2} 0 0 0</pose>
          <geometry><box><size>{KARE} {KARE} {TAHTA_KALINLIK}</size></box></geometry>
          {malzeme(renk)}
        </visual>""")
    return f"""
    <model name="tahta">
      <static>true</static>
      <link name="link">{''.join(parcalar)}
      </link>
    </model>"""


def nesne(ad, tur, renk, sutun, satir, olcu, donme=0):
    x, y = kare_merkezi(sutun, satir)
    if tur == "kup":
        geo = f"<box><size>{olcu} {olcu} {olcu}</size></box>"
    else:
        geo = f"<cylinder><radius>{olcu / 2}</radius><length>{olcu}</length></cylinder>"
    return f"""
    <model name="{ad}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {TAHTA_KALINLIK + olcu / 2:.4f} 0 0 {math.radians(donme):.4f}</pose>
      <link name="link">
        <visual name="gorunum"><geometry>{geo}</geometry>{malzeme(renk)}</visual>
        <collision name="carpisma"><geometry>{geo}</geometry></collision>
      </link>
    </model>"""

def kutu(ad, x, y):
    """Görev tepsisi: 3 mm kalın, gri (doygunluğu 0: kamera onu nesne sanmasın)."""
    return f"""
    <model name="{ad}">
      <static>true</static>
      <pose>{x} {y} {TAHTA_KALINLIK / 2} 0 0 0</pose>
      <link name="link">
        <visual name="gorunum"><geometry><box><size>{KUTU_BOYUT[0]} {KUTU_BOYUT[1]} {TAHTA_KALINLIK}</size></box></geometry>{malzeme("gri")}</visual>
      </link>
    </model>"""

def kamera():
    x, y, z = KAMERA
    return f"""
    <model name="tepe_kamera">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 {math.pi / 2:.6f} 0</pose>
      <link name="link">
        <sensor name="kamera" type="camera">
          <camera>
            <horizontal_fov>{KAMERA_GORUS:.4f}</horizontal_fov>
            <image><width>1280</width><height>720</height></image>
            <clip><near>0.05</near><far>5</far></clip>
          </camera>
          <always_on>1</always_on>
          <update_rate>10</update_rate>
          <topic>kamera</topic>
        </sensor>
      </link>
    </model>"""


def dunya(nesneler=(), kutular=False):
    return f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="kol_dunya">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <light name="gunes" type="directional">
      <pose>0 0 2 0 0 0</pose>
      <direction>-0.3 0.2 -1</direction>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <cast_shadows>true</cast_shadows>
    </light>
    <model name="masa">
      <static>true</static>
      <link name="link">
        <collision name="carpisma"><geometry><plane><normal>0 0 1</normal><size>2 2</size></plane></geometry></collision>
        <visual name="gorunum"><geometry><plane><normal>0 0 1</normal><size>2 2</size></plane></geometry>
          <material><ambient>0.55 0.4 0.25 1</ambient><diffuse>0.55 0.4 0.25 1</diffuse></material></visual>
      </link>
    </model>{tahta()}{''.join(nesne(*n) for n in nesneler)}{''.join(kutu(*k) for k in KUTULAR) if kutular else ''}{kamera()}
  </world>
</sdf>
"""


if __name__ == "__main__":
    klasor = os.path.dirname(os.path.abspath(__file__))
    for ad, nesneler, kutular in (("kol_dunya.sdf", NESNELER, False), ("kol_dunya_bos.sdf", (), False),
                                  ("kol_dunya_10c.sdf", NESNELER_10C, True)):
        yol = os.path.join(klasor, ad)
        with open(yol, "w", encoding="utf-8") as f:
            f.write(dunya(nesneler, kutular))
        print(yol, "yazıldı")
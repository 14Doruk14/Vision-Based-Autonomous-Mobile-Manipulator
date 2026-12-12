"""Robot Kol V3 adım 4 - rover dünyası: düz zemin, yerde küpler, DiffDrive'lı rover (şasi, tekerler, sepet, kamera).
Ölçüler pi/rover.py'den (mm). Kol Gazebo'da YOK (masa adımındaki gibi RViz'de); alınan küp set_pose ile taşınır.
Çalıştır:  python rover_dunya_olustur.py  ->  rover_dunya.sdf
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", "pi"))
import rover as r  # noqa: E402

KUPLER = [  # (ad, renk, x mm, y mm, kenar mm, dönme derece) - dünya koordinatı, rover başta (0, 0)'da +x'e bakıyor
    ("kup1", "kirmizi", 600, 150, 20, 0),
    ("kup2", "kirmizi", 900, -250, 20, 25),
    ("kup3", "mavi", 450, -350, 20, 0),
    ("kup4", "kirmizi", 1200, 100, 20, 60),
]
RENK = {"kirmizi": "0.85 0.1 0.1 1", "mavi": "0.1 0.3 0.9 1", "gri": "0.55 0.55 0.55 1",
        "koyu": "0.15 0.15 0.15 1", "zemin": "0.75 0.72 0.65 1", "beyaz": "0.95 0.95 0.95 1"}


def m(v):
    return v / 1000.0


def malzeme(renk):
    return f"<material><ambient>{RENK[renk]}</ambient><diffuse>{RENK[renk]}</diffuse></material>"


def kutu_link(ad, x, y, z, sx, sy, sz, renk, carpisma=True):
    """Gövde içinde bir kutu görünümü (+ çarpışma), metre."""
    geo = f"<box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box>"
    c = f'<collision name="{ad}_c"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose><geometry>{geo}</geometry></collision>' \
        if carpisma else ""
    return (f'<visual name="{ad}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose><geometry>{geo}</geometry>'
            f'{malzeme(renk)}</visual>{c}')


def kup(ad, renk, x, y, kenar, donme):
    geo = f"<box><size>{m(kenar)} {m(kenar)} {m(kenar)}</size></box>"
    return f"""
    <model name="{ad}">
      <static>true</static>
      <pose>{m(x):.4f} {m(y):.4f} {m(kenar) / 2:.4f} 0 0 {math.radians(donme):.4f}</pose>
      <link name="link">
        <visual name="gorunum"><geometry>{geo}</geometry>{malzeme(renk)}</visual>
        <collision name="carpisma"><geometry>{geo}</geometry></collision>
      </link>
    </model>"""

def zemin_tahta():
    """Yerde 8x8 satranç tahtası (1 mm kalın, sadece görünüm): rover kamerasının zemin homografisi için."""
    k, n = r.ZEMIN_KARE_MM, r.ZEMIN_KARE_SAYISI
    parcalar = []
    for satir in range(n):                      # satır ileri (x)
        for sutun in range(n):                  # sütun yanlara (y)
            x = r.ZEMIN_TAHTA_X0 + (satir + 0.5) * k
            y = r.ZEMIN_TAHTA_Y + (sutun + 0.5 - n / 2) * k
            renk = "koyu" if (satir + sutun) % 2 == 0 else "beyaz"
            parcalar.append(kutu_link(f"kare_{satir}_{sutun}", m(x), m(y), m(0.5), m(k), m(k), m(1),
                                      renk, carpisma=False))
    return f"""
    <model name="zemin_tahta">
      <static>true</static>
      <link name="link">{''.join(parcalar)}
      </link>
    </model>"""

def sepet():
    """Şasi üstünde açık kutu: taban + 4 kenar (2 mm duvar)."""
    sx, sy = r.SEPET
    ix, iy = r.SEPET_IC
    h, d = r.SEPET_YUKSEKLIK, 2.0
    z0 = r.SASI_YUKSEKLIK
    parca = [kutu_link("sepet_taban", m(sx), m(sy), m(z0 + d / 2), m(ix + 2 * d), m(iy + 2 * d), m(d), "gri")]
    for i, (dx, dy, bx, by) in enumerate([((ix + d) / 2, 0, d, iy + 2 * d), (-(ix + d) / 2, 0, d, iy + 2 * d),
                                          (0, (iy + d) / 2, ix, d), (0, -(iy + d) / 2, ix, d)]):
        parca.append(kutu_link(f"sepet_kenar{i}", m(sx + dx), m(sy + dy), m(z0 + h / 2), m(bx), m(by), m(h), "gri"))
    return "".join(parca)


def teker(ad, y):
    ry, w = m(r.TEKER_YARICAP), m(r.TEKER_GENISLIK)
    geo = f"<cylinder><radius>{ry}</radius><length>{w}</length></cylinder>"
    return f"""
      <link name="{ad}">
        <pose>{m(r.TEKER_X):.4f} {m(y):.4f} {ry:.4f} {-math.pi / 2:.4f} 0 0</pose>
        <inertial><mass>0.05</mass><inertia><ixx>2e-5</ixx><iyy>2e-5</iyy><izz>3e-5</izz></inertia></inertial>
        <visual name="v"><geometry>{geo}</geometry>{malzeme("koyu")}</visual>
        <collision name="c"><geometry>{geo}</geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      </link>
      <joint name="{ad}_eklem" type="revolute">
        <parent>govde</parent><child>{ad}</child>
        <axis><xyz>0 0 1</xyz></axis>
      </joint>"""


def rover():
    x0, x1 = r.SASI_X
    uz, gen, kal, h = x1 - x0, r.SASI_GENISLIK, r.SASI_KALINLIK, r.SASI_YUKSEKLIK
    sarhos_r = 10.0
    sarhoslar = "".join(
        f'<collision name="sarhos{i}"><pose>{m(x):.4f} 0 {m(sarhos_r):.4f} 0 0 0</pose>'
        f'<geometry><sphere><radius>{m(sarhos_r)}</radius></sphere></geometry>'
        f'<surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>'
        f'<visual name="sarhos{i}_v"><pose>{m(x):.4f} 0 {m(sarhos_r):.4f} 0 0 0</pose>'
        f'<geometry><sphere><radius>{m(sarhos_r)}</radius></sphere></geometry>{malzeme("koyu")}</visual>'
        for i, x in enumerate(r.SARHOS_X))
    # sarhoş bilyeyi şasiye bağlayan dikme (görüntü)
    dikmeler = "".join(kutu_link(f"dikme{i}", m(x), 0, m((2 * sarhos_r + h - kal) / 2), 0.008, 0.008,
                                 m(h - kal - 2 * sarhos_r + 2), "koyu", carpisma=False)
                       for i, x in enumerate(r.SARHOS_X))
    kx, ky, kz = r.KAMERA
    direk = kutu_link("direk", m(kx), m(ky), m((h + kz) / 2), 0.012, 0.012, m(kz - h), "koyu", carpisma=False)
    kol_tabani = kutu_link("kol_tabani", 0, 0, m(h + 27), 0.09, 0.08, 0.054, "gri", carpisma=False)  # MK2 tabanı (yer tutucu)
    return f"""
    <model name="rover">
      <pose>0 0 0 0 0 0</pose>
      <link name="govde">
        <inertial><pose>{m((x0 + x1) / 2):.4f} 0 {m(h):.4f} 0 0 0</pose><mass>1.5</mass>
          <inertia><ixx>0.006</ixx><iyy>0.01</iyy><izz>0.015</izz></inertia></inertial>
        {kutu_link("sasi", m((x0 + x1) / 2), 0, m(h - kal / 2), m(uz), m(gen), m(kal), "gri")}
        {sarhoslar}{dikmeler}{direk}{kol_tabani}{sepet()}
        <sensor name="kamera" type="camera">
          <pose>{m(kx):.4f} {m(ky):.4f} {m(kz):.4f} 0 {math.radians(r.KAMERA_EGIM):.4f} 0</pose>
          <camera>
            <horizontal_fov>{math.radians(66):.4f}</horizontal_fov>
            <image><width>1280</width><height>720</height></image>
            <clip><near>0.03</near><far>5</far></clip>
          </camera>
          <always_on>1</always_on>
          <update_rate>10</update_rate>
          <topic>rover_kamera</topic>
        </sensor>
      </link>{teker("sol_teker", r.TEKER_ARALIK / 2)}{teker("sag_teker", -r.TEKER_ARALIK / 2)}
      <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>sol_teker_eklem</left_joint>
        <right_joint>sag_teker_eklem</right_joint>
        <wheel_separation>{m(r.TEKER_ARALIK):.4f}</wheel_separation>
        <wheel_radius>{m(r.TEKER_YARICAP):.4f}</wheel_radius>
        <max_linear_acceleration>0.5</max_linear_acceleration>
        <min_linear_acceleration>-0.5</min_linear_acceleration>
        <max_angular_acceleration>2.0</max_angular_acceleration>
        <min_angular_acceleration>-2.0</min_angular_acceleration>
        <topic>cmd_vel</topic>
        <odom_topic>odom</odom_topic>
        <frame_id>odom</frame_id>
        <child_frame_id>rover</child_frame_id>
        <odom_publish_frequency>20</odom_publish_frequency>
      </plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_topic>gercek_konum</odom_topic>
        <odom_frame>dunya</odom_frame>
        <robot_base_frame>rover</robot_base_frame>
        <dimensions>2</dimensions>
        <odom_publish_frequency>20</odom_publish_frequency>
      </plugin>
    </model>"""


def dunya(kalibrasyon=False):
    """kalibrasyon=True: küpler yerine yerde satranç tahtası (zemin homografisi için)."""
    nesneler = zemin_tahta() if kalibrasyon else ''.join(kup(*k) for k in KUPLER)
    return f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="rover_dunya">
    <physics name="1ms" type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <light name="gunes" type="directional">
      <pose>0 0 3 0 0 0</pose>
      <direction>-0.3 0.2 -1</direction>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <cast_shadows>true</cast_shadows>
    </light>
    <model name="zemin">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>6 6</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>6 6</size></plane></geometry>{malzeme("zemin")}</visual>
      </link>
    </model>{nesneler}{rover()}
  </world>
</sdf>
"""


if __name__ == "__main__":
    klasor = os.path.dirname(os.path.abspath(__file__))
    for ad, kalibrasyon in [("rover_dunya", False), ("rover_kalibrasyon", True)]:
        yol = os.path.join(klasor, ad + ".sdf")
        with open(yol, "w", encoding="utf-8") as f:
            f.write(dunya(kalibrasyon))
        print(yol, "yazıldı")

# Vision-Guided Robot Arm v3 (EEZYbotARM MK2)

Third version of the camera-guided robot arm project. v3 moves from the SG90-based EEZYbotARM MK1
([v2](https://github.com/14Doruk14/Vision-Guided-Robot-Arm-v2)) to the stronger **EEZYbotARM MK2**
(3x MG996R + SG90 claw) so the arm can ride on a small rover, pick cubes from the floor and drop them in an on-board basket.

Plan: simulation first (kinematics -> URDF/RViz -> Gazebo table pick-and-place -> rover), then real hardware.

## Status
| Step | What | State |
|---|---|---|
| 1 | MK2 geometry, forward/inverse kinematics, reach map (table and 30 mm rover) | done |
| 2 | URDF + RViz with the MK2 STL parts (closed wrist chain solved in `urdf_eklem_acilari`) | done |
| 3 | Gazebo pick-and-place on the table: camera finds 8/8 objects (< 0.2 mm), arm clears the board 8/8 | done |
| 4a | Rover world: 2WD chassis 30 mm high, basket, camera mast, DiffDrive (`rover_gazebo.launch.py`) | done |
| 4b-4d | Floor homography from the rover camera, approach controller, pick from the floor into the basket | next |

## Layout
- `pi/kinematik_mk2.py` - MK2 kinematics (same interface as v2 `kinematik.py`: `ileri`, `tutma_noktasi`, `ters`, `ters_3b`, `tutma_noktasi_3b`)
- `pi/adim1_erisim.py` - reach map -> `goruntuler/erisim_mk2.png`
- `cad/stl_yerlesim.py` - places each STL on its URDF link from its two pin holes
- `cad/urdf_olustur.py` - generates `ros2/kol3_ros/urdf/kol3.urdf` and a side-view check `goruntuler/urdf_onizleme.png`
- `ros2/kol3_ros/` - ROS 2 Jazzy package: `ros2 launch kol3_ros kol3_rviz.launch.py` (RViz + sliders in rqt_reconfigure)
- `pi/sahne.py` - table scene sizes (board, camera, trays); `pi/homografi.py`, `pi/tespit.py`, `pi/gorev.py` - v2 vision and task code on the MK2
- `ros2/kol3_ros/worlds/dunya_olustur.py` - Gazebo worlds; `ros2 launch kol3_ros kol3_gorev.launch.py` runs the whole task
- `pi/rover.py` - rover sizes; `ros2/kol3_ros/worlds/rover_dunya_olustur.py` - rover world
- `cad/mk2_stl/` - EEZYbotARM MK2 parts by daGHIZmo (Thingiverse 1454048, CC BY-NC-SA)

## Geometry (measured from the STL pin holes)
Main arm 135.1 mm, forearm 147 mm, drive chain 57.5 / 135 / 57 mm, shoulder 92 mm above the arm base.
The wrist uses two parallelograms (43 mm pin pairs on the base, the elbow triangle and the front triangle),
so the claw keeps a **constant angle** in every pose. From the STLs this angle is about 9 deg from horizontal
(`KISKAC_EGIM`, to be measured on the real arm).

Rover reach (arm base 30 mm above the floor, conservative joint limits): the standard claw cannot reach the floor;
a downward claw adapter (100 mm drop in the model, `KISKAC_DUSUS`) is needed; it reaches floor cubes at 232-294 mm and the basket at 150-200 mm.

On the table the MK2 (conservative joint limits, 100 mm claw drop) reaches the surface only in a ring 217-309 mm
from its axis, so the board is placed at x 163-363 mm and the objects sit in that ring.

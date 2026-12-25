# Vision-Based Autonomous Mobile Manipulator for Object Collection and Sorting

Third version of the camera-guided robot arm project (EEZYbotARM MK2 on a rover). v3 moves from the SG90-based EEZYbotARM MK1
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
| 4b | Floor homography from the rover camera (floor chessboard world `rover_kalibrasyon.sdf`): corners 0.05 mm, floor cubes 16-21 mm raw -> 1.5 mm with the height correction (`pi/adim4b_zemin.py`, `pi/adim4b_kupler.py`) | done |
| 4c | Approach controller: turn and drive until the object is inside the arm's floor band (**C++**, rclcpp) | ✅ stops 264 mm from the cube (target 263), −2.3° (true pose from Gazebo). Odometry is off by **43 mm** and 1.2° after a 0.3 m approach → re-anchor on an ArUco marker |
| 4d | Pick from the floor and place it in the right basket slot (cube / cylinder) | |
| 4e | Gazebo room world: walls, scattered cubes and cylinders, central drop-off with two areas + ArUco marker | ✅ 3 × 3 m room, 5 cubes + 5 cylinders, two drop-off areas the arm reaches without driving (base ±30°, r 263 mm), floor ArUco (DICT_4X4_50 id 0, 120 mm) built from boxes and detected from the rover camera at the start/docking pose (`goruntuler/oda_kamera.png`) |
| 4f | Exploration: coverage drive, object map in room coordinates (homography + odometry), ArUco origin | ✅ `kesif_dugumu`: 4 stops × 12 looks (30°), 217 s. **10/10 objects, mean error 1.3 mm** (max 1.7), no ghosts (drop-off patches and edge-cut blobs filtered). ArUco pose from the floor marker within 0.2–1.7 mm. Finding: the odometry error (up to 26 mm, mean map error 15 mm) was not drift — Gazebo's DiffDrive tracks the rotation centre, measured at (60, 13) mm; with that correction odometry matches ground truth to 0.1 mm. Results in `olcumler/kesif_*.csv` |
| 4g | Planning: capacity-aware shortest route, compared with a greedy "nearest object" strategy | ✅ `pi/plan.py`: every basket-sized group (≤3 cubes, ≤3 cylinders) gets its best visiting order by permutation, then a memoised subset search picks the split into trips with the shortest total path. On the room's 10 objects: **10.75 m planned vs 11.65 m greedy (7.7% shorter)**, planning takes 0.2 s. Greedy sweeps the nearest half first and leaves scattered objects for a long second trip; the planner splits the room into an upper and a lower trip. Plot: `goruntuler/plan_kiyas.png` |
| 4h | Collect, return, unload one by one at the drop-off (state machine) | ✅ `toplama_dugumu`: EXPLORE → PLAN → COLLECT → RETURN → UNLOAD, one dictionary-driven loop. Approach stops 263 mm short, then a camera fine-adjust brings the object to (263, 0) ± 5 mm. Each return re-anchors odometry on the floor ArUco: an injected 52–73 mm / 2° drift drops to ~1 mm. Docking accounts for the rotation centre (60, 13) mm (turning in place used to leave the arm axis 100–140 mm off): 0.7–4 mm at the depot. The arm cannot reach the basket floor (lowest reach 16 mm at 183 mm, 23 mm at 153 mm), so slot floors are raised to 15 mm. A depot corridor (enter/leave along the x axis from x = −220 mm) avoids the placed objects and the wall. Full mission: **10/10 objects sorted, ~410 s, placement error 0.1–0.3 mm**; an object moved after exploration is retried, skipped, and the mission goes on (9/10). |
| 4h+ | Measurement: planned vs greedy route in the full mission (3 runs each) | ✅ Both 30/30 objects. The 7.7% shorter plan on paper becomes **3.8% less driving (13.64 vs 14.18 m) and 2.1% less time (404 vs 413 s)**: the depot corridor, stopping 263 mm short, the camera fine-adjust and ~9 s of arm work per pick and per drop are the same for both. Greedy is even 7 s faster while collecting (short hops to the nearest object) but ends far away and pays it back on the return (81 vs 65 s). Runs are repeatable to 0.01 m and 1 s in simulation. `pi/adim4h_kiyas.py`, `goruntuler/b8_kiyas.png`, `olcumler/gorev_ozet.csv` |
| 4h++ | Shape and cube yaw from the rover camera (classical baseline for YOLO) | 🟨 Top face flattened onto the floor before measuring: **180/180** correct on 180 labelled Gazebo views, cube yaw error mean 0.10°, worst 2.0° (`pi/adim4j_sekil.py`). The table-arm method (fill ratio in pixel space) gets only 109/180: with the oblique camera a square looks like a parallelogram, 71 of 90 cubes were called cylinders. The class now comes from the camera (votes during exploration, 10/10). Cubes are approached square to a face (the rover's yaw replaces the missing wrist): gripper-to-cube angle at pickup 14–42° → **≤ 0.7°**, 10/10 picked, 488 s |
| 4i | YOLO (2 classes: cube, cylinder), auto-labelled Gazebo data + real photos, compared with the classic detector | ✅ (sim) YOLO11n, labels projected from Gazebo ground truth (`pi/yolo_etiket.py`), test = the 180 views of 4h++. Clean sim: both 180/180, classic 9.6 ms vs YOLO 22.6 ms (laptop CPU). Five harder worlds with the same 180 poses (dim light, low side light, wood-textured floor, pastel objects, unseen colours): correct target class **classic 475/1080 (44%), YOLO 1068 (98.9%), YOLO with domain randomization 1080 (100%)**, no ghost detections for any method. The classic rule fails exactly where its saturation/brightness thresholds break (0/180 in dim light and on pastel objects). Randomized training: +600 images from 8 random worlds (light, floor texture, object colours), 60 epochs in 7 min on an RTX 5070 Laptop GPU. Caveat: the random ranges cover the test conditions, so this is in-distribution; the real-camera test is A7. `pi/adim4i_kiyas.py` |
| 4j | YOLO inference node in **C++** on the Pi 5 | 🟨 Node works on the laptop (`kol3_cpp/yolo_dugumu`, ONNX Runtime): `/rover_kamera` → `/yolo/tespitler` (`vision_msgs/Detection2DArray`). Same detections as Python/ultralytics on **180/180** views, box edges within 0.49 px. With 4 threads each: 26–29 ms inside the node, 48.8 ms median ROS round trip, 23.6 ms for Python without ROS, so C++ brings no speed-up here (both run ONNX Runtime) (`pi/adim4j_hiz.py`). Still to do: timing on the Pi 5, using it in the mission |
| - | (if time allows) lidar + SLAM + Nav2, simulation first | |

## Mission (planned)
The rover first **explores** a bounded area (e.g. 2 x 2 m marked with tape) without picking anything:
the central ArUco marker fixes the room origin, every detection is turned into room coordinates
(floor homography + wheel odometry) and repeated detections are merged into one object map.
It then **plans** the route: the cube and cylinder baskets have separate capacities, so the objects are split
into trips to the drop-off and ordered for the shortest total distance (small enough for an exact search).
While **collecting** it drives to each mapped object with odometry and refines the position with the camera
on the final approach. Back at the drop-off it docks on the ArUco marker (which also resets the odometry drift)
and the arm **unloads the objects one by one**, cubes to one area and cylinders to the other.

Decisions: no lidar (camera + wheel encoders, optional IMU, ToF sensors for obstacles; lidar/SLAM only if time allows);
the baskets have **fixed slots** (one object per slot) so the arm knows where every object sits when unloading;
YOLO is added as a comparison: the classical shape rule works on the tilted rover camera once the top face is flattened onto the floor (180/180 in clean simulation), but under changed light, floor and colours it drops to 44% while YOLO with domain randomization stays at 100% (simulation).
Planned result: total distance and time of "explore + plan" vs "greedy nearest object" in the same room.

## Layout
- `mk1/` - the v2 project (EEZYbotARM MK1 table arm: STM32 firmware, kinematics, vision, ROS 2 `kol_ros`, RL), merged in with its full history via `git subtree` (Dec 2026); the old v2 repository is no longer updated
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

## License
Code: [MIT](LICENSE). The EEZYbotARM MK2 parts in `cad/mk2_stl/` (and meshes derived from them) are by daGHIZmo
([Thingiverse 1454048](https://www.thingiverse.com/thing:1454048)) under **CC BY-NC-SA**, not MIT.

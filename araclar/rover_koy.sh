#!/bin/bash
# Rover'ı Gazebo'da bilinen bir yere koyar (test aracı).
# Kullanım:  bash rover_koy.sh X_MM Y_MM ACI_DERECE      örnek: bash rover_koy.sh -60 40 10
# Gazebo + rover_gazebo.launch.py açık olmalı (köprüde set_pose servisi var).
if [ $# -ne 3 ]; then
    echo "kullanım: bash rover_koy.sh X_MM Y_MM ACI_DERECE"
    exit 1
fi
ISTEK=$(python3 -c "
import math, sys
x, y, a = (float(v) for v in sys.argv[1:])
z, w = math.sin(math.radians(a) / 2), math.cos(math.radians(a) / 2)
print('{entity: {name: rover}, pose: {position: {x: %.4f, y: %.4f}, orientation: {z: %.5f, w: %.5f}}}' % (x / 1000, y / 1000, z, w))
" "$1" "$2" "$3")
echo "$ISTEK"
ros2 service call /world/rover_dunya/set_pose ros_gz_interfaces/srv/SetEntityPose "$ISTEK"

#!/bin/bash
# Bir nesneyi (kup_1, sil_2 ...) Gazebo'da verilen yere koyar (test aracı).
# Kullanım:  bash nesne_koy.sh AD X_MM Y_MM      örnek: bash nesne_koy.sh kup_1 400 80
# Gazebo + rover_gazebo.launch.py açık olmalı (köprüde set_pose servisi var).
if [ $# -ne 3 ]; then
    echo "kullanım: bash nesne_koy.sh AD X_MM Y_MM"
    exit 1
fi
Z=0.01   # nesnenin yarı yüksekliği (küp kenarı = silindir yüksekliği = 20 mm)
ISTEK=$(python3 -c "import sys; print('{entity: {name: %s}, pose: {position: {x: %.4f, y: %.4f, z: %s}}}' % (sys.argv[1], float(sys.argv[2]) / 1000, float(sys.argv[3]) / 1000, sys.argv[4]))" "$1" "$2" "$3" "$Z")
echo "$ISTEK"
ros2 service call /world/rover_dunya/set_pose ros_gz_interfaces/srv/SetEntityPose "$ISTEK"

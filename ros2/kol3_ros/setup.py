import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'kol3_ros'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.STL')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Robot Kol V3 (EEZYbotARM MK2): URDF, eklem yayinci, RViz',
    license='MIT',
    entry_points={
        'console_scripts': [
            'eklem_yayinci = kol3_ros.eklem_yayinci:main',
            'goruntu_kaydet = kol3_ros.goruntu_kaydet:main',
            'gorev_dugumu = kol3_ros.gorev_dugumu:main',
            'hedef_bulucu = kol3_ros.hedef_bulucu:main',
            'rover_gorev_dugumu = kol3_ros.rover_gorev_dugumu:main',
            'odom_tf = kol3_ros.odom_tf:main',
            'kesif_dugumu = kol3_ros.kesif_dugumu:main',
            'toplama_dugumu = kol3_ros.toplama_dugumu:main',
        ],
    },
)

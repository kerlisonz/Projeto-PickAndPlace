import os
from glob import glob
from setuptools import setup

package_name = 'pick_place_demo'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.rviz')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grupo do Seminario',
    maintainer_email='grupo@example.com',
    description='Demonstracao didatica de Pick-and-Place com Cinematica Inversa em ROS 2 + RViz2.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ik_solver_node = pick_place_demo.ik_solver_node:main',
            'pick_place_node = pick_place_demo.pick_place_node:main',
            'scene_node = pick_place_demo.scene_node:main',
            'joint_state_monitor = pick_place_demo.joint_state_monitor:main',
        ],
    },
)

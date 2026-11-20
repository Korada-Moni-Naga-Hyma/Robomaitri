import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robomaitri_onem2m'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.ini')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.yaml') + glob('maps/*.pgm')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.ini') + glob('config/*.fcp')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tihan409013',
    maintainer_email='tihan409013@todo.todo',
    description='RoboMaitri: multi-robot warehouse simulation with cooperative task sharing',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'go_to = robomaitri_onem2m.go_to:main',
            'robot_agent = robomaitri_onem2m.robot_agent:main',
            'mec_twin_bridge = robomaitri_onem2m.mec_twin_bridge:main',
            'send_task = robomaitri_onem2m.send_task:main',
            'fleet_monitor = robomaitri_onem2m.fleet_monitor:main',
            'fleet_viz = robomaitri_onem2m.fleet_viz:main',
            'onem2m_check = robomaitri_onem2m.onem2m_check:main',
            'context_hub = robomaitri_onem2m.services:hub_main',
            'coord_engine = robomaitri_onem2m.services:engine_main',
        ],
    },
)

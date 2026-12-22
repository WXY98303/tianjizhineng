from glob import glob
from setuptools import setup

setup(
    name='scene', version='0.1.0', packages=['scene'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/scene']),
                ('share/scene', ['package.xml']),
                ('share/scene/launch', ['launch/scene.launch.py']),
                ('share/scene/config', ['config/arm_positions.json', 'config/arm_positions_1216.json', 'config/workpieceRange.yaml', 'config/photo_position.yaml', *glob('config/photo[12]_A[123].yaml'), 'config/grasp.yaml', 'config/place.yaml', 'config/workpiece_transition.yaml'])],
    install_requires=['setuptools', 'paho-mqtt>=1.5,<2'], zip_safe=True,
    maintainer='Workspace maintainer', maintainer_email='maintainer@example.com',
    description='MQTT vision targets in the robot body frame', license='UNLICENSED',
    entry_points={'console_scripts': ['vision_targets = scene.node:main']},
)

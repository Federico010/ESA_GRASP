from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'grasp_hw'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(include=['grasp_hw', 'grasp_hw.*']),  # Ensure 'sensors' is included
    package_dir={'': '.'},

    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/grasp_hw']),
        ('share/grasp_hw', ['package.xml']),
        ('share/grasp_hw/launch', glob('launch/*.launch.py')),
        ('share/grasp_hw/src', glob('src/*.py')),
        ('share/grasp_hw/config', [f for f in glob('config/*') if os.path.isfile(f)]),
        ('share/grasp_hw/config/calib', [
            'config/calib/left.yaml',
            'config/calib/right.yaml'
        ]),
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='GRASP Team',
    maintainer_email='grasproboticarm@gmail.com',
    description='GRASP manipulator simulation and control package.',
    license='Proprietary - GRASP Team',
    # tests_require=['pytest'],
    
    entry_points={
        'console_scripts': [
            'pid_controller = grasp_hw.controller.pid_controller_real:main',
            'absolute_encoder = grasp_hw.sensors.absolute_encoder:main',
            'stereo_detector = grasp_hw.vision.stereo_detector_node:main',
            'camera_node = grasp_hw.vision.camera_node:main',
            'calibration_node = grasp_hw.utils.calibration:main',
            'test_case1_node = grasp_hw.controller.test_case1_node:main',
            'test_case2_node = grasp_hw.controller.test_case2_node:main',
            'test_case3_node = grasp_hw.controller.test_case3_node:main',
            'test_case4_node = grasp_hw.controller.test_case4_node:main',
            'open_tentacles = grasp_hw.controller.open_tentacles:main',
            'floating_node = grasp_hw.controller.floating:main',
            'platform_control_logging_node = grasp_hw.controller.platform_control_logging:main',
        ],
    },
)
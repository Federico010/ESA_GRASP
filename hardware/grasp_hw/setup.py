from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'grasp_hw'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(include=['controller', 'controller.*', 'sensors', 'sensors.*','vision', 'vision.*', 'utils', 'utils.*']),  # Ensure 'sensors' is included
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
            'pid_controller = controller.pid_controller_real:main',
            'absolute_encoder = sensors.absolute_encoder:main',
            'stereo_detector = vision.stereo_detector_node:main',
            'camera_node = vision.camera_node:main',
            'calibration_node = utils.calibration:main',
            'test_case1_node = controller.test_case1_node:main',
            'test_case2_node = controller.test_case2_node:main',
            'test_case3_node = controller.test_case3_node:main',
            'test_case4_node = controller.test_case4_node:main',
            'open_tentacles = controller.open_tentacles:main',
            'floating_node = controller.floating:main',
            'platform_control_logging_node = controller.platform_control_logging:main',
        ],
    },
)
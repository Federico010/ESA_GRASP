from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'grasp_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(include=['grasp_sim', 'grasp_sim.*']),
    package_dir={'': '.'},

    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/grasp_sim']),
        ('share/grasp_sim', ['package.xml']),
        ('share/grasp_sim/launch', glob('launch/*.launch.py')),
        ('share/grasp_sim/src', glob('src/*.py')),
        ('share/grasp_sim/config', [f for f in glob('config/*') if os.path.isfile(f)]),
        ('share/grasp_sim/description/urdf', glob('description/urdf/*')),
        ('share/grasp_sim/models', glob('models/**/*.sdf', recursive=True)),
        ('share/grasp_sim/models/3R_description', ['models/3R_description/3R_description.sdf', 'models/3R_description/model.config']),
        ('share/grasp_sim/models/3R_description/meshes/collision', glob('models/3R_description/meshes/collision/*.stl')),
        ('share/grasp_sim/models/3R_description/meshes/visual', glob('models/3R_description/meshes/visual/*.dae')),
        ],
    
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='GRASP Team',
    maintainer_email='grasproboticteam@gmail.com',
    description='GRASP manipulator simulation and control package.',
    license='Proprietary - GRASP Team',

    entry_points={
        'console_scripts': [
            'pd_controller = grasp_sim.controller.pd_controller_node:main',
            'absolute_encoder = grasp_sim.sensors.absolute_encoder:main',
            'incremental_encoder = grasp_sim.sensors.incremental_encoder:main',
        ],
    },
)

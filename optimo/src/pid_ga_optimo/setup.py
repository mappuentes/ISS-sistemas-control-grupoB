import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'pid_ga_optimo'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launcher y perfiles de configuración en install/pid_ga_optimo/share/pid_ga_optimo/
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grupo B',
    maintainer_email='robotica@todo.todo',
    description='Ajuste de un PID con algoritmo genético: versión conjunta del grupo B',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ga_node = pid_ga_optimo.ga_node:main',
        ],
    },
)

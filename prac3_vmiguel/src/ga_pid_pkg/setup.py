import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ga_pid_pkg'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Marca el paquete en el índice de ament (lo usa ros2 run/launch para encontrarlo)
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Instala launcher y configuración en install/ga_pid_pkg/share/ga_pid_pkg/
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tu nombre',
    maintainer_email='tu_correo@alumnos.upm.es',
    description='Ajuste de un PID mediante algoritmo genético',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # ros2 run ga_pid_pkg ga_node  ->  ga_pid_pkg/ga_node.py : main()
            'ga_node = ga_pid_pkg.ga_node:main',
        ],
    },
)

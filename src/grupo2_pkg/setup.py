import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'grupo2_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='slawhs',
    maintainer_email='ignagaja@gmail.com',
    description='Rutinas del grupo 2 para la tarea del brazo AgileX Nero',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'waypoint_manager = grupo2_pkg.waypoint_manager:main',
            'interceptar_cubo = grupo2_pkg.interceptar_cubo:main',
            'recoger_cubo = grupo2_pkg.recoger_cubo:main',
            'calibrar_agarre = grupo2_pkg.calibrar_agarre:main',
            'calibrar_reposo = grupo2_pkg.calibrar_reposo:main',
            'espejo_mujoco = grupo2_pkg.espejo_mujoco:main',
            'armar_piramide_sensor = grupo2_pkg.armar_piramide_sensor:main',
            'proximity_sensor_node = grupo2_pkg.proximity_sensor_node:main',
            'cubo_hil = grupo2_pkg.cubo_hil:main',
            'ik_nero = grupo2_pkg.ik_nero:main',
            'armar_piramide = grupo2_pkg.armar_piramide:main',
            'armar_piramide_cinta = grupo2_pkg.armar_piramide_cinta:main',
            'ik_nero_cbf = grupo2_pkg.ik_nero_cbf:main',
            'esquivar_cubos_cinta = grupo2_pkg.esquivar_cubos_cinta:main',
            'estimador_cubos_sensor = grupo2_pkg.estimador_cubos_sensor:main',
            'cubos_virtuales = grupo2_pkg.cubos_virtuales:main',
            'barrer_cinta = grupo2_pkg.barrer_cinta:main',
        ],
    },
)

from setuptools import setup
import os
from glob import glob

package_name = 'livox_benchmark'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'range_benchmark = livox_benchmark.range_benchmark:main',
            'density_benchmark = livox_benchmark.density_benchmark:main',
            'thermal_benchmark = livox_benchmark.thermal_benchmark:main',
            'system_benchmark = livox_benchmark.system_benchmark:main',
            'plane_benchmark = livox_benchmark.plane_benchmark:main',
        ],
    },
)

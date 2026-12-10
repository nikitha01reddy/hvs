from setuptools import setup
import os
from glob import glob

package_name = 'hvs_thermal'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='HVS-Bot Team',
    maintainer_email='hvsbot@accommos.dev',
    description='MLX90640 thermal camera driver, hotspot detection and thermal inspection reporting.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mlx90640_node = hvs_thermal.mlx90640_node:main',
        ],
    },
)

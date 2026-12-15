from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'arm_description'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.[pxy][yma]*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='harshith',
    maintainer_email='harshith@todo.todo',
    description='Arm description package',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = arm_description.serial_bridge:main',
            'current_plot = arm_description.current_plot:main',
            'imu_plot = arm_description.imu_plot:main',
            'env_plot = arm_description.env_plot:main',
        ],
    },
)

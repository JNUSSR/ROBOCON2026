from setuptools import setup
from glob import glob
import os

package_name = 'berxel_camera_ros2'

setup(
    name=package_name,
    version='0.0.0',
    packages=['cam'],  #  只安装 cam 这个 Python 包
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wang',
    maintainer_email='852278776@qq.com',
    description='Berxel camera ROS2 driver with Python node',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'center1 = cam.center1:main',  #  指向 cam 包下的 center1.py:main
            #'box_center_3d = cam.wea:main',
        ],
    },
)

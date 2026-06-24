from setuptools import find_packages, setup

package_name = 'cam'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wang',
    maintainer_email='852278776@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'center1 = cam.center1:main',
            'center2 = cam.center2:main',
            'save_ply = cam.save_ply:main',
            '6D = cam.6D:main',
            '6D2 = cam.6D2:main',
            '6D3 = cam.6D3:main',
            'box_center_3d = cam.wea:main',
            'wea1 = cam.wea1:main',      # 新增：wea1.py的可执行节点
            'wea_zong1 = cam.wea_zong1:main'      # 新增：wea1.py的可执行节点
        ],
    },
)

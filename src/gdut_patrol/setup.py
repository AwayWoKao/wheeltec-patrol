from glob import glob
from setuptools import find_packages, setup


package_name = 'gdut_patrol'


setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='gdut',
    maintainer_email='gdut@localhost',
    description='Authenticated web waypoint patrol scheduler for Nav2.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'patrol_server = gdut_patrol.patrol_node:main',
            'stall_detector = gdut_patrol.stall_detector_node:main',
        ],
    },
)

from glob import glob
from setuptools import find_packages, setup

package_name = 'rpse_ekf'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='adarsh',
    maintainer_email='teamtekzio@gmail.com',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ekf_node = rpse_ekf.ekf_node:main',
            'gt_recorder = rpse_ekf.gt_recorder:main',
            'scan_matcher = rpse_ekf.scan_matcher:main',
            'cov_relay = rpse_ekf.cov_relay:main',
            'fault_injector = rpse_ekf.fault_injector:main',
            'auto_driver = rpse_ekf.auto_driver:main',
        ],
    },
)

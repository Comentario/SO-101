from setuptools import find_packages, setup

package_name = 'so101_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/so101.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Daniel Alipazaga Lazo',
    maintainer_email='alipazaga.daniel@gmail.com',
    description='ROS 2 driver for the SO-101 arm: joint states, safe commands, torque service.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'driver_node = so101_driver.driver_node:main',
        ],
    },
)

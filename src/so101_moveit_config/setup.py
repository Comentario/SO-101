import glob

from setuptools import setup

package_name = 'so101_moveit_config'

setup(
    name=package_name,
    version='0.0.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob.glob('config/*.yaml') + ['config/so101.srdf']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.py')),
        ('share/' + package_name + '/rviz', glob.glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Daniel Alipazaga Lazo',
    maintainer_email='alipazaga.daniel@gmail.com',
    description='MoveIt 2 configuration of the SO-101.',
    license='Apache-2.0',
)

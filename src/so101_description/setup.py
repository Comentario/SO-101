import glob

from setuptools import setup

package_name = 'so101_description'

setup(
    name=package_name,
    version='0.0.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/urdf', glob.glob('urdf/*.urdf')),
        ('share/' + package_name + '/meshes', glob.glob('meshes/*.stl')),
        ('share/' + package_name + '/launch', glob.glob('launch/*.py')),
        ('share/' + package_name + '/rviz', glob.glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Daniel Alipazaga Lazo',
    maintainer_email='alipazaga.daniel@gmail.com',
    description='URDF and meshes of the SO-101 arm.',
    license='Apache-2.0',
)

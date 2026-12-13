import glob

from setuptools import find_packages, setup

package_name = 'so101_pick_place'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['pick_place = so101_pick_place.pick_place:main']},
    zip_safe=True,
    maintainer='Daniel Alipazaga Lazo',
    maintainer_email='alipazaga.daniel@gmail.com',
    description='Pick and place of the SO-101.',
    license='Apache-2.0',
)

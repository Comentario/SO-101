import glob

from setuptools import find_packages, setup

package_name = 'so101_cameras'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.py')),
        ('share/' + package_name + '/config', glob.glob('config/*')),
        ('lib/' + package_name, ['scripts/attach_cameras.sh']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['block_detector = so101_cameras.block_detector:main']},
    zip_safe=True,
    maintainer='Daniel Alipazaga Lazo',
    maintainer_email='alipazaga.daniel@gmail.com',
    description='Wrist and overhead cameras of the SO-101.',
    license='Apache-2.0',
)

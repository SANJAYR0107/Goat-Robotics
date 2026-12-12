from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'butler_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer=os.environ.get('BUTLER_MAINTAINER', 'SANJAY R'),
    maintainer_email=os.environ.get('BUTLER_MAINTAINER_EMAIL', 'sanjayrr258@gmail.com'),
    description='Nav2 navigation package for the Restaurant Butler Robot.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [],
    },
)

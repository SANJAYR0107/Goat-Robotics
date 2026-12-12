from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'butler_core'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer=os.environ.get('BUTLER_MAINTAINER', 'SANJAY R'),
    maintainer_email=os.environ.get('BUTLER_MAINTAINER_EMAIL', 'sanjayrr258@gmail.com'),
    description='Task-management and state machine for the Restaurant Butler Robot.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'butler_node = butler_core.butler_node:main',
            'mock_nav_server = butler_core.mock_nav_server:main',
        ],
    },
)

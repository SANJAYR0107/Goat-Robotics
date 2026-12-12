import os

from setuptools import find_packages, setup

package_name = 'butler_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer=os.environ.get('BUTLER_MAINTAINER', 'SANJAY R'),
    maintainer_email=os.environ.get('BUTLER_MAINTAINER_EMAIL', 'sanjayrr258@gmail.com'),
    description='CLI tools for the Restaurant Butler Robot.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'butler_order = butler_tools.order_cli:main',
            'butler_confirm = butler_tools.confirm_cli:main',
            'butler_cancel = butler_tools.cancel_cli:main',
            'butler_status = butler_tools.status_cli:main',
        ],
    },
)

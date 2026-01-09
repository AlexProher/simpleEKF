import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'simpleekf'
submodules = package_name + '/base_code'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']) + [submodules],
   data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml'))

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='alex',
    maintainer_email='aleksandr.prokhorov@example.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'simple_ekf = simpleekf.simple_ekf:main'
        ],
    },
)

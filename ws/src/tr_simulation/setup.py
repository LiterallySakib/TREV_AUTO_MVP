from glob import glob

from setuptools import find_packages, setup

package_name = 'tr_simulation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aidan Ahn',
    maintainer_email='aidanahn08@gmail.com',
    description='Simulator adapters for the Terps Racing autonomous driving system.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'fsds_adapter_node = tr_simulation.fsds_adapter_node:main',
        ],
    },
)

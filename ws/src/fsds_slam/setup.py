from setuptools import setup

package = 'fsds_slam'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        ('share/' + package + '/config', ['config/slam.yaml', 'config/TREV Cone SLAM.json']),
        ('share/' + package + '/launch', ['launch/simulated_cones.launch.py', 'launch/slam.launch.py']),
    ],
    install_requires=['setuptools', 'PyYAML'],
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'simulated_cones = fsds_slam.simulated_cones:main',
        'slam = fsds_slam.slam_node:main',
    ]},
)

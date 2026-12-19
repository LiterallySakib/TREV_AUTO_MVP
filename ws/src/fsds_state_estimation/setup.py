from setuptools import setup

package = 'fsds_state_estimation'

setup(
    name=package,
    version='0.0.1',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy'],
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'velocity_estimator = fsds_state_estimation.velocity_estimator:main',
        ],
    },
)

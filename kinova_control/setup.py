from setuptools import find_packages, setup

package_name = 'kinova_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/kinova_control.launch.py']),
        ('share/' + package_name + '/config', [
            'config/j2n6s300_control.yaml',
            'config/m1n6s300_control.yaml',
            'config/j2s6s200_control.yaml',
            'config/j2n7s300_control.yaml',
            'config/m1n6s200_control.yaml',
            'config/j2s7s300_control.yaml',
            'config/j2s6s300_control.yaml',
            'config/j2n6s300_control_back.yaml',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kinova Support',
    maintainer_email='support@kinova.ca',
    description='Kinova control helpers (ROS 2)',
    license='BSD',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'move_robot = kinova_control.move_robot:main',
        ],
    },
)

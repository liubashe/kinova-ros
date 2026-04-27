from setuptools import find_packages, setup

package_name = 'kinova_demo'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kinova Support',
    maintainer_email='support@kinova.ca',
    description='Kinova demos (ROS 2)',
    license='BSD',
    entry_points={
        'console_scripts': [
            'pose_action_client = kinova_demo.pose_action_client:main',
            'joints_action_client = kinova_demo.joints_action_client:main',
            'fingers_action_client = kinova_demo.fingers_action_client:main',
        ],
    },
)

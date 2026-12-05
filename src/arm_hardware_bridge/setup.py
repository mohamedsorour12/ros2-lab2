from setuptools import find_packages, setup

package_name = 'arm_hardware_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics Student',
    maintainer_email='student@example.com',
    description='ROS 2 to microcontroller USB serial bridge for servo control.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = arm_hardware_bridge.serial_bridge_node:main',
        ],
    },
)

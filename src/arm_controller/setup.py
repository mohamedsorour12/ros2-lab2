from setuptools import find_packages, setup

package_name = 'arm_controller'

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
    description='Trajectory bridge, publisher node, and slider GUI for the 4-DOF robotic arm.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'trajectory_to_gz = arm_controller.trajectory_to_gz:main',
            'trajectory_publisher = arm_controller.trajectory_publisher:main',
            'arm_gui = arm_controller.arm_gui:main',
        ],
    },
)

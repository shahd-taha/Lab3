from setuptools import find_packages, setup

package_name = 'arm_control'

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
    maintainer='your_name',
    maintainer_email='you@example.com',
    description='Trajectory publisher, hardware bridge and pick-and-place action server for the assignment arm',
    license='MIT',
    entry_points={
        'console_scripts': [
            'trajectory_publisher = arm_control.trajectory_publisher:main',
            'hardware_bridge = arm_control.hardware_bridge:main',
            'pick_and_place_server = arm_control.pick_and_place_server:main',
        ],
    },
)

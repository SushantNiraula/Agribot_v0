from setuptools import find_packages, setup

package_name = 'arm_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sushant Niraula',
    maintainer_email='sushantniraula01@gmail.com',
    description='Inspection arm on the Raspberry Pi (PCA9685 servos): CropInspection action server, keyboard teleop and image capture.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'arm_controller = arm_control.arm_controller:main',
            'arm_teleop = arm_control.arm_teleop:main',
            'arm_action_controller = arm_control.arm_action_controller:main',
            'image_saver = arm_control.image_saver:main',
        ],
    },
)

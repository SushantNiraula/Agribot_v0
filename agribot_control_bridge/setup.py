from setuptools import find_packages, setup

package_name = 'agribot_control_bridge'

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
    description='Socket.IO client linking the Flask monitoring server to ROS 2: control mode, emergency stop, inspection events and arm feedback.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'agribot_control_bridge = agribot_control_bridge.agribot_control_bridge:main'
        ],
    },
)

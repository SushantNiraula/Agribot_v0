from setuptools import find_packages, setup

package_name = 'agribot_flask_bridge'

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
    description='Socket.IO client that streams telemetry and camera images to the Flask monitoring server and receives cmd_vel, control mode, emergency stop and arm commands.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'bridge_node = agribot_flask_bridge.bridge_node:main'
        ],
    },
)

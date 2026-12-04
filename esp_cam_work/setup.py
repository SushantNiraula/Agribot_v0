from setuptools import find_packages, setup

package_name = 'esp_cam_work'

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
    description='Reads the ESP32-CAM HTTP stream and publishes it as ROS 2 image topics.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'esp32_cam_node = esp_cam_work.esp32_cam_node:main',
        ],
    },
)

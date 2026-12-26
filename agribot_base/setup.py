from setuptools import find_packages, setup

package_name = 'agribot_base'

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
    description='Wheel odometry: converts left/right encoder ticks from the Pico 2 firmware into nav_msgs/Odometry on /wheel/odometry and (optionally) the odom to base_link TF.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'tick_to_odom = agribot_base.tick_to_odom:main',
        ],
    },
)

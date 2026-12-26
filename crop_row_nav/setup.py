from setuptools import find_packages, setup

package_name = 'crop_row_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', ['models/unet_quantized.tflite']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sushant Niraula',
    maintainer_email='sushantniraula01@gmail.com',
    description='Camera-based crop-row navigation: HSV strip navigator with end-of-row state machine, green follower, image throttler and a LiteRT U-Net crop-row detector.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'crop_row_detector = crop_row_nav.crop_row_detector:main',
            'crop_row_navigator = crop_row_nav.crop_row_navigator:main',
            'image_throttler = crop_row_nav.image_throttler:main',
            'green_follower = crop_row_nav.green_follower:main', # <-- FIXED TYPO HERE
        ],
    },
)
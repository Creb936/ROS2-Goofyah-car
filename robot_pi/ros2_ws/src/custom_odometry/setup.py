from setuptools import setup

package_name = 'custom_odometry'

setup(
    name=package_name,
    version='0.0.1',

    packages=[package_name],

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],

    install_requires=[
        'setuptools',
    ],

    zip_safe=True,

    maintainer='pix',
    maintainer_email='pix@localhost',

    description='Custom differential drive odometry',

    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'serial_reader = '
            'custom_odometry.serial_reader:main',
        'wheel_odometry = custom_odometry.wheel_odometry_node:main',
        ],
    },
)

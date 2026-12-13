from glob import glob
import os

from setuptools import setup

package_name = 'stereo_hand_raise'


def tree(src):
    """data_files entries that install every file under src (keeps the folder layout)."""
    out = {}
    for path in glob(os.path.join(src, '**', '*'), recursive=True):
        if os.path.isfile(path):
            out.setdefault(os.path.join('share', package_name, os.path.dirname(path)), []).append(path)
    return list(out.items())


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ] + tree('models'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dung',
    maintainer_email='toilanguoi936@gmail.com',
    description='Stereo hand-raise detection: YOLO pose (NCNN) on two Raspberry Pi cameras + distance',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pose_detector = stereo_hand_raise.pose_detector_node:main',
            'stereo_range = stereo_hand_raise.stereo_range_node:main',
            'stereo_calibrator = stereo_hand_raise.stereo_calibrator_node:main',
        ],
    },
)

from setuptools import setup
from pathlib import Path
import os

package_name = 'pushbot_bringup'
data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
]

# Install regular source/assets only; exclude __pycache__ and .pyc artifacts.
for folder in ('launch', 'config', 'worlds', 'maps'):
    source_dir = Path(folder)
    files = sorted(
        str(path) for path in source_dir.iterdir()
        if path.is_file() and path.suffix != '.pyc' and path.name != '.DS_Store'
    )
    data_files.append((os.path.join('share', package_name, folder), files))

setup(
    name=package_name,
    version='1.0.0',
    packages=[],
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    description='Gazebo/SLAM/Nav2 bringup for the autonomous cube pusher',
    license='Apache-2.0',
    entry_points={},
)

from setuptools import setup
from glob import glob
import os

package_name = 'pushbot_bringup'

data_files = [('share/ament_index/resource_index/packages', ['resource/' + package_name]),
              ('share/' + package_name, ['package.xml'])]
for folder in ['launch', 'config', 'worlds', 'maps']:
    data_files.append((os.path.join('share', package_name, folder), glob(os.path.join(folder, '*'))))

setup(name=package_name, version='1.0.0', packages=[], data_files=data_files,
      install_requires=['setuptools'], zip_safe=True,
      description='Gazebo/SLAM/Nav2 bringup for the autonomous cube pusher',
      license='Apache-2.0', entry_points={})

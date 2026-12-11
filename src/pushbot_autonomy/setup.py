from setuptools import setup
package_name = 'pushbot_autonomy'
setup(name=package_name, version='1.0.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True,
      description='RGB cube detector and Nav2 pushing task manager',
      license='Apache-2.0', entry_points={'console_scripts': [
          'color_detector = pushbot_autonomy.color_detector:main',
          'task_manager = pushbot_autonomy.task_manager:main',
          'odom_tf_broadcaster = pushbot_autonomy.odom_tf_broadcaster:main',
          'coverage_explorer = pushbot_autonomy.coverage_explorer:main',
          'cmd_vel_mux = pushbot_autonomy.cmd_vel_mux:main',
      ]})

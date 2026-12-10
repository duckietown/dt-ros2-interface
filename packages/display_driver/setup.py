from setuptools import setup
import os
from glob import glob

package_name = 'display_driver'

setup(
 name=package_name,
 version='0.0.1',
 packages=[package_name],
 data_files=[
     ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
     ('share/' + package_name, ['package.xml']),
     (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
   ],
 install_requires=['setuptools'],
 zip_safe=True,
 maintainer='Andrea F. Daniele',
 maintainer_email='afdaniele@duckietown.com',
 description='ROS2 OLED Display Driver Package (ROS 2 to DTPS bridge)',
 license='None',
 tests_require=['pytest'],
 entry_points={
     'console_scripts': [
        "display_driver_node = display_driver.display_driver_node:main"
     ],
   },
)

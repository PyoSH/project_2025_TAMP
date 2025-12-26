from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'TaskPlanner_test'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # --- 아래 두 줄을 추가하세요 ---
        (os.path.join('share', package_name, 'launch'), 
         glob(os.path.join('launch', '*.[pxy][yma]*')))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pyo',
    maintainer_email='jeongmok99@koreatech.ac.kr',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bt_main = TaskPlanner_test.bt_main:main',
            'vision_marker = TaskPlanner_test.visionMarker:main',  # 추가됨
            'robot_action = TaskPlanner_test.robotAction:main',    # 추가됨
            'handEye = TaskPlanner_test.handEyeCalib:main',    # 추가됨
        ],
    },
)
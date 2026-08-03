from setuptools import setup
import os
from glob import glob

package_name = 'final_project'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # ★★★ [추가 1] launch 폴더 설치 ★★★
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        
        # ★★★ [추가 2] config 폴더(키 파일) 설치 ★★★
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='woojae',
    maintainer_email='woojae@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_motion_node = final_project.robot_motion_node:main',
        ],
    },
)

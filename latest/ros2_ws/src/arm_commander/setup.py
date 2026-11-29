import os                                      # 追加
from glob import glob                          # 追加
from setuptools import find_packages, setup

package_name = 'arm_commander'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # ２行追加
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yohta',
    maintainer_email='yohta@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'step1_joints = arm_commander.step1_joints:main',
            'step2_pose = arm_commander.step2_pose:main',
            'step3_gripper = arm_commander.step3_gripper:main',
            'commander = arm_commander.commander:main',
            'camera_check = arm_commander.camera_check:main',
            'estop_console = arm_commander.estop_console:main',
        ],
    },
)

from glob import glob

from setuptools import setup

package_name = 'warehouse_robot_navigation'
share = 'share/' + package_name

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (share + '/launch', glob('launch/*.launch.py')),
        (share + '/config', glob('config/*.yaml')),
        (share + '/rviz', glob('rviz/*.rviz')),
        (share + '/maps', glob('maps/*')),
    ],
    entry_points={'console_scripts': [
        'wait_for_scan = warehouse_robot_navigation.readiness:main',
        'wait_for_localization = warehouse_robot_navigation.navigation_readiness:main',
        'set_initial_pose = warehouse_robot_navigation.initial_pose:main',
        'goal_sequence = warehouse_robot_navigation.goal_sequence:main',
        'warehouse_cargo = warehouse_robot_navigation.cargo:main',
    ]},
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=False,
    maintainer='Yusuf Emre Gözcü',
    maintainer_email='yusuf_emre_gzc@localhost.localdomain',
    description='Shared simulation and validation infrastructure for warehouse navigation.',
    license='MIT',
)

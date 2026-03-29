from setuptools import find_packages, setup

package_name = 'my_slam_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    ('share/ament_index/resource_index/packages',
        ['resource/my_slam_bringup']),
    ('share/my_slam_bringup', ['package.xml']),
    ('share/my_slam_bringup/launch', ['launch/slam_all.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mech',
    maintainer_email='mech@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)

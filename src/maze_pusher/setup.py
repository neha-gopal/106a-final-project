from glob import glob

from setuptools import find_packages, setup

package_name = 'maze_pusher'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='C106A Maze Pusher team',
    maintainer_email='GarySUppal@users.noreply.github.com',
    description='TurtleBot pushes boxes through a maze to a target.',
    license='TODO',
    entry_points={
        'console_scripts': [
            'mission = maze_pusher.mission_node:main',
            'sim = maze_pusher.sim_node:main',
            'make_map = maze_pusher.make_map:main',
            'fill_map = maze_pusher.fill_map:main',
        ],
    },
)

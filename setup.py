from glob import glob
from setuptools import setup

package_name = 'treasure_hunt'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/pddl', glob('pddl/*.pddl')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Experimental Robotics Laboratory',
    maintainer_email='todo@todo.todo',
    description='Treasure hunt oracle and PDDL domain (Assignment 2)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'oracle = treasure_hunt.oracle:main',
            'mission_controller = treasure_hunt.mission_controller:main',
            'move_to_action_node = treasure_hunt.move_to_action:main',
            'search_marker_action_node = treasure_hunt.search_marker_action:main',
            'read_clue_action_node = treasure_hunt.read_clue_action:main',
            'pick_key_action_node = treasure_hunt.pick_key_action:main',
            'claim_treasure_action_node = treasure_hunt.claim_treasure_action:main',
        ],
    },
)
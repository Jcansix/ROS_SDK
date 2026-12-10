from glob import glob
from setuptools import setup

name = 'tag_distance_mission'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml', 'README.md', 'VALIDATION.md', 'TEACHING.md',
                           'REFLECTOR.md', 'COMMANDS_CN.txt']),
        ('share/' + name + '/config', glob('config/*.yaml') + glob('config/*.csv')),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
        ('share/' + name + '/tools', glob('tools/*.py')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='wheeltec', maintainer_email='wheeltec@todo.todo',
    description='Camera-referenced electromagnetic distance mission', license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'distance_mission = tag_distance_mission.mission_node:main',
        'distance_tag_detector = tag_distance_mission.vision_node:main',
        'distance_record_station = tag_distance_mission.record_node:main',
        'distance_teach = tag_distance_mission.teach_cli:main',
    ]},
)

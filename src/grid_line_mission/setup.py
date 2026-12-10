from setuptools import setup


package_name = 'grid_line_mission'


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
         ['config/apriltag_detector.yaml', 'config/single_edge_mission.yaml',
          'config/two_point_cycle_mission.yaml',
          'config/tag_0_reference.yaml', 'config/tag_1_reference.yaml']),
        ('share/' + package_name + '/launch',
         ['launch/apriltag_detector.launch.py',
          'launch/single_edge_mission.launch.py',
          'launch/two_point_cycle_mission.launch.py',
          'launch/tag_reference_recorder.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wheeltec',
    maintainer_email='wheeltec@todo.todo',
    description='AprilTag detection for electromagnetic line grid missions',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'apriltag_detector = grid_line_mission.apriltag_detector:main',
            'single_edge_mission = grid_line_mission.single_edge_mission:main',
            'two_point_cycle_mission = '
            'grid_line_mission.two_point_cycle_mission:main',
            'tag_reference_recorder = '
            'grid_line_mission.tag_reference_recorder:main',
        ],
    },
)

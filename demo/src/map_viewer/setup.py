from setuptools import find_packages, setup

package_name = 'map_viewer'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/gazebo_lane.launch.py',
            'launch/map_viewer.launch.py',
        ]),
        ('share/' + package_name + '/config',
            ['config/map_viewer_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Top-down map viewer with LLM-based robot position marking.',
    license='MIT-0',
    entry_points={
        'console_scripts': [
            'map_viewer_node = map_viewer.map_viewer_node:main',
        ],
    },
)

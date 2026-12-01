from setuptools import find_packages, setup

package_name = 'garbage_mission'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pi',
    maintainer_email='pi@ucsd.edu',
    description='GPS waypoint and OAK-D bottle visual approach mission nodes',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gps_node = garbage_mission.gps_node:main',
            'record_path = garbage_mission.record_path:main',
            'mission_node = garbage_mission.mission_node:main',
            'grabber_node = garbage_mission.grabber_node:main',
        ],
    },
)

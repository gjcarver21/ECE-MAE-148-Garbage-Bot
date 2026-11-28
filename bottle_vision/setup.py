from setuptools import find_packages, setup

package_name = 'bottle_vision'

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
    description='OAK-D YOLOv8n bottle detection and HSV color classification node',
    license='MIT',
    entry_points={
        'console_scripts': [
            'oakd_bottle_node = bottle_vision.oakd_bottle_node:main',
        ],
    },
)
from setuptools import setup, find_packages

package_name = 'ros2_gazebo_random_track_generator'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Rafael Carbonell Lázaro',
    maintainer_email='rafapenya96@gmail.com',
    description='Generate random 2D racing circuits (PNG, CSV, YAML, SDF)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'generate_track = ros2_gazebo_random_track_generator.generate_track:main',
        ],
    },
)

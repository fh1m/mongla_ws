from setuptools import setup, find_packages

package_name = 'mongla_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    # The course priors are mongla_localization's package data, not this
    # package's: mongla_planner ships no courses/ directory.
    include_package_data=True,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Muhammad Fahim Faisal',
    description=(
        'Mission planner: MonglaClient Python API + `mongla` CLI + '
        'mission scripts and the state machines that compose them.'
    ),
    license='MIT',
    entry_points={
        'console_scripts': [
            # Operator CLI: `ros2 run mongla_planner mongla <cmd> [...]`
            'mongla  = mongla_planner.cli:main',
            # Mission runner: `ros2 run mongla_planner mission <name>`
            'mission = mongla_planner.mission:main',
        ],
    },
)

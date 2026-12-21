from setuptools import setup, find_packages

package_name = 'arati_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    # The course priors are arati_localization's package data, not this
    # package's: arati_planner ships no courses/ directory.
    include_package_data=True,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Muhammad Fahim Faisal',
    description=(
        'Mission planner: AratiClient Python API + `arati` CLI + '
        'mission scripts and the state machines that compose them.'
    ),
    license='MIT',
    entry_points={
        'console_scripts': [
            # Operator CLI: `ros2 run arati_planner arati <cmd> [...]`
            'arati  = arati_planner.cli:main',
            # Mission runner: `ros2 run arati_planner mission <name>`
            'mission = arati_planner.mission:main',
        ],
    },
)

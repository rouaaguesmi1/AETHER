from glob import glob

from setuptools import find_packages, setup

package_name = 'aether_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    # colcon runs pytest only for packages that declare it here.
    extras_require={'test': ['pytest']},
    zip_safe=False,
    maintainer='AETHER maintainers',
    maintainer_email='maintainers@aether.invalid',
    description='Nav2 navigation, localisation and mapping for AETHER fleets.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'go_to = aether_navigation.go_to:main',
            'slam_report = aether_navigation.slam_report:main',
            'station_tour = aether_navigation.station_tour:main',
        ],
    },
)

from glob import glob

from setuptools import find_packages, setup

package_name = 'aether_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    # colcon runs pytest only for packages that declare it here.
    extras_require={'test': ['pytest']},
    zip_safe=False,
    maintainer='AETHER maintainers',
    maintainer_email='maintainers@aether.invalid',
    description='Top-level AETHER launch files and fleet visualisation.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'square_driver = aether_bringup.square_driver:main',
            'tf_aggregator = aether_bringup.tf_aggregator:main',
        ],
    },
)

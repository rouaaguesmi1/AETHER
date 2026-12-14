from setuptools import find_packages, setup

package_name = 'aether_core'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['scenarios/*.yaml']},
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy', 'PyYAML'],
    # colcon runs pytest only for packages that declare it here.
    extras_require={'test': ['pytest']},
    zip_safe=False,
    maintainer='AETHER maintainers',
    maintainer_email='maintainers@aether.invalid',
    description='ROS-independent AETHER library.',
    license='Apache-2.0',
)

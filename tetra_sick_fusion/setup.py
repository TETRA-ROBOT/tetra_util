from setuptools import setup

package_name = 'tetra_sick_fusion'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='johny',
    maintainer_email='johny@hyulimatech.co.kr',
    description='Adds the 2D SICK lidar to RTAB-Map 3D mapping (cloud merge + grid merge)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cloud_merge = tetra_sick_fusion.cloud_merge_node:main',
            'grid_merge = tetra_sick_fusion.grid_merge_node:main',
        ],
    },
)

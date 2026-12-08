from setuptools import setup

package_name = 'tetra_floor_markers'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='johny',
    maintainer_email='johny@hyulimatech.co.kr',
    description='Detects floor QR codes, 1D barcodes and AprilTags and publishes their camera-relative poses as JSON',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'floor_marker_detector = tetra_floor_markers.detector_node:main',
        ],
    },
)

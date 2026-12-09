from setuptools import setup

package_name = 'tetra_drop_detection'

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
    description='Steps up and drop-offs from a forward depth camera as an obstacle cloud for Nav2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'drop_detector = tetra_drop_detection.drop_node:main',
        ],
    },
)

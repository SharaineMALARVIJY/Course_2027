from setuptools import find_packages, setup

package_name = 'rgbd_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='camus',
    maintainer_email='pauljcamus@icloud.com',
    description='Diagnostic des nuages de points RGB-D de Webots et de la RealSense.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'test_pointcloud = rgbd_perception.test_pointcloud:main',
        ],
    },
)

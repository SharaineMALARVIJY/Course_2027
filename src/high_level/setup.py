from glob import glob

from setuptools import setup


setup(
    name='high_level',
    version='0.1.0',
    packages=['high_level'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/high_level']),
        ('share/high_level', ['package.xml', 'README.md']),
        ('share/high_level/config', sorted(glob('config/*'))),
        ('share/high_level/launch', sorted(glob('launch/*.launch.py'))),
    ],
    tests_require=['pytest'],
    install_requires=['setuptools', 'click'],
    maintainer='sorbonne',
    maintainer_email='sorbonne@todo.todo',
    description='Téléopération, cartographie et navigation de la voiture Ackermann',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'teleop = high_level.teleop:main',
            'save_map = high_level.save_map:main',
            'wait_for_localization = high_level.wait_for_localization:main',
            'sonar_backup_guard = high_level.sonar_backup_guard:main',
        ],
    },
)

from setuptools import setup


setup(
    name='high_level',
    version='0.1.0',
    packages=['high_level'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/high_level']),
        ('share/high_level', ['package.xml', 'README.md']),
    ],
    tests_require=['pytest'],
    install_requires=['setuptools', 'click'],
    maintainer='sorbonne',
    maintainer_email='sorbonne@todo.todo',
    description='Téléopération clavier de la voiture Ackermann',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'teleop = high_level.teleop:main',
        ],
    },
)

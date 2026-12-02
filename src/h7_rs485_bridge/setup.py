from setuptools import setup

name = 'h7_rs485_bridge'
surface = 'surface/H7_boat_nano_bradge'
bridges = {
    name: f'{surface}/{name}',
    'h7_black_bridge': 'underwater/black/H7_under_nano_bradge',
    'h7_blue_bridge': 'underwater/blue/H7_under_blue_nano_bradge',
}

setup(
    name=name, version='0.1.0', packages=list(bridges), package_dir=bridges,
    data_files=[
        ('share/ament_index/resource_index/packages', [f'{surface}/resource/{name}']),
        ('share/' + name, ['package.xml', 'README.md']),
        ('share/' + name + '/launch', [f'{surface}/launch/bridge.launch.py']),
    ],
    install_requires=['setuptools'], tests_require=['pytest'],
    entry_points={'console_scripts': ['fleet_bridge = h7_rs485_bridge.node:main']},
)

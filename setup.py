from setuptools import setup

name = 'robot_network_bridge'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['bridge = robot_network_bridge.node:main']},
)

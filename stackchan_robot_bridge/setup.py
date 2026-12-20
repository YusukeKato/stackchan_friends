from setuptools import setup

name = 'stackchan_robot_bridge'
setup(
    name=name,
    version='0.1.0',
    license='Apache-2.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
)

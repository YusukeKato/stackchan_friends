from setuptools import setup

name = 'stackchan_raspigibbon'
setup(
    name=name,
    version='0.1.0',
    license='Apache-2.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', ['config/scene.yaml', 'config/arm.yaml']),
        ('share/' + name + '/launch', ['launch/color_position.launch.py']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'color_position = stackchan_raspigibbon.color_position:main',
        'color_talk = stackchan_raspigibbon.color_talk:main',
        'color_pick_and_place = stackchan_raspigibbon.color_pick_and_place:main',
        'pick_server = stackchan_raspigibbon.pick_server:main',
    ]},
)

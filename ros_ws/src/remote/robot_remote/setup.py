from setuptools import setup

setup(
    name='robot_remote', version='0.1.0', packages=['robot_remote'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/robot_remote']),
        ('share/robot_remote', ['package.xml']),
    ],
    install_requires=['setuptools'], tests_require=['pytest'],
    entry_points={'console_scripts': ['remote_node = robot_remote.node:main']},
)

from setuptools import setup

setup(
    name='robot_input',
    version='0.1.0',
    packages=['robot_input'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/robot_input']),
        ('share/robot_input', ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'input_node = robot_input.node:main',
        'sample_source = robot_input.sample_source:main',
    ]},
)

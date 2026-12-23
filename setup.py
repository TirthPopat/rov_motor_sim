from setuptools import setup

name = 'rov_motor_sim'

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', ['launch/motor_sim.launch.py']),
        ('share/' + name + '/config', ['config/params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tirth Popat',
    maintainer_email='popattirth@gmail.com',
    description='Underwater vehicle motor simulator and ROS 2 bridge',
    license='MIT',
    entry_points={'console_scripts': ['motor_node = rov_motor_sim.motor_node:main']},
)

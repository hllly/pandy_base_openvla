from setuptools import setup

package_name = 'openvla_ros2'

setup(
    name=package_name,
    version='0.3.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['openvla_ros2/launch/openvla_policy.launch.py']),
        ('share/' + package_name + '/config', ['config/policy.yaml', 'config/robot_limits.yaml', 'config/canopen_mapping.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hll',
    maintainer_email='1757853547@qq.com',
    description='ROS2 binding to run OpenVLA policies on a 6-DOF arm with RGB-D (D405), with CANopen/safety integration and robot limits.',
    license='MIT',
    entry_points={'console_scripts': ['vla_policy_node = openvla_ros2.vla_policy_node:main']},
)

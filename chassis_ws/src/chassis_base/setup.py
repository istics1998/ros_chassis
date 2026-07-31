from setuptools import find_packages, setup

package_name = 'chassis_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='差速底盘基节点',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'base_node = chassis_base.base_node:main',
            'teleop_wasd = chassis_base.teleop_wasd:main',
        ],
    },
)

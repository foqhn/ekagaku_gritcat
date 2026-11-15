from setuptools import find_packages, setup

package_name = 'gritcat_motor'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='grit',
    maintainer_email='t.hararelu2530@gmail.com',
    description='GritCat の左右のモーターを cmd_vel (geometry_msgs/Twist) で動かすノード',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'motor_node = gritcat_motor.motor_node:main',
        ],
    },
)

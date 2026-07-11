from setuptools import find_packages, setup

package_name = 'pure_pursuit_rviz_demo'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/demo.launch.py']),
        ('share/' + package_name + '/urdf', ['urdf/simple_car.urdf']),
        ('share/' + package_name + '/rviz', ['rviz/pure_pursuit_demo.rviz']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Pure Pursuit virtual car path tracking demo in RViz2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'path_publisher = pure_pursuit_rviz_demo.path_publisher:main',
            'pure_pursuit_controller = pure_pursuit_rviz_demo.pure_pursuit_controller:main',
            'virtual_robot = pure_pursuit_rviz_demo.virtual_robot:main',
        ],
    },
)

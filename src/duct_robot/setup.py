from setuptools import find_packages, setup

package_name = 'duct_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CyberPickle1',
    maintainer_email='todo@todo.todo',
    description='Route planning, wall mapping and navigation for the duct robot.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'navigator = duct_robot.navigator:main',
            'odom_tf_broadcaster = duct_robot.odom_tf_broadcaster:main',
            'plan_route = duct_robot.plan_route:main',
        ],
    },
)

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
    maintainer='Joseph Frangieh',
    maintainer_email='CyberPickle1@users.noreply.github.com',
    description='Route planning, localization, wall mapping and navigation for the duct robot.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'build_wall_map = duct_robot.wall_map:main',
            'localization = duct_robot.localization:main',
            'navigator = duct_robot.navigator:main',
            'plan_route = duct_robot.plan_route:main',
            'wheel_odometry = duct_robot.wheel_odometry:main',
        ],
    },
)

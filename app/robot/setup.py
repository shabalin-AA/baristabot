from setuptools import setup

package_name = 'robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shabalin-aa',
    maintainer_email='shabalin.aa@greendatasoft.ru',
    description='Baristabot robot control node',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_node = robot.robot_node:main',
            'cv_node = robot.cv_node:main',
        ],
    },
)

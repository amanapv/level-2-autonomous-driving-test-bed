from setuptools import find_packages, setup

package_name = 'adas_basics'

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
    maintainer='amana',
    maintainer_email='your_email@example.com',
    description='ROS 2 ADAS learning package',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hello_node = adas_basics.hello_node:main',
            'sensor_node = adas_basics.sensor_node:main',
            'processor_node = adas_basics.processor_node:main',
        ],
    },
)

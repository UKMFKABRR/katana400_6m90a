from setuptools import setup

package_name = 'auto_try1'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Rizz',
    maintainer_email='rizz@todo.todo',
    description='Katana 400 demo scripts (ROS 2 port)',
    license='TODO',
    entry_points={
        'console_scripts': [
            'try3 = auto_try1.try3:main',
            'katana_ripe_approach = auto_try1.katana_ripe_approach:main',
        ],
    },
)

from glob import glob

from setuptools import setup

package_name = 'katana_motion'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Rizz',
    maintainer_email='rizz@todo.todo',
    description='Katana motion programs and teach & playback GUI',
    license='GPL',
    entry_points={'console_scripts': ['katana_motion_gui = katana_motion.motion_gui:main']},
)

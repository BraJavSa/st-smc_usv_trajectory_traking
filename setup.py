from glob import glob

from setuptools import find_packages, setup

package_name = 'st_smc_usv_trajectory_traking'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Brayan Saldarriaga-Mesa',
    maintainer_email='bsaldarriaga@inaut.unsj.edu.ar',
    description='Super-twisting sliding mode control for omnidirectional USV trajectory tracking (ROS 2 Jazzy).',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'st_smc_controller = ' + package_name + '.main:main',
            'usv_simulator = ' + package_name + '.simulator:main',
        ],
    },
)

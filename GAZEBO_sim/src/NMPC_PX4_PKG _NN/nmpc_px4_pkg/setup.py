from setuptools import find_packages, setup
import os

package_name = 'nmpc_px4_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    py_modules=['mpc_BC_network_3'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'models'),
            ['models/mpcBc_net_298.pth']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='factslab-egmc',
    maintainer_email='xx@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'nmpc_output_thrust_torque = scripts.nmpc_output_thrust_torque:main',
        ],
    },
)




from glob import glob
from setuptools import find_packages, setup

package_name = 'mpc_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=('test', 'tests', 'experiments')),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy', 'scipy', 'pandas', 'osqp'],
    zip_safe=False,
    maintainer='giorgos',
    maintainer_email='giorgos@todo.todo',
    description='Online racing-line and velocity learning MPC for F1TENTH',
    license='Not yet specified by author',
    python_requires='>=3.8',
    entry_points={'console_scripts': [
        'mpc_controller = mpc_controller.mpc_controller:main',
    ]},
)

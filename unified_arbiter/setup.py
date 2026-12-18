from glob import glob

from setuptools import setup

package_name = 'unified_arbiter'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Chenhua (Avery) Wu',
    maintainer_email='averywcc@gmail.com',
    description='One priority arbiter for the Team 4 robocar behaviors.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'unified_arbiter = unified_arbiter.node:main',
        ],
    },
)

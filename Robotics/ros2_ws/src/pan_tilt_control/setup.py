from setuptools import find_packages, setup

package_name = 'pan_tilt_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', ['launch/tracking.launch.py']),
        ('share/' + package_name + '/config', ['config/controller.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mahmoud',
    maintainer_email='noreply@example.com',
    description='PID tracking controller for the pan-tilt head.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'controller = pan_tilt_control.controller_node:main',
            'dummy_target = pan_tilt_control.dummy_target:main',
        ],
    },
)

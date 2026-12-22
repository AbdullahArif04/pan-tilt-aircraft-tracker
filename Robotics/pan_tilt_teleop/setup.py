from setuptools import find_packages, setup

package_name = 'pan_tilt_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mahmoud',
    maintainer_email='noreply@example.com',
    description='Keyboard teleop for the pan-tilt head.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'keyboard = pan_tilt_teleop.keyboard_node:main',
        ],
    },
)

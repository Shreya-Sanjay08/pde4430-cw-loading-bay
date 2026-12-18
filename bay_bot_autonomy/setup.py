"""Build script for the bay_bot_autonomy package."""
from setuptools import find_packages, setup

package_name = 'bay_bot_autonomy'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shreya-sanjay08',
    maintainer_email='shreya-sanjay08@users.noreply.github.com',
    description='Python nodes for the PDE4430 loading-bay robot',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Each node is added here as it is written
            'teleop_keyboard = bay_bot_autonomy.teleop_keyboard:main',
            'monitor = bay_bot_autonomy.monitor:main',
            'bay_autonomy = bay_bot_autonomy.bay_autonomy:main',
        ],
    },
)

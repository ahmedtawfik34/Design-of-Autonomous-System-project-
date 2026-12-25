from glob import glob
from setuptools import find_packages, setup

package_name = 'ahmed_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/models', glob('models/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ahmed',
    maintainer_email='ahmed@todo.todo',
    description='Autonomous mobile robot simulation (MCT443s)',
    license='MIT',
    entry_points={'console_scripts': [
        'lane_detector = ahmed_sim.lane_detector:main',
        'localization = ahmed_sim.localization:main',
        'obstacle_detector = ahmed_sim.obstacle_detector:main',
        'mission_control = ahmed_sim.mission_control:main',
        'evaluator = ahmed_sim.evaluator:main',
    ]},
)

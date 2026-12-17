from glob import glob

from setuptools import find_packages, setup

PKG = 'farmmate_mission'

setup(
    name=PKG,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PKG}']),
        (f'share/{PKG}', ['package.xml', 'README.md']),
        (f'lib/python/site-packages/{PKG}/core', ['farmmate_mission/core/call_profile.json']),
        (f'share/{PKG}/launch', glob('launch/*.py')),
        (f'share/{PKG}/config', glob('config/*.yaml') + glob('config/*.json') + glob('config/*.pgm')),
        (f'share/{PKG}/config/routes', glob('config/routes/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        f'move_node = {PKG}.run:move_node',
        f'dock_node = {PKG}.run:dock_node',
        f'orchestrator = {PKG}.run:orchestrator',
        f'pose_set = {PKG}.run:pose_set',
        f'fm_sim = {PKG}.run:fm_sim',
    ]},
)

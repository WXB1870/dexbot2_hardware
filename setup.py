from pathlib import Path
from setuptools import setup

PACKAGE = 'dexbot2_hardware'
setup(
    name=PACKAGE,
    version='0.1.0',
    packages=[PACKAGE],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml', 'README.md', '运行与验证.md', 'dependencies.repos']),
        (f'share/{PACKAGE}/launch', ['launch/bringup.launch.py', 'launch/rviz_teleop.launch.py']),
        *((f'share/{PACKAGE}/{directory}', sorted(str(path) for path in Path(directory).iterdir() if path.is_file()))
          for directory in ('config', 'urdf', 'deploy')),
        (f'share/{PACKAGE}/urdf/collision_meshes',
         sorted(str(path) for path in Path('urdf/collision_meshes').glob('*.STL'))),
        (f'share/{PACKAGE}/urdf/dexbot2', ['urdf/dexbot2/dexbot-2.urdf']),
        (f'share/{PACKAGE}/urdf/dexbot2/meshes',
         sorted(str(path) for path in Path('urdf/dexbot2/meshes').iterdir() if path.is_file())),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'dexbot2_real = dexbot2_hardware.outlet:main',
        'dexbot2_sim = dexbot2_hardware.simulation:main',
        'dexbot2_rviz_teleop = dexbot2_hardware.rviz_teleop:main',
    ]},
)

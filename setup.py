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
        (f'share/{PACKAGE}/launch', ['launch/bringup.launch.py']),
        *((f'share/{PACKAGE}/{directory}', sorted(str(path) for path in Path(directory).iterdir()))
          for directory in ('config', 'urdf', 'deploy')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'dexbot2_real = dexbot2_hardware.outlet:main',
        'dexbot2_sim = dexbot2_hardware.simulation:main',
        'soem_joint_feedback = dexbot2_hardware.feedback:main',
    ]},
)

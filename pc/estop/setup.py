from setuptools import setup

setup(
    name='estop',
    version='0.1.0',
    packages=['estop'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/estop']),
        ('share/estop', ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    # 진입점(estop_node · estop_stub)은 Task 4 · 5가 더한다.
    entry_points={'console_scripts': []},
)

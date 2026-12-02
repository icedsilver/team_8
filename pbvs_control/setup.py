from setuptools import find_packages, setup

package_name = 'pbvs_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='eunchan',
    maintainer_email='eunchan@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'aruco_detector = twolink_control.aruco_detection_realsense:main',
        'control_node = twolink_control.control_node:main',
        'drive_node = twolink_control.drive_node:main',
        ],
    },
)

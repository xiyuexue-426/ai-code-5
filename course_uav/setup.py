from setuptools import setup

package_name = 'course_uav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml'])
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='PX4 UAV offboard mission package (course project 4)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'offboard_demo = course_uav.offboard_demo:main',
            'gz_image_bridge = course_uav.gz_image_bridge:main',
            'spawn_target = course_uav.spawn_target:main',
            'target_detector = course_uav.target_detector:main',
            'drone_mission = course_uav.drone_mission:main',
            'eval_mission = course_uav.eval_mission:main',
        ],
    },
)
from setuptools import setup

package_name = 'go2_depth_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wzhbaba',
    maintainer_email='maintainer@example.com',
    description='Go2 depth perception: RealSense capture and policy-input preprocessing (10 Hz, 32FC1)',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'realsense_depth_node = go2_depth_camera.realsense_depth_node:main',
        ],
    },
)

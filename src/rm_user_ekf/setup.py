from setuptools import setup

package_name = 'rm_user_ekf'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='Jetson User',
    maintainer_email='jetson@example.com',
    description='EKF fusion between T265 odometry and AMCL pose for navigation.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ekf_fusion_node = rm_user_ekf.ekf_fusion_node:main',
            'alignment_checker = rm_user_ekf.alignment_checker:main',
        ],
    },
)


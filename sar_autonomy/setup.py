from setuptools import setup

package_name = 'sar_autonomy'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yeepeng',
    maintainer_email='yeepeng@example.com',
    description='SAR robot laptop autonomy and human map marker',
    license='MIT',
    entry_points={
        'console_scripts': [
            'nav_sequence = sar_autonomy.nav_sequence:main',
            'roboflow_human_publisher = sar_autonomy.roboflow_human_publisher:main',
            'laptop_human_detector = sar_autonomy.laptop_human_detector:main',
        ],
    },
) 

from setuptools import find_packages, setup

package_name = 'lv1'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/px4.py']),
        ('share/' + package_name + '/launch', ['launch/px4.launch']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='acm1',
    maintainer_email='acm1@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lv1 = lv1.lv1:main', 'px4 = lv1.px4:main'
        ],
    },
    package_data={
        package_name: ['launch/*.launch'],  # Include all launch files in the launch directory
    },
)

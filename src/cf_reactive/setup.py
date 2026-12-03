from setuptools import find_packages, setup

package_name = 'cf_reactive'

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
    maintainer='Mats',
    maintainer_email='mava0041@student.umu.se',
    description='TODO: Package description',
    license='AGPL-3.0-or-later',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'flight = cf_reactive.flight:main'
        ],
    },
)

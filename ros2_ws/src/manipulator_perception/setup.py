from setuptools import find_packages, setup

package_name = 'manipulator_perception'

setup(

    name=package_name,

    version='0.1.0',

    packages=find_packages(exclude=['test']),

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

    maintainer='Karthigeyan S',

    maintainer_email='karthigeyan1908@gmail.com',

    description='RGB-D perception for autonomous robotic manipulation',

    license='Apache-2.0',

    entry_points={

        'console_scripts': [

            'object_detector = '
            'manipulator_perception.object_detector:main',

        ],

    },

)

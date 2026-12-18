from setuptools import setup

package_name = 'robocar_ai'

setup(
    name=package_name,
    version='0.9.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml'])
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mehdi Testouri',
    maintainer_email='mehdi.testouri@uni.lu',
    description='End-to-end AI motion planner',
    license='MIT',
    entry_points={
        'console_scripts': [
            'robocar_ai = robocar_ai.robocar_ai:main'
        ],
    },
)
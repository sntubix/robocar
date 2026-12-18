from setuptools import setup

package_name = 'robocar_detector'

setup(
    name=package_name,
    version='0.9.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + "/models", ['models/tfl_m.pt', 'models/tfl_s.pt', 'models/yolo11s.pt']),
        ('share/' + package_name + "/models/tfl_m_openvino_model", ['models/tfl_m_openvino_model/metadata.yaml',
                                                                    'models/tfl_m_openvino_model/tfl_m.bin',
                                                                    'models/tfl_m_openvino_model/tfl_m.xml']),
        ('share/' + package_name + "/models/yolo11s_openvino_model", ['models/yolo11s_openvino_model/metadata.yaml',
                                                                      'models/yolo11s_openvino_model/yolo11s.bin',
                                                                      'models/yolo11s_openvino_model/yolo11s.xml'])
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mehdi Testouri',
    maintainer_email='mehdi.testouri@uni.lu',
    description='YOLO based traffic light detector',
    license='MIT',
    entry_points={
        'console_scripts': [
            'robocar_detector = robocar_detector.detector:main'
        ],
    },
)
from setuptools import find_packages, setup

setup(
    name='student_stack',
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/student_stack']),
        ('share/student_stack', ['package.xml']),
    ],
    install_requires=['setuptools'],
)

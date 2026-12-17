from setuptools import setup

setup(
    name='cf_lab',
    version='0.1.0',
    packages=['cf_lab'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/cf_lab']),
        ('share/cf_lab', ['package.xml']),
    ],
    install_requires=['setuptools'],
    entry_points={
        'console_scripts': [
            'run_stack = cf_lab.run_stack:main',
            'converter = cf_lab.converter:main',
            'mocap_sim = cf_lab.mocap_sim:main',
            'radio_link = cf_lab.radio_link:main',
        ],
    },
)

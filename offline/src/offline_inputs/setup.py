from setuptools import find_packages, setup

setup(
    name='offline_inputs', version='0.1.0', packages=find_packages(),
    data_files=[('share/ament_index/resource_index/packages', ['resource/offline_inputs']),
                ('share/offline_inputs', ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='IndoorSensing development lead', maintainer_email='dev@example.invalid',
    description='Offline reference ingestion and observation-only input boundary',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'run_reference = offline_inputs.reference:main']},
)

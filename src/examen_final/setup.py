from setuptools import setup

package_name = 'examen_final'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        # index de ament
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        # package.xml
        ('share/' + package_name, ['package.xml']),
        # instala el CSV en share/examen_final/resource/
        ('share/' + package_name + '/resource', ['resource/thetastar_1.00m_bspline.csv']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tu_nombre',
    maintainer_email='tu_email@example.com',
    description='…',
    license='…',
    entry_points={
        'console_scripts': [
            'examterminal = examen_final.examterminal:main',
        ],
    },
)


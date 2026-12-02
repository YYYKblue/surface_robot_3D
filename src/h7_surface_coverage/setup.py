from setuptools import setup

name = 'h7_surface_coverage'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'], tests_require=['pytest'], zip_safe=True,
    maintainer='bboss', maintainer_email='bboss@example.com', license='Proprietary',
    description='Map-based boustrophedon coverage for the surface boat',
    entry_points={'console_scripts': ['coverage = h7_surface_coverage.node:main']},
)

from setuptools import setup

name = 'h7_underwater_motion'
setup(name=name, version='0.1.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                  ('share/' + name, ['package.xml', 'README.md', 'FOLLOW_PROTOCOL.md'])],
      install_requires=['setuptools'], tests_require=['pytest'], zip_safe=True)

from setuptools import find_packages, setup
import os  
from glob import glob
from  itertools import chain
import sys
package_name = 'eo_sim'

def generate_data_files():
    data_files = []
    data_dirs = ("launch",'worlds',"models", "yolo","config")
    for path, dirs, files in chain.from_iterable(os.walk(data_dir) for data_dir in data_dirs):
        install_dir = os.path.join( f'share/{package_name}/' + path)    
        list_entry = (install_dir, [os.path.join(path, f) for f in files if not f.startswith('.')])
        data_files.append(list_entry)
    data_files.append(('share/ament_index/resource_index/packages', ['resource/' + package_name]))
    data_files.append(    ('share/' + package_name, ['package.xml']))
    
    
    return data_files

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=generate_data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='omer',
    maintainer_email='omer@todo.todo',
    description='Erciyes otonom 2025 gazebo simulasyon paketi',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
           'control = eo_sim.control:main', 
        ],
    },
)

from setuptools import find_packages, setup
from glob import glob
from pathlib import Path  # 确保在文件顶部导入了 Path
import os

package_name = 'car_pkg'

# 定义一个自动遍历获取所有嵌套文件和目录的优雅函数
def package_files(data_files, directory_path, package_name):
    # 将输入路径转化为 Path 对象
    base_path = Path(directory_path)
    
    # 递归查找该目录下所有的【文件】(忽略文件夹本身)
    # rglob('*') 会深入所有子文件夹
    for p in base_path.rglob('*'):
        if p.is_file():
            # 1. 计算文件所在的源码目录 (例如: urdf/robot/actuator)
            relative_dir = p.parent
            
            # 2. 构建安装后的目标路径 (例如: share/car_pkg/urdf/robot/actuator)
            install_dir = os.path.join('share', package_name, relative_dir)
            
            # 3. 将文件路径转为字符串形式
            file_src = str(p)
            
            # 4. 检查 data_files 中是否已经记录过这个安装目录
            # 如果记录过，直接把文件追加到原有的列表里，避免重复创建元组
            found = False
            for target, files in data_files:
                if target == install_dir:
                    if file_src not in files:
                        files.append(file_src)
                    found = True
                    break
            
            # 如果这个安装目录是第一次遇到，新建一个元组放入
            if not found:
                data_files.append((install_dir, [file_src]))
                
    return data_files
my_data_files =[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.lua')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # 2. 修复核心：精准定位 rviz 文件夹内部的 .rviz 文件，并打包到安装目录的 config/rviz 下
        (os.path.join('share', package_name, 'config', 'rviz'), glob('config/rviz/*.rviz')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'world'), glob('world/*')),      
        (os.path.join('share', package_name, 'params'), glob('params/*')),
    ]
my_data_files = package_files(my_data_files, 'urdf', package_name)



setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=my_data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lee',
    maintainer_email='lee@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "key_control_node = car_pkg.key_control_node:main",
        ],
    },
)
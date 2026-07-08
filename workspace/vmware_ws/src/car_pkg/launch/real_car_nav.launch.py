# navigation
import os
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess,TimerAction,RegisterEventHandler
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition,UnlessCondition
from launch.actions import DeclareLaunchArgument
from launch.event_handlers import OnProcessExit

def generate_launch_description():
    # 获取与拼接默认路径
    # 获取 car_pkg 的安装/share路径
    pkg_share = FindPackageShare(package='car_pkg').find('car_pkg')
    

    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    # rviz_config_dir = os.path.join(nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')

    declare_map_yaml_path = DeclareLaunchArgument(
        name='map',
        default_value=os.path.join(pkg_share, 'maps', 'room.yaml'),
        description='Whether to run in simulation mode (Gazebo)'
    )
    declare_nav2_param_path = DeclareLaunchArgument(
        name='params_file',
        default_value=os.path.join(pkg_share, 'params', 'nav2_params.yaml'),
        description='Whether to run in simulation mode (Gazebo)'
    )

    # use_sim = LaunchConfiguration('use_sim')
    map_config = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')


   
  
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(pkg_share, 'launch', 'real_car_display.launch.py')]), 
        # 正确传递控制滑块关闭和时间同步
        # launch_arguments={            
        #     'joint_use': 'false',
        #     'use_sim_time': 'false',
        # }.items(),
        # condition=UnlessCondition(use_sim)
        )

    nav_node=IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [nav2_bringup_dir, '/launch', '/bringup_launch.py']),
            # 使用 Launch 参数替换原有参数
            launch_arguments={
                'map': map_config,
                'use_sim_time': 'false',
                'params_file': params_file}.items(),
        )
    # rviz_node=Node(
    #     package='rviz2',
    #     executable='rviz2',
    #     name='rviz2',
    #     arguments=['-d', rviz_config_dir],
    #     parameters=[{'use_sim_time': 'false'}],
    #     output='screen')

    return LaunchDescription([
        # declare_use_sim_time,
        declare_map_yaml_path,
        declare_nav2_param_path,
        robot,
        nav_node,
        # rviz_node
    ])


# cd root/ros2/workspace/vmware_ws
# cd root/ros2/workspace/raspberrypi_ws
# . install/setup.bash
# ros2 launch car_pkg car_base.launch.py
# ros2 launch car_pkg real_car_mapping.launch.py

    # rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz
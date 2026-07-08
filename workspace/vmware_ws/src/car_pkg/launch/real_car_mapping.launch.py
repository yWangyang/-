import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess,TimerAction,RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition,UnlessCondition
from launch.actions import DeclareLaunchArgument
from launch.event_handlers import OnProcessExit

def generate_launch_description():
    # 获取 car_pkg 的安装/share路径
    pkg_share = FindPackageShare(package='car_pkg').find('car_pkg')
    

    # 1. 启动机器人模型（包含 urdf、传感器、关节状态发布器等）
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(pkg_share, 'launch', 'real_car_display.launch.py')]), 
        # 正确传递控制滑块关闭和时间同步
        # launch_arguments={            
        #     'joint_use': 'false',
        #     'use_sim_time': 'false',
        # }.items(),
        # condition=UnlessCondition(use_sim)
        )
    #将其放到LaunchDescription中，同时最石雕前面的robot
    
    # 2. 启动 slam_toolbox (在线异步建图)
    #    注意：slam_toolbox 的 launch 文件参数可能需要设置 use_sim_time=true
    slam_toolbox_share = FindPackageShare(package='slam_toolbox').find('slam_toolbox')
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(slam_toolbox_share, 'launch', 'online_async_launch.py')
        ]),
        launch_arguments={'use_sim_time': 'false'}.items()
    )
    
    # 3. rviz2 显示建图过程（最好单独准备一个 mapping.rviz 配置文件）
    rviz_config_path = os.path.join(pkg_share, 'config', 'rviz', 'display_model.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': False}],
        output='screen'
    )
    
    # 4. 键盘控制节点（让机器人在建图时移动）
    # key_control = ExecuteProcess(
    #     cmd=['gnome-terminal', '--', 'ros2', 'run', 'teleop_twist_keyboard', 'teleop_twist_keyboard'],
    #     output='screen',
    #     name='key_control'
    # )

    return LaunchDescription([
        # declare_use_sim,
        robot,
        slam_toolbox,
        #rviz_node
        # delay_slam_and_rviz,
        # wait_for_robot,
        # delay_slam_and_rviz,
    ])

# 使用键盘控制节点遥控小车移动，构建地图
# 建图完成后保存地图：
#cd ~/ros2/workspace/vmware_ws/src/car_pkg/maps
# ros2 run nav2_map_server map_saver_cli -f room
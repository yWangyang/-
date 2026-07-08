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
    rviz_config_dir = os.path.join(nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')

    # 1. 声明参数：是否是仿真环境（默认是 true）
    declare_use_sim_time = DeclareLaunchArgument(
        name='use_sim',
        default_value='true',
        description='Whether to run in simulation mode (Gazebo)'
    )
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

    use_sim = LaunchConfiguration('use_sim')
    map_config = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')


    # 1. 启动机器人模型（包含 urdf、传感器、关节状态发布器等）
    # 仅当 use_sim 这个 launch 参数的值为 False 时，才启动这个节点。
    # robot = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([os.path.join(pkg_share, 'launch', 'car_display.launch.py')]), 
    #     # 正确传递控制滑块关闭和时间同步
    #     launch_arguments={            
    #         'joint_use': 'false',  # if use ros2controller ,don need this parameter
    #         'use_sim_time': 'false',
    #     }.items(),
    #     condition=UnlessCondition(use_sim)
    #     )
    # 2. 启动机器人模型（状态发布器）
    # 无论是仿真还是实体车，都必须开启状态发布器来广播 /tf_static 树和 /robot_description
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(pkg_share, 'launch', 'car_display.launch.py')]), 
        launch_arguments={            
            'joint_use': 'false',  
            'use_sim_time': use_sim, #  这里必须绑定动态的 use_sim 变量，保证时钟同步！
        }.items()
    )
    #将其放到LaunchDescription中，同时最石雕前面的rebot
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(pkg_share, 'launch', 'gazebo.launch.py')]), 
        condition=IfCondition(use_sim)
        )
    
    nav_node=IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [nav2_bringup_dir, '/launch', '/bringup_launch.py']),
            # 使用 Launch 参数替换原有参数
            launch_arguments={
                'map': map_config,
                'use_sim_time': use_sim,
                'params_file': params_file}.items(),
        )
    rviz_node=Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            parameters=[{'use_sim_time': use_sim}],
            output='screen')
    

    # 1. 话题哨兵：尝试获取一次 /joint_states 数据。
    # 只要小车没完全在 Gazebo 里生成完毕并激活控制器，这个命令就会一直等待。
    # 一旦收到数据，该进程立刻成功退出 (exit code 0)。
    wait_for_robot = ExecuteProcess(
        cmd=['ros2', 'topic', 'echo', '/joint_states', '--once'],
        output='log' # 使用 log 避免大量的 echo 文本污染终端屏幕
    )
    
    # 2. 触发器：监听哨兵。当哨兵功成身退时，并发拉起 SLAM 和 Rviz
    delay_nav_and_rviz = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=wait_for_robot,
            on_exit=[nav_node, rviz_node]
        )
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_map_yaml_path,
        declare_nav2_param_path,
        robot,
        gazebo,
        wait_for_robot,
        delay_nav_and_rviz,
    ])
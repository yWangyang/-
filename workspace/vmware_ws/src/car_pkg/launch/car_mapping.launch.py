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
    
    # 1. 声明一个参数：是否是仿真环境（默认是 true）
    declare_use_sim = DeclareLaunchArgument(
        name='use_sim',
        default_value='true',
        description='Whether to run in simulation mode (Gazebo)'
    )
    
    use_sim = LaunchConfiguration('use_sim')

    # 1. 启动机器人模型（包含 urdf、传感器、关节状态发布器等）
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(pkg_share, 'launch', 'car_display.launch.py')]), 
        # 正确传递控制滑块关闭和时间同步
        launch_arguments={            
            'joint_use': 'false',
            'use_sim_time': 'false',
        }.items(),
        condition=UnlessCondition(use_sim)
        )
    #将其放到LaunchDescription中，同时最石雕前面的robot
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(pkg_share, 'launch', 'gazebo.launch.py')]), 
        condition=IfCondition(use_sim)
        )
    
    # 2. 启动 slam_toolbox (在线异步建图)
    #    注意：slam_toolbox 的 launch 文件参数可能需要设置 use_sim_time=true
    slam_toolbox_share = FindPackageShare(package='slam_toolbox').find('slam_toolbox')
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(slam_toolbox_share, 'launch', 'online_async_launch.py')
        ]),
        launch_arguments={'use_sim_time': 'true'}.items()
    )
    
    # 3. rviz2 显示建图过程（最好单独准备一个 mapping.rviz 配置文件）
    rviz_config_path = os.path.join(pkg_share, 'config', 'rviz', 'display_model.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )
    
    # 4. 键盘控制节点（让机器人在建图时移动）
    key_control = ExecuteProcess(
        cmd=['gnome-terminal', '--', 'ros2', 'run', 'teleop_twist_keyboard', 'teleop_twist_keyboard'],
        output='screen',
        name='key_control'
    )
    
    # ==========================================
    # 核心异步处理：创建一个延时动作 (延时 8 秒)
    # ==========================================


    # delay_slam_and_rviz = TimerAction(
    #     period=20.0, # 延时 8 秒，给 Gazebo 留出充足的初始化时间（如果电脑卡，可以设为 10.0）
    #     actions=[slam_toolbox, rviz_node, key_control] # 8 秒后启动 slam_toolbox、rviz_node 和键盘控制
    # )

# 1. 话题哨兵：尝试获取一次 /joint_states 数据。
    # 只要小车没完全在 Gazebo 里生成完毕并激活控制器，这个命令就会一直等待。
    # 一旦收到数据，该进程立刻成功退出 (exit code 0)。
    wait_for_robot = ExecuteProcess(
        cmd=['ros2', 'topic', 'echo', '/joint_states', '--once'],
        output='log' # 使用 log 避免大量的 echo 文本污染终端屏幕
    )
    
    # 2. 触发器：监听哨兵。当哨兵功成身退时，并发拉起 SLAM 和 Rviz
    delay_slam_and_rviz = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=wait_for_robot,
            on_exit=[slam_toolbox, rviz_node,key_control]
        )
    )

    # 可选：如果需要在建图时显示 Gazebo 仿真环境，也可以在这里包含 gazebo launch
    # 但通常 gazebo 单独启动，或者已包含在 car_display 中。
    

    return LaunchDescription([
        declare_use_sim,
        robot,
        gazebo,
        # delay_slam_and_rviz,
        wait_for_robot,
        delay_slam_and_rviz,
    ])

# 使用键盘控制节点遥控小车移动，构建地图
# 建图完成后保存地图：
# ros2 run nav2_map_server map_saver_cli -f ~/vmware_ws/src/car_pkg/maps/map1
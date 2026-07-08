import launch
import launch_ros
import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription,RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit

def generate_launch_description():
    # G获取包的默认的URDF文件路径
    pkg_share = get_package_share_directory('car_pkg')

    rebot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(pkg_share, 'launch', 'car_display.launch.py')]), 
        # 正确传递控制滑块关闭和时间同步
        launch_arguments={            
            'joint_use': 'false',
            'use_sim_time': 'true',
        }.items()
        )

    #包含gazebo.launch.py文件，并传递世界文件路径和verbose参数
    #ros2 launch gazebo_ros gazebo.launch.py world:=/path/to/your/world/file.world verbose:=true
    default_world_path = os.path.join(pkg_share, 'world', 'my_world2.world')
    actions_launch_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ]),
        launch_arguments=[('world', default_world_path), ('verbose', 'true'),('gui', 'true') ]# 强行确保前端启动
    )
    #在Gazebo中生成机器人实体
    #ros2 run gazebo_ros spawn_entity.py (-entity my_robot -file /path/to/your/urdf/file.urdf)
    actions_spawn_entity = launch_ros.actions.Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic','/robot_description','-entity', 'my_robot'],
        output='screen'
    )

    #按理说应该还要启动ros2controllermanager这个节点，但是
    #     <gazebo>
    #     <plugin filename="libgazebo_ros2_control.so" name="gazebo_ros2_control">
    #         <parameters>$(find car_pkg)/config/robot_ros2_controller.yaml</parameters>

                #这个插件会自动加载ros2_control的控制器管理器，并根据yaml文件加载和配置控制器，
                # 所以不需要单独启动ros2controllermanager节点了
    #     </plugin>
    # </gazebo>

 
    action_effort_control=launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
            'robot_effort_controller'],
        output='screen'
    )#这个是力矩控制器，会和差速控制器冲突，所以暂时不启动了，后续可以根据需要再添加

    #改用标准的 spawner 节点去加载和激活控制器（比 ExecuteProcess 命令行更加稳定）
    action_load_joint_state_control = launch_ros.actions.Node(
        package="controller_manager",
        executable="spawner",
        arguments=["robot_joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen"
    )
    
    action_diff_drive_control = launch_ros.actions.Node(
        package="controller_manager",
        executable="spawner",
        arguments=["robot_diff_drive_controller", "--controller-manager", "/controller_manager"],
        output="screen"
    )

    return launch.LaunchDescription([
        rebot,
        actions_launch_gazebo,
        actions_spawn_entity,
        # 事件监听链条：
        # Step 1: 生产实体退出后 -> 挂载 joint_state_broadcaster
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=actions_spawn_entity,
                on_exit=[action_load_joint_state_control]
            )
        ),
        # Step 2: joint_state 挂载成功后 -> 挂载差速控制器
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=action_load_joint_state_control,
                on_exit=[action_diff_drive_control]
            )
        ),
    ])
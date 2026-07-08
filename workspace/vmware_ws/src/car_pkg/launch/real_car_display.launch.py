import launch
import launch_ros
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    package_name = 'car_pkg'

    # 使用 ROS 2 标准的路径拼接 Substitution，避免直接用 os.path.join 拼接延迟求值对象
    urdf_model_path = PathJoinSubstitution([
        FindPackageShare(package_name), 'urdf', 'robot', 'first_robot.urdf.xacro'
    ])

    # 声明参数
    action_declare_arg_mode_path = DeclareLaunchArgument(
        name='model', default_value=urdf_model_path,
        description='URDF 的绝对路径'
    )

    # action_declare_joint_use = DeclareLaunchArgument(
    #     name="joint_use", default_value="false",
    #     description="Start Joint State Publisher joint_use automatically."
    # )

    # action_declare_use_sim_time=DeclareLaunchArgument(
    #     name='use_sim_time', default_value='false',
    #                     description='Use simulation time')
    
    # # 获取参数
    # joint_use = LaunchConfiguration("joint_use")
    # use_sim_time = LaunchConfiguration("use_sim_time")

    # 渲染 Xacro
    robot_description_content = Command([
        'xacro ', LaunchConfiguration('model')
    ])
    robot_description = launch_ros.parameter_descriptions.ParameterValue(
        robot_description_content, value_type=str
    )

    # 创建 robot_state_publisher 节点
    # 功能：读取URDF文件，并发布 /tf 和 /tf_static 变换树，以及 /robot_description 话题
    # 这是Rviz显示机器人模型的基础，将各个link的相对位置关系广播出去
    # 状态发布节点：传入 use_sim_time
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
            'publish_frequency': 30.0  # 👈 核心：强制它以 30Hz 的频率主动广播模型和静态 TF
        }],
    )
    #joint_state_publisher 
    #功能：负责发布非固定关节（如轮子转动）的状态信息到 /joint_states 话题
    #但是因为用了ros2_control调用了joint_state_broadcaster/JointStateBroadcaster这个controller
    #它会自动发布/joint_states话题，所以这个节点就不需要了，如果没有这个节点，Rviz中非固定关节的部件可能会位置显示错误

    # 关节发布节点：传入 use_sim_time 且绑定 joint_use,目前不需要就注释了
    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
    )
    # 将所有声明和节点安全地放入 LaunchDescription
    return launch.LaunchDescription([
        action_declare_arg_mode_path,
        # action_declare_joint_use,
        # action_declare_use_sim_time,
        robot_state_publisher_node,
        joint_state_publisher_node
    ])
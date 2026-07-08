# lidar_launch.py (替换后)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # ---------- RPLIDAR 参数 ----------
    channel_type  = LaunchConfiguration('channel_type', default='serial')
    serial_port   = LaunchConfiguration('serial_port', default='/dev/laser_scan')#我推荐改为/dev/laser_scan❗❗❗❗❗
    serial_baudrate = LaunchConfiguration('serial_baudrate', default='460800')#忘记了是1000000还是460800❗❗❗❗❗
    frame_id      = LaunchConfiguration('frame_id', default='laser_link')   # 与原 'laser_link' 保持一致
    inverted      = LaunchConfiguration('inverted', default='false')
    angle_compensate = LaunchConfiguration('angle_compensate', default='true')
    scan_mode     = LaunchConfiguration('scan_mode', default='Standard')
    topic_name    = LaunchConfiguration('topic_name', default='scan')  # 保持发布到 /scan

    # ---------- 点云转换参数 ----------
    # 转换节点订阅 /scan，发布到 /point_cloud，目标坐标系可自定义
    # cloud_frame_id = LaunchConfiguration('cloud_frame_id', default='base_pcloud')

    # ---------- RPLIDAR 驱动节点 ----------
    rplidar_node = Node(
        package='cspc_lidar',
        executable='rplidar_node',
        name='rplidar_node',
        parameters=[{
            'channel_type': channel_type,
            'serial_port': serial_port,
            'serial_baudrate': serial_baudrate,
            'frame_id': frame_id,
            'inverted': inverted,
            'angle_compensate': angle_compensate,
            'scan_mode': scan_mode,
            # 'topic_name': topic_name,
        }],
        output='screen'
    )

    rviz_config_dir = os.path.join(
        get_package_share_directory('cspc_lidar'),
        'rviz',
        'rplidar_ros.rviz')
    #去rplidar_ros_chaged包下的rviz文件夹找配置文件rplidar_ros.rviz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir],
        output='screen')    
    # point_cloud好像没有用到这个话题，暂时先别管了
    # ---------- 点云转换节点（将 LaserScan -> PointCloud2）----------
    # 这里可以使用你原来的 Scan_to_PointCloud 逻辑做成一个独立节点
    # scan_to_pc_node = Node(
    #     package='your_utils',          # 需要你自己写一个包，或使用现成的
    #     executable='scan_to_pointcloud',
    #     name='scan_to_pointcloud',
    #     parameters=[{
    #         'cloud_frame_id': cloud_frame_id,
    #         'input_topic': 'scan',
    #         'output_topic': 'point_cloud',
    #     }],
    #     remappings=[  # 明确话题映射
    #         ('scan', 'scan'),
    #         ('point_cloud', 'point_cloud')
    #     ],
    #     output='screen'
    # )

    return LaunchDescription([
        # 声明参数
        DeclareLaunchArgument('channel_type', default_value=channel_type),
        DeclareLaunchArgument('serial_port', default_value=serial_port),
        DeclareLaunchArgument('serial_baudrate', default_value=serial_baudrate),
        DeclareLaunchArgument('frame_id', default_value=frame_id),
        DeclareLaunchArgument('inverted', default_value=inverted),
        DeclareLaunchArgument('angle_compensate', default_value=angle_compensate),
        DeclareLaunchArgument('scan_mode', default_value=scan_mode),
        DeclareLaunchArgument('topic_name', default_value=topic_name),
        # DeclareLaunchArgument('cloud_frame_id', default_value=cloud_frame_id),

        rplidar_node,
        # scan_to_pc_node,
        rviz_node
    ])
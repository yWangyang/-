/*
 *  SLLIDAR ROS2 CLIENT
 *
 *  Copyright (c) 2009 - 2014 RoboPeak Team
 *  http://www.robopeak.com
 *  Copyright (c) 2014 - 2022 Shanghai Slamtec Co., Ltd.
 *  http://www.slamtec.com
 *
 */

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp" // 包含标准激光雷达消息格式定义
#include <math.h>

// 宏定义：弧度转角度工具，方便在终端查看直观的数值
#define RAD2DEG(x) ((x)*180./M_PI)

/**
 * 【回调函数】
 * 每当“scan”话题有新数据到达时，ROS 2 运行时会自动调用此函数
 * @param scan 指向接收到的 LaserScan 消息的共享指针
 */
static void scanCb(sensor_msgs::msg::LaserScan::SharedPtr scan) {
  // 根据扫描总时长和单点采样间隔，计算这一帧数据包含多少个采样点
  int count = scan->scan_time / scan->time_increment;
  
  // 打印当前帧的基础信息：坐标系 ID 和采样点总数
  printf("[SLLIDAR INFO]: I heard a laser scan %s[%d]:\n", scan->header.frame_id.c_str(), count);
  
  // 打印当前扫描的角度范围（起始角和终止角），将弧度转换为度数
  printf("[SLLIDAR INFO]: angle_range : [%f, %f]\n", RAD2DEG(scan->angle_min),
         RAD2DEG(scan->angle_max));

  // 遍历这一帧中的每一个采样点
  for (int i = 0; i < count; i++) {
    // 根据起始角度和索引增量，计算当前点的绝对角度（角度制）
    float degree = RAD2DEG(scan->angle_min + scan->angle_increment * i);
    
    // 打印每个采样点对应的：角度 - 距离 (单位：米)
    // 注意：如果该点是盲区或无效点，scan->ranges[i] 可能是 inf 或 0.0
    printf("[SLLIDAR INFO]: angle-distance : [%f, %f]\n", degree, scan->ranges[i]);
  }
}

int main(int argc, char **argv) {
  // 1. 初始化 ROS 2 客户端库
  rclcpp::init(argc, argv);

  // 2. 创建一个名为 "sllidar_client" 的节点实例
  auto node = rclcpp::Node::make_shared("sllidar_client");

  // 3. 创建订阅者
  // 订阅名为 "scan" 的话题
  // 使用 SensorDataQoS (可靠性较低但实时性高的传感器专用质量服务配置)
  // 指定回调函数为 scanCb
  auto lidar_info_sub = node->create_subscription<sensor_msgs::msg::LaserScan>(
                        "scan", rclcpp::SensorDataQoS(), scanCb);

  // 4. 进入循环处理模式：保持程序运行，持续监听并处理回调
  rclcpp::spin(node);

  // 5. 收到退出信号（Ctrl+C）后，关闭 ROS 2 资源
  rclcpp::shutdown();

  return 0;
}

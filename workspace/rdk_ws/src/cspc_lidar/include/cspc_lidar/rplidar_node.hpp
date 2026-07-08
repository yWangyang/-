/*
 *  RPLIDAR ROS NODE
 *
 *  Copyright (c) 2019 Hunter L. Allen
 */
/*
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */
// 文件总体用途
// include/rplidar_node.hpp 定义了一个面向 ROS2 的 RPLIDAR 节点的接口。它是节点类的头文件，声明了 rplidar_ros::rplidar_node 类（派生自 rclcpp::Node），以及与雷达采集/发布、启动/停止服务和扫描模式配置相关的公私有方法和成员变量。实现应在对应的 .cpp 文件中（即实现节点行为、驱动交互和消息发布）。

// 主要内容概览
// 顶部别名与工具函数
// deg_2_rad(double)：角度转弧度的小函数。
// getAngle(const rplidar_response_measurement_node_hq_t&)：从驱动数据结构取角度（与 SDK 固定点表示相关）。
// 类 rplidar_ros::rplidar_node
// 公有方法
// 构造/析构：rplidar_node(const rclcpp::NodeOptions&) / ~rplidar_node()
// publish_scan(const double scan_time, ResponseNodeArray nodes, size_t node_count)：把驱动原始点转换并发布为 sensor_msgs::msg::LaserScan
// 服务回调：stop_motor(...)，start_motor(...)
// 私有方法（节点内部逻辑）
// getRPLIDARDeviceInfo()：查询并打印设备信息
// checkRPLIDARHealth()：检查设备健康状态
// set_scan_mode()：配置/启动扫描模式
// publish_loop()：（若实现）周期性发布或处理循环
// start() / stop()：启动/停止扫描电机与驱动
// 成员变量（重要的）
// 参数：channel_type_, serial_port_, serial_baudrate_, frame_id_, inverted_, angle_compensate_, flip_x_axis_, scan_mode_, auto_standby_ 等
// 发布者：m_publisher
// 服务：m_stop_motor_service, m_start_motor_service
// SDK 驱动指针：RPlidarDriver * m_drv
// 计数 / 限制：m_scan_count, max_distance, angle_min/angle_max, min_distance
// 计时器：m_timer（用于周期性任务）
// 如何使用（高层）
// 在包的实现中包含头文件并链接对应实现：#include "rplidar_node.hpp"，构造 std::make_shared<rplidar_ros::rplidar_node>(...) 并让 ROS2 spin 或调用其循环函数。
// 通过 ROS2 参数（launch 或命令行）配置串口/网络地址、波特率、frame_id、是否翻转/补偿等。
// 运行后节点会向参数 topic_name（默认通常是 scan）发布 sensor_msgs/msg/LaserScan，并提供 start_motor / stop_motor 两个服务用于控制电机。
#ifndef RPLIDAR_NODE_HPP_
#define RPLIDAR_NODE_HPP_

#include <rclcpp/clock.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/time_source.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/empty.hpp>

#include <rplidar.h>
#include <visibility.h>

#include <chrono>

#ifndef _countof
#define _countof(_Array) (int)(sizeof(_Array) / sizeof(_Array[0]))
#endif

#define M_PI 3.1415926535897932384626433832795

namespace
{
using LaserScan = sensor_msgs::msg::LaserScan;
using LaserScanPub = rclcpp::Publisher<LaserScan>::SharedPtr;
using StartMotorService = rclcpp::Service<std_srvs::srv::Empty>::SharedPtr;
using StopMotorService = rclcpp::Service<std_srvs::srv::Empty>::SharedPtr;
using RPlidarDriver = rp::standalone::rplidar::RPlidarDriver;
using RplidarScanMode = rp::standalone::rplidar::RplidarScanMode;
using Clock = rclcpp::Clock::SharedPtr;
using ResponseNodeArray = std::unique_ptr<rplidar_response_measurement_node_hq_t[]>;
using EmptyRequest = std::shared_ptr<std_srvs::srv::Empty::Request>;
using EmptyResponse = std::shared_ptr<std_srvs::srv::Empty::Response>;
using Timer = rclcpp::TimerBase::SharedPtr;
using namespace std::chrono_literals;
}

namespace rplidar_ros
{

constexpr double deg_2_rad(double x)
{
  return x * M_PI / 180.0;
}

static float getAngle(const rplidar_response_measurement_node_hq_t & node)
{
  return node.angle_z_q14 * 90.f / 16384.f;
}

class RPLIDAR_ROS_PUBLIC rplidar_node : public rclcpp::Node
{
public:
  explicit rplidar_node(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  virtual ~rplidar_node();

  void publish_scan(const double scan_time, ResponseNodeArray nodes, size_t node_count);

  /* service callbacks */
  void stop_motor(const EmptyRequest req, EmptyResponse res);
  void start_motor(const EmptyRequest req, EmptyResponse res);

private:
  bool getRPLIDARDeviceInfo() const;
  bool checkRPLIDARHealth() const;
  bool set_scan_mode();
  void publish_loop();
  void start();
  void stop();

  /* parameters */
  std::string channel_type_;
  std::string tcp_ip_;
  std::string serial_port_;
  std::string topic_name_;
  int tcp_port_;
  int serial_baudrate_;
  std::string frame_id_;
  bool inverted_;
  bool angle_compensate_;
  bool flip_x_axis_;
  int m_angle_compensate_multiple;
  std::string scan_mode_;
  bool auto_standby_;
  /* Publisher */
  LaserScanPub m_publisher;
  /* Services */
  StopMotorService m_stop_motor_service;
  StartMotorService m_start_motor_service;
  /* SDK Pointer */
  RPlidarDriver * m_drv = nullptr;
  /* Timer */
  Timer m_timer;
  /* Scan Times */
  size_t m_scan_count = 0;
  double max_distance = 8.0f;
  double angle_min = deg_2_rad(0);
  double angle_max = deg_2_rad(359);
  const float min_distance = 0.15f;
  /* State */
  bool m_running = false;
};

}  // namespace rplidar_ros

#endif  // RPLIDAR_NODE_HPP_

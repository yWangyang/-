/*
 *  RPLIDAR ROS2 NODE
 *
 *  Copyright (c) 2009 - 2014 RoboPeak Team
 *  http://www.robopeak.com
 *  Copyright (c) 2014 - 2022 Shanghai Slamtec Co., Ltd.
 *  http://www.slamtec.com
 *
 * 
 * RPLIDAR 硬件
   ↓（SDK：sl_lidar）
ILidarDriver
   ↓（你的封装）
RPlidarNode
   ↓
sensor_msgs/LaserScan
   ↓
ROS2 生态（导航 / 建图）
核心职责只有三件事：

连接雷达
读取原始点数据
转成 LaserScan 发布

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

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/empty.hpp>
#include "sl_lidar.h"// 思岚官方 C++ SDK
#include "math.h"

#include <signal.h>
// 宏定义：安全地获取数组元素个数
#ifndef _countof
#define _countof(_Array) (int)(sizeof(_Array) / sizeof(_Array[0]))
#endif
// 角度转弧度工具
#define DEG2RAD(x) ((x)*M_PI/180.)

#define ROS2VERSION "1.0.1"

enum {
    LIDAR_A_SERIES_MINUM_MAJOR_ID   = 0,
    LIDAR_S_SERIES_MINUM_MAJOR_ID   = 5,
    LIDAR_T_SERIES_MINUM_MAJOR_ID   = 8,
};

using namespace sl;

bool need_exit = false;// 全局变量，用于响应 Ctrl+C 优雅退出

class RPlidarNode : public rclcpp::Node
{
  public:
    RPlidarNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
    : Node("rplidar_node", options)
    {

      
    }

  private:    
    /**
     * init_param - 初始化节点参数并从参数服务器读取当前值
     *
     * 作用：声明并读取一组用于配置 RPLIDAR 节点的 ROS2 参数（例如串口/网络配置、帧名、扫描频率、
     *       是否翻转数据等）。函数内部使用 declare_parameter() 声明默认值，随后调用
     *       get_parameter_or()/get_parameter_or<T>() 获取运行时参数（若用户通过 launch/命令行覆盖，则取覆盖值）。
     *
     * 注意事项：
     *  - 该函数不做参数有效性检查（例如串口路径或波特率是否合法），仅负责读取和保存到成员变量。
     *  - 对于 UDP 类型的 channel，会将默认 scan_frequency 设置为 20Hz；其他类型默认 10Hz。
     */
    // | 类型   | 参数                     | 作用     |
    // | ---- | ---------------------- | ------ |
    // | 通信   | serial / tcp / udp     | 决定驱动通道 |
    // | 硬件   | baudrate / ip          | 连接雷达   |
    // | 坐标   | frame_id               | TF 坐标系 |
    // | 数据处理 | inverted / flip_x_axis | 坐标变换   |
    // | 算法   | angle_compensate       | 插值补点   |
    // | 控制   | auto_standby           | 自动启停   |

    void init_param()
    {
        this->declare_parameter<std::string>("channel_type","serial");
        this->declare_parameter<std::string>("tcp_ip", "192.168.0.7");
        this->declare_parameter<int>("tcp_port", 20108);
        this->declare_parameter<std::string>("udp_ip","192.168.11.2");
        this->declare_parameter<int>("udp_port",8089);  
        this->declare_parameter<std::string>("serial_port", "/dev/laser_scan");//我推荐改为❗❗❗❗❗
        this->declare_parameter<int>("serial_baudrate",460800);//忘记了是1000000还是460800❗❗❗❗❗

        this->declare_parameter<std::string>("frame_id","laser_frame");
        this->declare_parameter<bool>("inverted", false);           //坐标变换
        this->declare_parameter<bool>("flip_x_axis", false);  

        this->declare_parameter<bool>("angle_compensate", false);  // 插值补点
        this->declare_parameter<bool>("auto_standby", false);   //自动启停

        this->declare_parameter<std::string>("topic_name",std::string("scan"));
        this->declare_parameter<std::string>("scan_mode",std::string());
        this->declare_parameter<float>("scan_frequency",10);
        


        this->get_parameter_or<std::string>("channel_type", channel_type, "serial");
        this->get_parameter_or<std::string>("tcp_ip", tcp_ip, "192.168.0.7"); 
        this->get_parameter_or<int>("tcp_port", tcp_port, 20108);
        this->get_parameter_or<std::string>("udp_ip", udp_ip, "192.168.11.2"); 
        this->get_parameter_or<int>("udp_port", udp_port, 8089);
        this->get_parameter_or<std::string>("serial_port", serial_port, "/dev/ttyUSB0"); //我推荐改为/dev/laser_scan❗❗❗❗❗
        this->get_parameter_or<int>("serial_baudrate", serial_baudrate, 1000000/*256000*/);//ros run for A1 A2, change to 256000 if A3
        this->get_parameter_or<std::string>("frame_id", frame_id, "laser_frame");
        this->get_parameter_or<bool>("inverted", inverted, false);
        this->get_parameter_or<bool>("angle_compensate", angle_compensate, false);
        this->get_parameter_or<bool>("flip_x_axis", flip_x_axis, false);
        this->get_parameter_or<bool>("auto_standby", auto_standby, false);
        this->get_parameter_or<std::string>("topic_name", topic_name, "scan");
        this->get_parameter_or<std::string>("scan_mode", scan_mode, std::string());
        if(channel_type == "udp")
            this->get_parameter_or<float>("scan_frequency", scan_frequency, 20.0);
        else
            this->get_parameter_or<float>("scan_frequency", scan_frequency, 10.0);
    } // UDP 默认更高频（网络设备）

    /**
     * getRPLIDARDeviceInfo - 从驱动获取设备信息并在日志中打印
     * @param drv: 已连接的 ILidarDriver 指针
     * @return 成功返回 true，失败返回 false
     *
     * 作用：调用底层驱动的 getDeviceInfo() 接口获取序列号、固件版本和硬件版本等信息。若驱动返回超时或其他错误，
     *       函数会记录错误日志并返回 false。成功时会把设备序列号转换为十六进制字符串并打印到日志。
     *
     * 注意：该函数仅做信息查询，不会修改驱动或设备的运行状态。
     */
    bool getRPLIDARDeviceInfo(ILidarDriver * drv)
    {
        sl_result     op_result;
        sl_lidar_response_device_info_t devinfo;

        op_result = drv->getDeviceInfo(devinfo);
        if (SL_IS_FAIL(op_result)) {
            if (op_result == SL_RESULT_OPERATION_TIMEOUT) {
                RCLCPP_ERROR(this->get_logger(),"Error, operation time out. SL_RESULT_OPERATION_TIMEOUT! ");
            } else {
                RCLCPP_ERROR(this->get_logger(),"Error, unexpected error, code: %x",op_result);
            }
            return false;
        }

        // print out the device serial number, firmware and hardware version number..
        char sn_str[37] = {'\0'}; 
        for (int pos = 0; pos < 16 ;++pos) {
            sprintf(sn_str + (pos * 2),"%02X", devinfo.serialnum[pos]);
        }
        RCLCPP_INFO(this->get_logger(),"RPLidar S/N: %s",sn_str);
        RCLCPP_INFO(this->get_logger(),"Firmware Ver: %d.%02d",devinfo.firmware_version>>8, devinfo.firmware_version & 0xFF);
        RCLCPP_INFO(this->get_logger(),"Hardware Rev: %d",(int)devinfo.hardware_version);
        return true;
    }

    /**
     * checkRPLIDARHealth - 查询并检查雷达健康状态
     * @param drv: 已连接的 ILidarDriver 指针
     * @return 若状态为 OK 或 WARNING 返回 true，否则返回 false
     *
     * 作用：从驱动调用 getHealth() 获取设备健康状态（OK/WARNING/ERROR）。
     *       对于 ERROR 或无法获取状态，将记录错误日志并返回 false，提示上层重启设备或人工干预。
     */
    bool checkRPLIDARHealth(ILidarDriver * drv)
    {
        sl_result     op_result;
        sl_lidar_response_device_health_t healthinfo;
        op_result = drv->getHealth(healthinfo);
        if (SL_IS_OK(op_result)) { 
            RCLCPP_INFO(this->get_logger(),"RPLidar health status : %d", healthinfo.status);
            switch (healthinfo.status) {
                case SL_LIDAR_STATUS_OK:
                    RCLCPP_INFO(this->get_logger(),"RPLidar health status : OK.");
                    return true;
                case SL_LIDAR_STATUS_WARNING:
                    RCLCPP_INFO(this->get_logger(),"RPLidar health status : Warning.");
                    return true;
                case SL_LIDAR_STATUS_ERROR:
                    RCLCPP_ERROR(this->get_logger(),"Error, RPLidar internal error detected. Please reboot the device to retry.");
                    return false;
                default:
                    RCLCPP_ERROR(this->get_logger(),"Error, Unknown internal error detected. Please reboot the device to retry.");
                    return false;
            }
        } else {
            RCLCPP_ERROR(this->get_logger(),"Error, cannot retrieve RPLidar health code: %x", op_result);
            return false;
        }
    }

    /**
     * stop_motor - ROS 服务处理回调：停止电机并停止扫描
     * @param req: 服务请求（std_srvs/Empty，无内容）
     * @param res: 服务响应（std_srvs/Empty，无内容）
     * @return 成功返回 true，若处于 auto_standby 模式则返回 false（不执行停止）
     *
     * 作用：当非自动待机（auto_standby=false）时，调用 stop() 停止驱动扫描并将电机速度设为 0（在 stop() 中完成）。
     * 注意服务是同步的，处理尽量快速完成。
     */
    bool stop_motor(const std::shared_ptr<std_srvs::srv::Empty::Request> req,
                    std::shared_ptr<std_srvs::srv::Empty::Response> res)
    {
        (void)req;
        (void)res;

        if (auto_standby) {
            RCLCPP_INFO(
                this->get_logger(),
                "Ingnoring stop_motor request because rplidar_node is in 'auto standby' mode");
            return false;
        }

        RCLCPP_DEBUG(this->get_logger(), "Call to '%s'", __FUNCTION__);
        
        //RCLCPP_DEBUG(this->get_logger(),"Stop motor");
        this->stop();
        //drv->setMotorSpeed(0);
        return true;
    }

    /**
     * start_motor - ROS 服务处理回调：启动电机并开始扫描
     * @param req: 服务请求（std_srvs/Empty，无内容）
     * @param res: 服务响应（std_srvs/Empty，无内容）
     * @return 成功返回 true，若处于 auto_standby 模式则返回 false（不执行启动）
     *
     * 作用：调用 start()，该函数会设置电机并启动扫描模式（若 start() 内部失败，会返回 false）。
     */ 
    bool start_motor(const std::shared_ptr<std_srvs::srv::Empty::Request> req,
                    std::shared_ptr<std_srvs::srv::Empty::Response> res)
    {
        (void)req;
        (void)res;

        if (auto_standby) {
            RCLCPP_INFO(
                this->get_logger(),
                "Ingnoring start_motor request because rplidar_node is in 'auto standby' mode");
            return false;
        }
        RCLCPP_DEBUG(this->get_logger(), "Call to '%s'", __FUNCTION__);
        return this->start();

#if 0
        if(!drv)
           return false;
        if(drv->isConnected())
        {
            RCLCPP_DEBUG(this->get_logger(),"Start motor");
            sl_result ans=drv->setMotorSpeed();
            if (SL_IS_FAIL(ans)) {
                RCLCPP_WARN(this->get_logger(), "Failed to start motor: %08x", ans);
                return false;
            }
        
            ans=drv->startScan(0,1);
            if (SL_IS_FAIL(ans)) {
                RCLCPP_WARN(this->get_logger(), "Failed to start scan: %08x", ans);
            }
        } else {
            RCLCPP_INFO(this->get_logger(),"lost connection");
            return false;
        }

        return true;
#endif

    }

    static float getAngle(const sl_lidar_response_measurement_node_hq_t& node)
    {
        return node.angle_z_q14 * 90.f / 16384.f;
    }

    /**
     * getAngle - 从单个驱动节点记录中计算角度（单位：度）
     * @param node: 单个采样点（sl_lidar_response_measurement_node_hq_t）
     * @return 返回角度值（度），驱动输出的 angle_z_q14 是固定点表示，
     *         通过乘以 90 / 16384 得到实际角度（0-360）。
     *
     * 说明：在驱动 SDK 中 angle_z_q14 使用 Q14 固定点格式存储角度，这里按官方 SDK 的换算方式返回角度值。
     */



    /**
     * publish_scan - 将驱动原始采样点转换为 ROS2 LaserScan 并发布
     *  雷达原始数据 → ROS标准 LaserScan”
     * 参数说明：
     *  - pub: 激活的 LaserScan 发布者
     *  - nodes: 驱动返回的采样点数组，元素为 sl_lidar_response_measurement_node_hq_t
     *  - node_count: nodes 中的有效元素数量
     *  - start: 本次扫描的起始时间（用于消息 header.stamp）
     *  - scan_time: 本次扫描耗时（秒），用于计算 time_increment
     *  - inverted: 参数配置是否要求反向角度（影响最终角度排序）
     *  - flip_X_axis: 是否沿 X 轴镜像（把数组前后半段互换）
     *  - angle_min / angle_max: 本次有效扫描区间角度（弧度）
     *  - max_distance: 最大有效测距（用于 range_max）
     *  - frame_id: 消息使用的坐标系名
     *
     * 关键逻辑与注意点：
     *  1. 驱动返回的数据可能是升序或降序角度，通过比较 angle_max 与 angle_min 判断并映射到 ROS 的角度定义：
     *     使用 M_PI - angle 的方式转换为 ROS 坐标系的 angle_min/angle_max。
     *  2. angle_increment 和 time_increment 基于 node_count 计算，公式为 (angle_max-angle_min)/(node_count-1)。
     *     若 node_count<=1 会导致除以 0（调用方通常保证 node_count 大于 1）。
     *  3. reverse_data 标志综合 inverted 与驱动返回的 reversed 决定是否将数据倒序写入 ranges[]。
     *  4. flip_X_axis 将索引按扫描中点做前后对换实现 X 轴镜像。
     *  5. 驱动的 dist_mm_q2 使用 quarter-millimeter 单位（单位为 0.25 mm），因此转换为米时使用：
     *       meters = dist_mm_q2 / 4.0f / 1000
     *  6. 对于 read_value==0 表示无回波或无效点，使用 +inf 表示（符合 ROS LaserScan 约定）。
     *  7. intensity 使用 quality 的高位信息（右移 2 位），并写到对应的 apply_index。
     *
     * 性能与健壮性建议：
     *  - 若安全性要求高，应在函数开头检查 node_count>1 并在不满足时跳过发布或设置默认字段，避免除以 0。
     *  - quality 的处理较简单，如需标准化或曝光补偿，可额外添加参数控制。
     */
    void publish_scan(rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr& pub,
                  sl_lidar_response_measurement_node_hq_t *nodes,
                  size_t node_count, rclcpp::Time start,
                  double scan_time, bool inverted, bool flip_X_axis,
                  float angle_min, float angle_max,
                  float max_distance,
                  std::string frame_id)
    {
        static int scan_count = 0;
        auto scan_msg = std::make_shared<sensor_msgs::msg::LaserScan>();

        scan_msg->header.stamp = start;
        scan_msg->header.frame_id = frame_id;
        scan_count++;

        bool reversed = (angle_max > angle_min);
        if ( reversed ) {
            scan_msg->angle_min =  M_PI - angle_max;
            scan_msg->angle_max =  M_PI - angle_min;
        } else {
            scan_msg->angle_min =  M_PI - angle_min;
            scan_msg->angle_max =  M_PI - angle_max;
        }
        scan_msg->angle_increment = (scan_msg->angle_max - scan_msg->angle_min) / (double)(node_count-1);

        scan_msg->scan_time = scan_time;
        scan_msg->time_increment = scan_time / (double)(node_count-1);
        scan_msg->range_min = 0.15;
        scan_msg->range_max = max_distance;//8.0;

        scan_msg->intensities.resize(node_count);
        scan_msg->ranges.resize(node_count);
        bool reverse_data = (!inverted && reversed) || (inverted && !reversed);

        size_t scan_midpoint = node_count / 2;
        for (size_t i = 0; i < node_count; i++) {
            float read_value = (float)nodes[i].dist_mm_q2 / 4.0f / 1000;
            size_t apply_index = i;
            if (reverse_data) {
                apply_index = node_count - 1 - i;
            }
            if (flip_X_axis) {
                if (apply_index >= scan_midpoint)
                    apply_index = apply_index - scan_midpoint;
                else
                    apply_index = apply_index + scan_midpoint;
            }

            if (read_value == 0.0)
                scan_msg->ranges[apply_index] = std::numeric_limits<float>::infinity();
            else
                scan_msg->ranges[apply_index] = read_value;
            scan_msg->intensities[apply_index] = (float)(nodes[apply_index].quality >> 2);
        }

        pub->publish(*scan_msg);
    }

    /**
     * set_scan_mode - 配置并启动合适的扫描模式
     * @return 若成功配置并启动扫描模式返回 true，否则返回 false
     *
     * 作用：根据 node 的 scan_mode 参数（若为空则使用驱动默认）调用 startScan 或 startScanExpress，
     *       并计算 angle_compensate_multiple（用于角度补偿时的插值倍数）以及 max_distance。
     *
     * 注意：如果指定的 scan_mode 在设备不支持的模式列表中，会打印支持的模式并返回失败。
     */
    bool set_scan_mode() {
        sl_result     op_result;
        LidarScanMode current_scan_mode;
        if (scan_mode.empty()) {
            op_result = drv->startScan(false /* not force scan */, true /* use typical scan mode */, 0, &current_scan_mode);
        }
        else {
            std::vector<LidarScanMode> allSupportedScanModes;
            op_result = drv->getAllSupportedScanModes(allSupportedScanModes);

            if (SL_IS_OK(op_result)) {
                sl_u16 selectedScanMode = sl_u16(-1);
                for (std::vector<LidarScanMode>::iterator iter = allSupportedScanModes.begin(); iter != allSupportedScanModes.end(); iter++) {
                    if (iter->scan_mode == scan_mode) {
                        selectedScanMode = iter->id;
                        break;
                    }
                }

                if (selectedScanMode == sl_u16(-1)) {
                    RCLCPP_ERROR(this->get_logger(), "scan mode `%s' is not supported by lidar, supported modes:", scan_mode.c_str());
                    for (std::vector<LidarScanMode>::iterator iter = allSupportedScanModes.begin(); iter != allSupportedScanModes.end(); iter++) {
                        RCLCPP_ERROR(this->get_logger(), "\t%s: max_distance: %.1f m, Point number: %.1fK", iter->scan_mode,
                            iter->max_distance, (1000 / iter->us_per_sample));
                    }
                    op_result = SL_RESULT_OPERATION_FAIL;
                }
                else {
                    op_result = drv->startScanExpress(false /* not force scan */, selectedScanMode, 0, &current_scan_mode);
                }
            }
        }

        if (SL_IS_OK(op_result))
        {
            //default frequent is 10 hz (by motor pwm value),  current_scan_mode.us_per_sample is the number of scan point per us
            int points_per_circle = (int)(1000 * 1000 / current_scan_mode.us_per_sample / scan_frequency);
            angle_compensate_multiple = points_per_circle / 360.0 + 1;
            if (angle_compensate_multiple < 1)
                angle_compensate_multiple = 1.0;
            max_distance = (float)current_scan_mode.max_distance;
            RCLCPP_INFO(this->get_logger(), "current scan mode: %s, sample rate: %d Khz, max_distance: %.1f m, scan frequency:%.1f Hz, ",
                current_scan_mode.scan_mode, (int)(1000 / current_scan_mode.us_per_sample + 0.5), max_distance, scan_frequency);
            return true;
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Can not start scan: %08x!", op_result);
            return false;
        }
    }
    /**
     * start - 启动电机并设置扫描模式
     * @return 成功启动返回 true，失败返回 false
     *
     * 作用：调用驱动的 setMotorSpeed() 并调用 set_scan_mode() 启动扫描。
     *       若 set_scan_mode() 失败，会调用 stop() 清理并返回 false。
     */
    bool start()
    {
        if (nullptr == drv) {
            return false;
        }

        RCLCPP_INFO(this->get_logger(), "Start");
        drv->setMotorSpeed();
        if (!set_scan_mode()) {
            this->stop();
            RCLCPP_ERROR(this->get_logger(), "Failed to set scan mode");
            return false;
        }
        is_scanning = true;
        return true;
    }

    /**
     * stop - 停止扫描并停止电机
     *
     * 作用：调用驱动的 stop() 停止数据采集，并将电机速度设为 0（setMotorSpeed(0)），
     *       更新 is_scanning 状态为 false。该函数无返回值。
     */
    void stop()
    {
        if (nullptr == drv) {
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Stop");
        drv->stop();
        drv->setMotorSpeed(0);
        is_scanning = false;
    }

public:    
    /**
     * work_loop - 节点主循环，负责连接驱动、启动扫描并在循环中抓取数据发布为 ROS LaserScan
     * @return 返回 0 表示正常退出，非 0 表示发生错误导致提前退出
     *
     * 主要步骤：
     *  1. 初始化参数（init_param）并构造驱动
     *  2. 连接并校验设备信息与健康状态
     *  3. 根据设备特性设置电机速度（A 系列使用固定 PWM，T 系列通过频率调节）
     *  4. 创建扫描发布者与启动/停止服务
     *  5. 在循环中调用 drv->grabScanDataHq 获取原始点云数据，处理并调用 publish_scan 发布
     *  6. 响应 auto_standby 模式（根据订阅者数量启动/停止扫描）并调用 rclcpp::spin_some 处理服务/参数更新
     *
     * 错误处理：若驱动构造/连接/校验失败，会释放资源并返回错误码 (-1)。
     */
int work_loop()
    {        
        // 1. 初始化 ROS 2 节点参数，从参数服务器（或 launch 文件）读取串口号、波特率、坐标系等配置
        init_param();
        
        // 获取当前思岚 SDK 的主版本、次版本和补丁版本号
        int ver_major = SL_LIDAR_SDK_VERSION_MAJOR;
        int ver_minor = SL_LIDAR_SDK_VERSION_MINOR;
        int ver_patch = SL_LIDAR_SDK_VERSION_PATCH;
        // 打印正在运行的 ROS 2 驱动包和底层 C++ SDK 的版本信息，方便排障
        RCLCPP_INFO(this->get_logger(),"RPLidar running on ROS2 package rplidar_ros. RPLIDAR SDK Version:%d.%d.%d",ver_major,ver_minor,ver_patch);
    
        sl_result  op_result; // 用于接收所有底层 SDK 函数调用的返回值（成功、超时、失败等）
        
        // 2. 实例化雷达驱动的核心底层对象
        drv = *createLidarDriver();
        if (nullptr == drv) {
            /* 如果驱动对象创建失败（通常是内存不足或系统异常），直接报错并退出 */
            RCLCPP_ERROR(this->get_logger(), "Failed to construct driver");
            return -1;
        }
        
        // 3. 配置通信通道 (IChannel 是思岚 SDK 的通信接口基类)
        IChannel* _channel;
        if(channel_type == "tcp"){
            // 如果参数指定为 TCP，则创建网络套接字通道（常用于带以太网接口的雷达）
            _channel = *createTcpChannel(tcp_ip, tcp_port);
        }
        else if(channel_type == "udp"){
            // 如果指定为 UDP，创建 UDP 通道
            _channel = *createUdpChannel(udp_ip, udp_port);
        }
        else{
            // 默认情况，也是最常用的情况：创建串口通信通道（如 /dev/ttyUSB0）
            _channel = *createSerialPortChannel(serial_port, serial_baudrate);
        }
        
        // 尝试将驱动与物理通道进行连接绑定
        if (SL_IS_FAIL((drv)->connect(_channel))) {
            // 连接失败时，根据不同的通信方式打印具体的错误日志
            if(channel_type == "tcp"){
                RCLCPP_ERROR(this->get_logger(),"Error, cannot connect to the ip addr  %s with the tcp port %s.",tcp_ip.c_str(),std::to_string(tcp_port).c_str());
            }
            else if(channel_type == "udp"){
                RCLCPP_ERROR(this->get_logger(),"Error, cannot connect to the ip addr  %s with the udp port %s.",udp_ip.c_str(),std::to_string(udp_port).c_str());
            }
            else{
                RCLCPP_ERROR(this->get_logger(),"Error, cannot bind to the specified serial port %s.",serial_port.c_str());            
            }
            // 释放内存，防止内存泄漏，然后退出节点
            delete drv; drv = nullptr;
            return -1;
        }
        
        // 4. 硬件握手：获取雷达设备信息（如序列号、固件版本、硬件版本）
        if (!getRPLIDARDeviceInfo(drv)) {
            delete drv; drv = nullptr;
            return -1; // 获取失败说明通信不畅或硬件无响应
        }

        // 检查雷达内部的健康状态（如激光器是否老化、电机是否卡死）
        if (!checkRPLIDARHealth(drv)) {
            delete drv; drv = nullptr;
            return -1; // 报 Fatal 错误时需要断电重启
        }

        // 5. 根据不同型号采取不同的控制策略
        sl_lidar_response_device_info_t devinfo;
        op_result = drv->getDeviceInfo(devinfo); // 再次提取设备信息结构体
        bool scan_frequency_tunning_after_scan = false; // 标志位：是否需要在开始扫描后动态调节转速

        // 判断硬件 major ID 是否大于 S 系列的最小 ID（区分老式的三角测距雷达 A 系列和新式 DTOF 雷达 S/T 系列）
        if( (devinfo.model>>4) > LIDAR_S_SERIES_MINUM_MAJOR_ID){
            scan_frequency_tunning_after_scan = true; // S/T 系列使用不同协议，需要扫描后调速
        }

        if(!scan_frequency_tunning_after_scan){ // 针对 RPLIDAR A 系列 (例如 A1/A2/A3)
            // 直接通过 PWM 控制电机转动，600 表示 600 rpm (即 10 Hz 转速)
            drv->setMotorSpeed(600);
        }

        // 6. 启动扫描动作（开始发射激光并接收数据）
        // 如果没有开启自动待机，就直接调用 start() 发送扫描指令
        if (!auto_standby && !this->start()) {
            delete drv; drv = nullptr;
            return -1;
        }

        // 创建 ROS 2 的话题发布者，发布类型为 LaserScan，QoS 队列长度设为 10
        scan_pub = this->create_publisher<sensor_msgs::msg::LaserScan>(topic_name, rclcpp::QoS(rclcpp::KeepLast(10)));

        // 创建两个 ROS 2 服务：供外部节点主动调用以停止或启动电机（常用于省电策略）
        stop_motor_service = this->create_service<std_srvs::srv::Empty>("stop_motor",  
                                std::bind(&RPlidarNode::stop_motor,this,std::placeholders::_1,std::placeholders::_2));
        start_motor_service = this->create_service<std_srvs::srv::Empty>("start_motor", 
                                std::bind(&RPlidarNode::start_motor,this,std::placeholders::_1,std::placeholders::_2));

        // 定义时间戳变量，用于计算一圈扫描花费的时间
        rclcpp::Time start_scan_time;
        rclcpp::Time end_scan_time;
        double scan_duration;
        
        // 7. 进入核心主循环（只要 ROS 没有被 ctrl+c 关闭，且 need_exit 标志位为假）
        while (rclcpp::ok() && !need_exit) {
            // 定义 HQ（高质量）节点数组，8192 足以容纳极高分辨率下一圈的点云数量
            sl_lidar_response_measurement_node_hq_t nodes[8192];
            size_t   count = _countof(nodes); // 获取数组容量

            // 自动待机逻辑：有节点订阅才让电机转，没有节点订阅（比如 SLAM 节点挂了）就让电机停下省电
            if (auto_standby) {
                if (scan_pub->get_subscription_count() > 0 && !is_scanning) {
                    this->start(); // 唤醒电机和扫描
                }
                else if (scan_pub->get_subscription_count() == 0) {
                    if (is_scanning) {
                        this->stop(); // 停止电机和扫描
                    }
                }
            }

            // 记录抓取数据的起始时间戳
            start_scan_time = this->now();
            // 核心阻塞函数：从底层缓冲区抓取完整的一圈（360度）数据存入 nodes 数组，count 会被更新为实际抓取到的点数
            op_result = drv->grabScanDataHq(nodes, count);
            // 记录抓取结束的时间戳
            end_scan_time = this->now();
            // 计算雷达转这一圈实际耗时多少秒
            scan_duration = (end_scan_time - start_scan_time).seconds();

            // 如果成功抓取到一圈完整数据
            if (op_result == SL_RESULT_OK) {
                
                // 处理 S/T 系列雷达的特殊调速逻辑
                if(scan_frequency_tunning_after_scan) { 
                    RCLCPP_INFO(this->get_logger(), "set lidar scan frequency to %.1f Hz(%.1f Rpm) ",scan_frequency,scan_frequency*60);
                    // 动态下发目标转速（rpm = Hz * 60）
                    drv->setMotorSpeed(scan_frequency*60); 
                    scan_frequency_tunning_after_scan = false; // 只调一次，之后正常发数据
                    continue; // 忽略这一帧未稳态的数据，直接进入下一次循环抓取
                }
                
                // 将底层无序的点云数据，强制按照角度从小到大（递增）排序。这对于构建 LaserScan 消息非常关键。
                op_result = drv->ascendScanData(nodes, count);
                
                // 默认的角度范围：0 到 359 度（转为弧度）
                float angle_min = DEG2RAD(0.0f);
                float angle_max = DEG2RAD(359.0f);
                
                if (op_result == SL_RESULT_OK) {
                    // 8. 角度补偿逻辑处理 (angle_compensate)
                    // 用于解决硬件电机转速不匀导致的角度分辨率跳变问题
                    if (angle_compensate) {
                        // 预期的完美点数：360度 * 插值倍数（这里 multiple 默认一般是 1 或更高）
                        const int angle_compensate_nodes_count = 360*angle_compensate_multiple;
                        int angle_compensate_offset = 0; // 角度偏移量
                        
                        // 动态分配一块内存，用来存放"完美对齐"后的点云
                        auto angle_compensate_nodes = new sl_lidar_response_measurement_node_hq_t[angle_compensate_nodes_count];
                        // 初始化清零
                        memset(angle_compensate_nodes, 0, angle_compensate_nodes_count*sizeof(sl_lidar_response_measurement_node_hq_t));

                        size_t i = 0, j = 0;
                        // 遍历实际抓取到的每一个点
                        for( ; i < count; i++ ) {
                            if (nodes[i].dist_mm_q2 != 0) { // 如果该点距离不为 0（有效测距点）
                                float angle = getAngle(nodes[i]); // 提取角度
                                int angle_value = (int)(angle * angle_compensate_multiple); // 计算其在理想网格中的索引
                                
                                // 处理极小的负数偏移情况
                                if ((angle_value - angle_compensate_offset) < 0) angle_compensate_offset = angle_value;
                                
                                // 将实际采样的点“填入”到理想数组中，如果是插值则填补相邻的空缺
                                for (j = 0; j < angle_compensate_multiple; j++) {
                                    int angle_compensate_nodes_index = angle_value-angle_compensate_offset + j;
                                    // 防止数组越界
                                    if(angle_compensate_nodes_index >= angle_compensate_nodes_count)
                                        angle_compensate_nodes_index = angle_compensate_nodes_count - 1;
                                    
                                    // 赋值拷贝
                                    angle_compensate_nodes[angle_compensate_nodes_index] = nodes[i];
                                }
                            }
                        }
    
                        // 将补偿后的“完美点云”发布出去，发布类型为 LaserScan
                        publish_scan(scan_pub, angle_compensate_nodes, angle_compensate_nodes_count,
                                start_scan_time, scan_duration, inverted, flip_x_axis,
                                angle_min, angle_max, max_distance,
                                frame_id);

                        // 释放动态分配的内存，防止内存溢出
                        if (angle_compensate_nodes) {
                            delete[] angle_compensate_nodes;
                            angle_compensate_nodes = nullptr;
                        }
                    } else {
                        // 9. 如果不开启补偿，直接使用原始数据
                        int start_node = 0, end_node = 0;
                        int i = 0;
                        // 剔除数组头部距离为 0 的无效点，找到第一个有效点
                        while (nodes[i++].dist_mm_q2 == 0);
                        start_node = i-1;
                        
                        i = count -1;
                        // 剔除数组尾部距离为 0 的无效点，找到最后一个有效点
                        while (nodes[i--].dist_mm_q2 == 0);
                        end_node = i+1;

                        // 获取真实数据包中最小和最大角度
                        angle_min = DEG2RAD(getAngle(nodes[start_node]));
                        angle_max = DEG2RAD(getAngle(nodes[end_node]));

                        // 将截取后的有效连续数据块发布出去，发布类型为 LaserScan
                        publish_scan(scan_pub, &nodes[start_node], end_node-start_node +1,
                                start_scan_time, scan_duration, inverted, flip_x_axis, 
                                angle_min, angle_max, max_distance,
                                frame_id);
                    }
                } else if (op_result == SL_RESULT_OPERATION_FAIL) {
                    // 如果底层返回失败，说明这一圈数据可能全部作废，但为了维持 ROS 频率不掉线，仍然将其作为空数据或异常数据发出去
                    float angle_min = DEG2RAD(0.0f);
                    float angle_max = DEG2RAD(359.0f);
                    publish_scan(scan_pub, nodes, count,
                                start_scan_time, scan_duration, inverted, flip_x_axis,
                                angle_min, angle_max, max_distance,
                                frame_id);
                }
            }

            // 处理 ROS 2 底层的回调队列（比如你在运行时外部请求了 stop_motor 服务，这里就会触发处理逻辑）
            rclcpp::spin_some(shared_from_this());
        }

        // 10. 循环跳出后的清理工作（Ctrl+C 被触发）
        drv->setMotorSpeed(0); // 将电机转速设为0
        drv->stop();           // 停止激光发射
        RCLCPP_INFO(this->get_logger(),"Stop motor"); // 打印安全退出日志
        
        // 释放驱动内存，归还操作系统
        if (drv) { delete drv;  drv = nullptr; }
        return 0; // 线程/节点安全退出
    }
  private:
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr start_motor_service;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr stop_motor_service;

    std::string channel_type;
    std::string tcp_ip;
    std::string udp_ip;
    std::string serial_port;
    std::string topic_name;
    int tcp_port = 20108;
    int udp_port = 8089;
    int serial_baudrate = 115200;
    std::string frame_id;
    bool inverted = false;
    bool angle_compensate = true;
    bool flip_x_axis = false;
    bool auto_standby = false;
    float max_distance = 8.0;
    size_t angle_compensate_multiple = 1;//it stand of angle compensate at per 1 degree
    std::string scan_mode;
    float scan_frequency;
    /* State */
    bool is_scanning = false;

    ILidarDriver *drv = nullptr;
};

void ExitHandler(int sig)
{
    (void)sig;
    need_exit = true;
}

/**
 * ExitHandler - 信号处理函数（SIGINT）
 * @param sig: 收到的信号编号（未使用）
 *
 * 作用：设置全局 need_exit 标志，通知主循环安全退出。
 */



int main(int argc, char * argv[])
{
    /**
     * main - 程序入口
     * 1. 初始化 ROS2 客户端库
     * 2. 实例化 RPlidarNode
     * 3. 注册 SIGINT 信号处理器以便优雅退出
     * 4. 调用 work_loop() 进入主循环
     * 5. 退出时调用 rclcpp::shutdown()
     */
    rclcpp::init(argc, argv);  
    auto rplidar_node = std::make_shared<RPlidarNode>(rclcpp::NodeOptions());
    signal(SIGINT,ExitHandler);
    int ret = rplidar_node->work_loop();
    rclcpp::shutdown();
    return ret;
}


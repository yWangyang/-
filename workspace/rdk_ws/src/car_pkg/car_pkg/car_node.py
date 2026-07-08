#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf_transformations import quaternion_from_euler
from tf2_ros import TransformBroadcaster
import serial   
import threading
import time
import math
import traceback


class CarNode(Node):
    def __init__(self, name, port = '/dev/stm32_dev', baudrate = 115200):
        super().__init__(name)
        # --- 1. ROS2 通信对象初始化 ---
        # 发布者：发布里程计信息 (Odometry)
        self.odometry_pub = self.create_publisher(Odometry, '/odom', 10)
        # 动态坐标广播器：广播 odom -> base_footprint 的实时位置
        self.odometry_broadcaster = TransformBroadcaster(self)

        # 定时器：每 0.05s (20Hz) 执行一次里程计发布
        self.create_timer(0.05, self.publish_odom)  #好像有点慢推荐20到50hz

        # 订阅者：接收键盘控制或导航算法发出的速度指令
        self.key_control_sub = self.create_subscription(Twist, '/key_control', self.key_control_callback, 10)
        self.cmd_vel_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)

        # --- 2. 坐标系与位姿参数 ---
        # odom -> base_footprint
        self.odomframe_id = 'odom'
        self.basefootframe_id = 'base_footprint'

        # 累计 X 坐标 (单位：内部数值)
        # 问题4修改后：pos_x / pos_y 内部统一保存为 m，避免发布 pose、twist、TF 时单位不一致
        self.pos_x = 0.0

        # 累计 Y 坐标
        # 问题4修改后：pos_y 内部统一保存为 m
        self.pos_y = 0.0

        self.v_x = 0.0        # 线速度
        self.v_z = 0.0        # 角速度
        self.angle = 0.0      # 累计航向角 (弧度)

        # 编码器脉冲到米的缩放系数
        # 原代码中在发布位置和 TF 时使用了 / 285206   2561
        # 问题4修改后：在里程计积分前就完成 脉冲 -> 米 的转换
        self.pulse_per_meter = 270000
        
        self.gyroz = 0.0      # 底盘回传的陀螺仪 Z 轴角速度
        self.left_speed = 0.0 # 左轮实时速度
        self.right_speed = 0.0# 右轮实时速度

        # IMU 原始数据（来自 STM32 JY901S 帧；解析时单位已换算到 ROS 标准）
        self.acc_x = 0.0
        self.acc_y = 0.0
        self.acc_z = 0.0
        self.gyro_x = 0.0
        self.gyro_y = 0.0
        self.gyro_z = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.target_speed = 0.0 # 目标线速度
        self.target_angle = 0.0 # 目标角速度

        self.current_time = 0.0
        self.last_time = self.get_clock().now()
        
        # --- 3. 硬件通讯初始化 ---
        try:
            self.serial_port = serial.Serial(port, baudrate, timeout=0.001)
            self.get_logger().info('串口已打开: {}'.format(port))
        except:
            self.get_logger().error('串口打开失败: {}'.format(port))
            self.serial_port = None
        
        # 启动独立线程：负责与单片机进行高频串口收发，避免阻塞 ROS 主循环
        self.car_thread = threading.Thread(target=self.car_loop)
        self.car_thread.start()   

    def key_control_callback(self, msg):
        """键盘控制回调，直接赋值"""
        self.target_speed = msg.linear.x * 36000
        self.target_angle = -msg.angular.z *400
        
    def cmd_vel_callback(self, msg):
        """
        导航控制回调，包含限幅逻辑：
        ROS 坐标系中左转为正，若底盘定义不同，此处可能需要对角速度取反
        """
        self.target_speed = msg.linear.x * 36000
        self.target_angle = -msg.angular.z * 400

        # 安全限幅：限制最大线速度 10000pulse/s，且过滤极小的无效指令
        # if self.target_speed > 0:
        #     if self.target_speed > 10000: 
        #         self.target_speed = 10000
        #     elif self.target_speed < 1:
        #         self.target_speed = 0
        # elif self.target_speed < 0:
        #     if self.target_speed < -10000:
        #         self.target_speed = -10000
        #     elif  self.target_speed > -1:
        #         self.target_speed = -1
        # else:
        #     self.target_speed = 0 
            
    def car_loop(self):
        """串口收发主循环（运行在独立线程）

        STM32 协议（每个 50ms 周期内先后发两帧）：
          - IMU 帧：    [JY901S,accX,accY,accZ,gyroX,gyroY,gyroZ,roll,pitch,yaw]\\r\\n
                        JY901S 默认输出：acc=g, gyro=°/s, angle=°
                        解析后单位：acc=m/s², gyro=rad/s, angle=rad
          - 编码器帧：  [encoder,encL,encR]\\r\\n
                        单位：脉冲增量（每 50ms）

        本循环以 20Hz 与 STM32 对齐；为防止丢包，每轮会把缓冲区里
        所有完整行都吃掉（一般 2 行：JY901S + encoder）。
        """
        DEG2RAD = math.pi / 180.0
        G_ACC = 9.80665  # g -> m/s²
        while rclpy.ok():
            # 1. 向下位机发送控制指令
            # if self.serial_port:
            #     message = '[PIDm,1]\r\n'
            #     try:
            #         self.serial_port.write(message.encode('utf-8'))
            #     except Exception as e:
            #         self.get_logger().error(f"[sender] write error: {e}")
            if self.serial_port:
                # 1. 向下位机发送控制指令
                message = '[x={},z={}]\r\n'.format(self.target_speed, self.target_angle)
                try:
                    self.serial_port.write(message.encode('utf-8'))
                except Exception as e:
                    self.get_logger().error(f"[sender] write error: {e}")

                # 2. 读并解析缓冲区内所有完整行（一般每轮 2 行）
                try:
                    for _ in range(8):  # 防御性：单轮最多吃 8 行
                        if self.serial_port.in_waiting == 0:
                            break
                        line = self.serial_port.readline().decode('utf-8', errors='replace').strip()
                        if not line:
                            continue
                        self._parse_stm32_frame(line, DEG2RAD, G_ACC)
                except Exception as e:
                    self.get_logger().error(f"[reader] error: {e}")

            time.sleep(0.05)  # 20Hz 与 STM32 对齐

    def _parse_stm32_frame(self, raw_data: str, DEG2RAD: float, G_ACC: float) -> None:
        # ===== 新增打印：显示所有收到的原始帧 =====
        # self.get_logger().info(f"收到原始帧: {raw_data}")
        # =========================================

        """解析 STM32 一行回包。

        期望格式：
          [JY901S,accX,accY,accZ,gyroX,gyroY,gyroZ,roll,pitch,yaw]
          [encoder,encL,encR]

        解析结果写入 self.acc_x ... self.yaw / self.left_speed / self.right_speed。
        为兼容旧 odom 解算，gyroZ 经单位换算后同步到 self.gyroz（保留原取反约定）。
        """
        if not (raw_data.startswith('[') and raw_data.endswith(']')):
            self.get_logger().warn(f"非预期帧格式: {raw_data!r}", throttle_duration_sec=1.0)
            return
        try:
            content = raw_data[1:-1]
            parts = [p.strip() for p in content.split(',')]
        except Exception as e:
            self.get_logger().error(f"帧分割失败: {raw_data!r} - {e}")
            return

        if not parts:
            return
        tag = parts[0]

        if tag == 'JY901S' and len(parts) == 10:
            try:
                # 单位换算：JY901S 默认输出 -> ROS 标准
                #   acc:   g    -> m/s²   (* G_ACC)
                #   gyro:  °/s  -> rad/s  (* DEG2RAD)
                #   angle: °    -> rad    (* DEG2RAD)
                self.acc_x  = float(parts[1]) * G_ACC
                self.acc_y  = float(parts[2]) * G_ACC
                self.acc_z  = float(parts[3]) * G_ACC
                self.gyro_x = float(parts[4]) * DEG2RAD
                self.gyro_y = float(parts[5]) * DEG2RAD
                self.gyro_z = float(parts[6]) * DEG2RAD
                self.roll   = float(parts[7]) * DEG2RAD
                self.pitch  = float(parts[8]) * DEG2RAD
                self.yaw    = float(parts[9]) * DEG2RAD
                # 兼容旧协议约定：gyroz 单位为 rad/s，并保留 - 取反
                self.gyroz = -self.gyro_z
            except ValueError as e:
                self.get_logger().error(f"JY901S 字段转换失败: {raw_data!r} - {e}")

        elif tag == 'encoder' and len(parts) == 3:
            try:
                self.left_speed = float(parts[1])
                self.right_speed = float(parts[2])
            except ValueError as e:
                self.get_logger().error(f"encoder 字段转换失败: {raw_data!r} - {e}")

        else:
            self.get_logger().warn(
                f"未知/字段数不匹配帧: tag={tag!r} n={len(parts)} raw={raw_data!r}",
                throttle_duration_sec=1.0,
            )

    def publish_odom(self):
        """里程计解算与发布（定时器触发）"""
        # ===== 调试：记录回调触发时间 =====
        now = self.get_clock().now()
        if hasattr(self, '_last_callback_time'):
            dt_cb = (now - self._last_callback_time).nanoseconds * 1e-9
            # 打印回调间隔，若间隔不是约 0.05s，说明定时器未按时触发
            self.get_logger().info(f"[Timer] Callback interval: {dt_cb:.3f} s")
        else:
            # 首次触发，初始化
            self._last_callback_time = now
            self.get_logger().info("[Timer] First callback triggered.")

        # ===== 全局异常捕获，防止定时器因异常被取消 =====
        try:
            # 原有逻辑开始
            self.current_time = now  # 直接使用已获取的时间
            dt = (self.current_time - self.last_time).nanoseconds * 1e-9

            # 计算平均位移量（编码器脉冲增量 -> 米）
            d_pulse = (self.left_speed + self.right_speed) / 2.0
            d = d_pulse / self.pulse_per_meter
            # d = -d
            # 航向角解算：直接使用 JY901S 的 yaw
            self.angle = math.atan2(math.sin(self.yaw), math.cos(self.yaw))

            # 坐标解算
            self.pos_x += d * math.cos(self.angle)
            self.pos_y += d * math.sin(self.angle)

            # 速度解算
            # 防止 dt 为 0 导致 ZeroDivisionError（避免定时器异常）
            if dt < 1e-9:
                self.get_logger().warn("dt is near zero, skip velocity calculation")
                self.v_x = 0.0
                self.v_z = 0.0
            else:
                self.v_x = d / dt
                self.v_z = self.gyroz

            self.last_time = self.current_time

            # （可选）保留原有调试打印，但建议注释掉，以免干扰测试
            # self.get_logger().info(f"left_speed{self.left_speed:.3f}plus, right_speed{self.right_speed:.3f}plus, ...")

            # 创建并发布里程计消息
            odom = Odometry()
            odom.header.stamp = now.to_msg()
            odom.header.frame_id = self.odomframe_id
            odom.child_frame_id = self.basefootframe_id

            quaternion = quaternion_from_euler(0, 0, self.angle)

            odom.pose.pose.position.x = float(self.pos_x)
            odom.pose.pose.position.y = float(self.pos_y)
            odom.pose.pose.position.z = 0.0
            odom.pose.pose.orientation.x = quaternion[0]
            odom.pose.pose.orientation.y = quaternion[1]
            odom.pose.pose.orientation.z = quaternion[2]
            odom.pose.pose.orientation.w = quaternion[3]

            odom.twist.twist.linear.x = float(self.v_x)
            odom.twist.twist.linear.y = 0.0
            odom.twist.twist.angular.z = float(self.v_z)

            self.odometry_pub.publish(odom)

            # 发布 TF
            transform = TransformStamped()
            transform.header.stamp = odom.header.stamp
            transform.header.frame_id = self.odomframe_id
            transform.child_frame_id = self.basefootframe_id

            transform.transform.translation.x = float(self.pos_x)
            transform.transform.translation.y = float(self.pos_y)
            transform.transform.translation.z = 0.0
            transform.transform.rotation = Quaternion(
                x=quaternion[0],
                y=quaternion[1],
                z=quaternion[2],
                w=quaternion[3]
            )
            self.odometry_broadcaster.sendTransform(transform)

            # 保留最终发布的调试信息（也可注释掉以减少日志量）
            self.get_logger().info(
                f"Published Odom -> X: {odom.pose.pose.position.x:.3f}m, "
                f"Y: {odom.pose.pose.position.y:.3f}m, Yaw: {self.angle:.3f}rad | "
                f"Vx: {odom.twist.twist.linear.x:.3f}m/s, Vz: {odom.twist.twist.angular.z:.3f}rad/s"
            )

            # ===== 记录本次回调结束时间（用于计算下次间隔） =====
            self._last_callback_time = now

        except Exception as e:
            # 捕获所有异常，打印错误和堆栈，但定时器不会被取消
            self.get_logger().error(f"publish_odom crashed: {e}")
            self.get_logger().error(traceback.format_exc())


def main(args=None):
    rclpy.init(args=args)           # 初始化rclpy
    node = CarNode("car_node")      # 新建一个节点
    try:
        rclpy.spin(node)            # 保持节点运行，检测是否收到退出指令（Ctrl+C）
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()        # 关闭rclpy
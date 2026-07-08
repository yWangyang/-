cmake_minimum_required(VERSION 3.5)

project(cspc_lidar)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

#new
#PROJECT_SOURCE_DIR 指的 project name的 workspace\raspberrypi_ws\src\cspc_lidar
set(RPLIDAR_SDK_PATH "${PROJECT_SOURCE_DIR}/sdk/")

if(APPLE)
add_compile_definitions(_MACOS)
FILE(GLOB RPLIDAR_SDK_SRC
  "${RPLIDAR_SDK_PATH}/src/arch/macOS/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/dataunpacker/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/dataunpacker/unpacker/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/hal/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/*.cpp"
)
else()
FILE(GLOB RPLIDAR_SDK_SRC 
  "${RPLIDAR_SDK_PATH}/src/arch/linux/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/dataunpacker/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/dataunpacker/unpacker/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/hal/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/*.cpp"
)
endif()
# 这个命令的作用是搜索指定目录下的所有匹配文件，并将它们的完整路径存入变量 RPLIDAR_SDK_SRC 中。

# 变量名：RPLIDAR_SDK_SRC。

# 搜索范围：

# src/arch/...：特定操作系统的底层实现。

# src/dataunpacker/...：雷达数据解包逻辑。

# src/hal/...：硬件抽象层代码。

# src/*.cpp：SDK 的核心通用代码。
#new




find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

#new
find_package(std_srvs REQUIRED)
#new

find_package(visualization_msgs REQUIRED)#为了在 3D 界面里画出辅助线或形状。
find_package(geometry_msgs REQUIRED)#处理数学位置、旋转和坐标变换。

#下面这两个都是点云相关的好像不用
# find_package(PCL 1.10 REQUIRED)#PCL 是机器人领域处理点云的标准工业级工具库
# find_package(pcl_conversions REQUIRED)#充当 ROS 2 消息与 PCL 库之间的“翻译官”
#find_package(rosidl_default_generators REQUIRED)

include_directories(
  # ${PROJECT_SOURCE_DIR}/include/cspc_lidar
  # ${PROJECT_SOURCE_DIR}/sdk
  
  # ${PCL_INCLUDE_DIRS}#是一个由 CMake 自动生成的路径变量，它存储了 PCL (Point Cloud Library) 库所有头文件（.h 或 .hpp）所在的绝对路径。

  ${RPLIDAR_SDK_PATH}/include
  ${RPLIDAR_SDK_PATH}/src
  ${Boost_INCLUDE_DIRS}#是一个指向 Boost C++ Libraries 头文件所在路径的变量
)

# link_directories(${PCL_LIBRARY_DIRS})
# add_definitions(${PCL_DEFINITIONS})


# add_executable(cspc_lidar sdk/mtime.cpp sdk/node_lidar.cpp sdk/serial_port.cpp sdk/timer.cpp sdk/lidar_data_processing.cpp sdk/point_cloud_optimize.cpp sdk/calibration.cpp src/node_lidar_ros.cpp)
# 告诉编译器，要把这一堆源文件（.cpp）揉在一起，编译成一个可执行的二进制程序。

# ament_target_dependencies(cspc_lidar
#   "rclcpp"
#   "sensor_msgs"
#   "visualization_msgs"
#   "geometry_msgs"
#   "pcl_conversions"
# )
# 把这些库的头文件路径（Include Dirs）传给编译器。

# 把这些库的二进制文件（Libraries）链接到你的程序。

# 确保这些库的依赖项也能正确加载。

# install(TARGETS
#   cspc_lidar
#   DESTINATION lib/${PROJECT_NAME})
# 把编译生成的二进制文件 cspc_lidar 移动到安装目录下的 lib/cspc_lidar/ 文件夹里。

# install(DIRECTORY launch params
#   DESTINATION share/${PROJECT_NAME})
# 把项目里的 launch（启动脚本文件夹）和 params（参数配置文件文件夹）整个拷贝到安装目录下的 share/cspc_lidar/。


#new
add_executable(rplidar_node	src/rplidar_node.cpp ${RPLIDAR_SDK_SRC})
# target_link_libraries(rplidar_node ${ament_cmake_LIBRARIES})
ament_target_dependencies(rplidar_node
  rclcpp
  std_srvs
  sensor_msgs
  visualization_msgs
  geometry_msgs
)

# add_executable(rplidar_composition src/rplidar_node.cpp ${RPLIDAR_SDK_SRC})
# ament_target_dependencies(rplidar_composition
#   rclcpp
#   std_srvs
#   sensor_msgs
#   visualization_msgs
#   geometry_msgs
# )

# rplidar_node (普通节点版)：
# 这是一个独立的、传统的可执行程序。当你运行 ros2 run rplidar_ros rplidar_node 时，它会作为一个独立的进程启动。这对于调试和单独测试非常方便。

# rplidar_composition (组件/插件版)：
# 虽然在这里它也被 add_executable 编译成了可执行文件，但它的命名暗示了它准备用于 ROS 2 Composition (组件容器)。

# 原因：在 ROS 2 中，为了减少不同节点间通信的延迟（零拷贝通信），我们可以把多个节点“塞进”同一个进程里运行。

# 区别：通常一个真正的组件会编译成库（Library），但这里开发者可能为了方便用户，既提供了直接运行的二进制文件，也提供了一个可以被容器加载的版本

# add_executable(rplidar_client src/rplidar_client.cpp)
# ament_target_dependencies(rplidar_client
#   rclcpp
#   std_srvs
#   sensor_msgs
#   visualization_msgs
#   geometry_msgs
# )

#这是一个测试客户端。它不负责驱动雷达，而是负责订阅雷达发出的数据或者给雷达发指令。通常用来演示如何接收雷达的点云数据

install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  TARGETS rplidar_node 
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)#rplidar_composition rplidar_client
#把项目里的启动脚本（launch）和可视化配置（rviz）拷贝到系统的 share 目录下。这样你运行 ros2 launch ... 时才能找到脚本。
#new



################################################################################
# Macro for ament package
################################################################################
ament_export_dependencies(rclcpp)
ament_export_dependencies(std_srvs)
ament_export_dependencies(sensor_msgs)
ament_export_include_directories(include)



if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

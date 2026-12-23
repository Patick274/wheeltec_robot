/*******************************************************
@company: Copyright (C) 2021, Leishen Intelligent System
@product: LSM10
@filename: lsm10.cpp
@brief:    LSM10 激光雷达 ROS 驱动主逻辑:
           1) 通过串口读取雷达原始数据
           2) 解析报文, 提取角度/距离/转速等信息
           3) 组装成一圈完整的点云, 发布为 sensor_msgs/LaserScan 消息
@version:       date:       author:     comments:
@v1.0           21-2-4      yao          new
*******************************************************/
#include "lsm10_v2/lsm10.h"
#include "lsm10_v2/scan_packet.h"
#include <stdio.h>
#include <signal.h>
#include <limits>
#include<lsm10_v2/difop.h>

namespace ls{

/*
 * 单例模式: 返回 LSM10 驱动对象的全局唯一实例
 */
LSM10 * LSM10::instance()
{
  static LSM10 obj;
  return &obj;
}

/*
 * 构造函数: 初始化参数,创建发布器,打开串口,启动两个工作线程
 */
LSM10::LSM10()
{
  int code = 0;
  initParam();   // 从 ROS 参数服务器读取配置(串口号/波特率/话题名等)

  /* 创建两个发布器:
   * 1. pub_:        发布标准 LaserScan 点云消息, 供 SLAM/导航等使用
   * 2. device_pub:  发布自定义的 difop 消息(设备信息, 如转速)
   */
  pub_ = n_.advertise<sensor_msgs::LaserScan>(scan_topic_, 3);
  device_pub = n_.advertise<lsm10_v2::difop>("difop_information", 100);

  /* 获取串口对象并初始化(打开串口,配置参数) */
  serial_ = LSIOSR::instance(serial_port_, baud_rate_);
  code = serial_->init();
  if(code != 0)
  {
    /* 串口打开失败则直接退出整个程序 */
    ros::shutdown();
    exit(0);
  }

  /* 启动两个后台线程:
   * 1. recvThread:    不断从串口读数据并解析
   * 2. pubScanThread: 等一圈数据收齐后发布 LaserScan 消息
   */
  recv_thread_ = new boost::thread(boost::bind(&LSM10::recvThread, this));
  pubscan_thread_ = new boost::thread(boost::bind(&LSM10::pubScanThread, this));
}

/*
 * 析构函数: 设置停止标志, 中断并回收两个线程, 关闭串口
 */
LSM10::~LSM10()
{
  printf("start LSM10::~LSM10()\n");

  is_shutdown_ = true;            // 通知所有线程退出

  /* 先停发布线程 */
  pubscan_thread_->interrupt();   // 打断可能阻塞在条件变量上的线程
  pubscan_thread_->join();        // 等待线程结束
  delete pubscan_thread_;
  pubscan_thread_ = NULL;

  /* 再停接收线程 */
  recv_thread_->interrupt();
  recv_thread_->join();

  delete recv_thread_;
  recv_thread_ = NULL;

  /* 关闭串口 */
  serial_->close();
  serial_ = NULL;
  printf("end LSM10::~LSM10()\n");
}

/*
 * 从 ROS 参数服务器读取配置参数
 * nh("~") 表示私有命名空间, 即参数名前面带节点名前缀, 便于在 launch 文件里为每个节点单独配置
 */
void LSM10::initParam()
{
  std::string scan_topic = "/scan";        // 默认发布话题
  std::string frame_id = "laser_link";     // 默认坐标系名
  std::string port = "/dev/ttyUSB0";       // 默认串口
  ros::NodeHandle nh("~");
  nh.param("scan_topic", scan_topic_, scan_topic);       // 发布话题名
  nh.param("frame_id", frame_id_, frame_id);             // 点云坐标系
  nh.param("serial_port", serial_port_, port);           // 串口设备路径
  nh.param("baud_rate", baud_rate_, 460800);             // 波特率
  nh.param("rpm", rpm_, 600);                            // 标称转速(转/分)
  nh.param<double>("min_distance",min_distance,0);       // 有效距离下限(米)
  nh.param<double>("max_distance",max_distance,30);      // 有效距离上限(米)
  nh.param("truncated_mode", truncated_mode_, 0);        // 是否启用角度截断(屏蔽指定角度范围)
  nh.param<std::vector<int>>("disable_min", disable_angle_min_range, disable_angle_range_default); // 屏蔽区间起始角
  nh.param<std::vector<int>>("disable_max", disable_angle_max_range, disable_angle_range_default); // 屏蔽区间结束角

  is_shutdown_ = false;

  points_size_ = samples_per_scan;
  scan_points_.resize(points_size_);  // 预分配存放一圈点云的数组
}

/*
 * 取出一圈完整的扫描数据
 * points:      输出参数, 拷贝一圈的点(角度/距离/强度)
 * scan_time:   输出参数, 这圈数据的起始时间戳
 * scan_duration: 输出参数, 这圈数据持续的时间(秒)
 * 返回: 0
 */
int LSM10::getScan(std::vector<ScanPoint> &points, ros::Time &scan_time, float &scan_duration)
{
  boost::unique_lock<boost::mutex> lock(mutex_);          // 加锁, 防止与接收线程并发读写
  points.assign(scan_points_bak_.begin(), scan_points_bak_.end());  // 拷贝已收齐的那一圈
  scan_time = pre_time_;                                  // 这圈数据的起始时间
  scan_duration = (time_ - pre_time_).toSec();            // 结束时间减起始时间得到圈耗时
  return 0;
}

/*
 * 返回软件版本号
 */
int LSM10::getVersion(std::string &version)
{
  version = "lsm10_v1_0";
  return 0;
}

/*
 * 返回实测转速(转/秒), 由接收线程在角度回绕时计算
 */
double LSM10::getRPM()
{
  return real_rpm_;
}

/*
 * 接收线程: 持续从串口读取数据, 解析雷达报文
 *
 * LSM10 报文格式(距离数据包, 共 90 字节):
 *   [0]    0xA5  帧头
 *   [1]    0x5A  帧头
 *   [2-3]  起始角度, 值 / 100 得到度数(例如 12345 -> 123.45°)
 *   [4-5]  转速相关字段, 2500000 / 值 得到转速
 *   [6-89] 42 个距离点, 每个点 2 字节, 值 / 1000 得到米; 0xFFFF 表示该点无效(无回波)
 *
 * 每帧 42 点覆盖 15°, 所以一圈 360° 需要 24 帧共 1008 点.
 */
void LSM10::recvThread()
{
  char bytes[packet_size];
  PacketStream stream;
  DistancePacket packet;
  double last_degree = -1;
  bool cycle_has_gap = false;
  ros::Time cycle_start;
  ros::SteadyTime last_read;

  while (!is_shutdown_ && ros::ok()) {
    const int count = serial_->read(bytes, packet_size);
    if (count <= 0) {
      ros::WallDuration(0.01).sleep();
      continue;
    }
    const ros::SteadyTime now_steady = ros::SteadyTime::now();
    if (!last_read.isZero() && (now_steady - last_read).toSec() > 0.30) {
      // 断流前残留的半帧和半圈不得与恢复后的数据拼接。
      stream = PacketStream();
      last_degree = -1;
      cycle_has_gap = false;
      cycle_start = ros::Time();
      std::fill(scan_points_.begin(), scan_points_.end(), ScanPoint{});
    }
    last_read = now_steady;
    stream.append(bytes, count);
    while (stream.next(packet)) {
      // 角度字段每圈有一帧报 368° 实为 8°(回绕延迟), 统一取模归一。
      const double degree = std::fmod(word(packet, 2) / 100.0, 360.0);
      if (last_degree >= 0 && degree < last_degree && last_degree - degree < 180)
        continue;  // 小幅逆序为异常报文，不能作为新一圈。
      const bool skipped = last_degree >= 0 &&
          std::fmod(degree - last_degree + 360.0, 360.0) > 22.5;
      if (skipped) cycle_has_gap = true;  // 单包覆盖15度，跳过一包会留下未观测扇区。
      const ros::Time stamp = ros::Time::now();
      if (last_degree >= 0 && last_degree - degree >= 180) {
        // 先封存完整的上一圈，再将当前报文写入新一圈。
        if (!cycle_has_gap && !cycle_start.isZero() && stamp > cycle_start) {
          boost::unique_lock<boost::mutex> lock(mutex_);
          scan_points_bak_ = scan_points_;
          pre_time_ = cycle_start;
          time_ = stamp;
          real_rpm_ = 1.0 / (stamp - cycle_start).toSec();
          ++scan_generation_;
          pubscan_cond_.notify_one();
        }
        std::fill(scan_points_.begin(), scan_points_.end(), ScanPoint{});
        cycle_start = stamp;
        cycle_has_gap = skipped;  // 跨越零度的缺包也可能属于下一圈。
      }
      last_degree = degree;

      lsm10_v2::difopPtr info(new lsm10_v2::difop());
      info->MotorSpeed = 2500000.0 / word(packet, 4);
      device_pub.publish(info);
      for (int sample = 0; sample < samples_per_packet; ++sample) {
        const unsigned distance_mm = word(packet, 6 + 2 * sample);
        const int index = scan_index(degree, sample);
        ScanPoint& point = scan_points_[index];
        point.degree = std::fmod(degree + 15.0 * sample / samples_per_packet, 360.0);
        point.range = distance_mm == 0xFFFF ? 0.0 : distance_mm / 1000.0;
        point.intensity = 0;
      }
    }
  }
}

/* 发布已封存的新一圈，条件变量和代际编号使用同一把锁。 */
void LSM10::pubScanThread()
{
  unsigned long observed = 0;
  while (ros::ok() && !is_shutdown_) {
    std::vector<ScanPoint> points;
    ros::Time start_time;
    float scan_time;
    {
      boost::unique_lock<boost::mutex> lock(mutex_);
      while (scan_generation_ == observed && !is_shutdown_)
        pubscan_cond_.wait(lock);
      if (is_shutdown_) return;
      observed = scan_generation_;
      points = scan_points_bak_;
      start_time = pre_time_;
      scan_time = (time_ - pre_time_).toSec();
    }
    const int count = points.size();
    if (count != samples_per_scan || !std::isfinite(scan_time) || scan_time <= 0)
      continue;

    sensor_msgs::LaserScan msg;
    msg.header.frame_id = frame_id_;
    msg.header.stamp = start_time;
    msg.angle_min = -M_PI;
    msg.angle_increment = 2.0 * M_PI / count;
    msg.angle_max = msg.angle_min + (count - 1) * msg.angle_increment;
    msg.range_min = std::max(0.02, min_distance);
    msg.range_max = std::min(50.0, max_distance);
    msg.scan_time = scan_time;
    // 输出数组按反向角度排序，不能将其误当作正向依次采样的时间序列。
    msg.time_increment = 0;
    msg.ranges.assign(count, std::numeric_limits<float>::infinity());
    msg.intensities.assign(count, 0.0f);
    for (int index = 0; index < count; ++index) {
      const double dist = points[index].range;
      if (!std::isfinite(dist) || dist < msg.range_min || dist > msg.range_max)
        continue;
      bool masked = false;
      if (truncated_mode_ == 1) {
        const size_t masks = std::min(disable_angle_min_range.size(), disable_angle_max_range.size());
        for (size_t j = 0; j < masks; ++j) {
          if (index >= disable_angle_min_range[j] * count / 360 &&
              index <= disable_angle_max_range[j] * count / 360) {
            masked = true;
            break;
          }
        }
      }
      if (!masked) {
        msg.ranges[index] = static_cast<float>(dist);
        msg.intensities[index] = points[index].intensity;
      }
    }
    pub_.publish(msg);
  }
}

}  // namespace ls

/*
 * 信号处理函数: 收到 Ctrl+C(SIGINT)或 SIGTERM 时优雅退出
 */
void handleSig(int signo)
{
  printf("handleSig\n");
  ros::shutdown();
  exit(0);
}

/*
 * 主函数: 注册信号处理 -> 初始化 ROS -> 创建雷达驱动 -> 进入 ROS 事件循环
 */
int main(int argv, char **argc)
{
  signal(SIGINT, handleSig);   // 捕获 Ctrl+C
  signal(SIGTERM, handleSig);  // 捕获终止信号
  ros::init(argv, argc, "lsm10");   // 初始化 ROS, 节点名 "lsm10"

  ls::LSM10* lsm10 = ls::LSM10::instance();  // 创建雷达驱动(单例)

  ros::spin();   // 进入 ROS 循环, 处理回调(本例主要是让两个线程持续运行)
  return 0;
}

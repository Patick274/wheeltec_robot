#include "ros/ros.h"
#include "sensor_msgs/LaserScan.h"
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <boost/thread.hpp>
#include <cmath>
#include <algorithm>
#include <limits>

#ifndef DEG2RAD
#define DEG2RAD(x) ((x) * M_PI / 180.0)
#endif

std::string frame_id;
std::string scan_topic_;
double lidar1_rotate, lidar2_rotate, lidar1_xoffset, lidar2_xoffset, lidar1_yoffset, lidar2_yoffset;

boost::mutex g_mutex;
sensor_msgs::LaserScan g_scan1;
sensor_msgs::LaserScan g_scan2;
bool g_have_scan1 = false;
bool g_have_scan2 = false;
ros::Publisher g_pub;

static void fuseAndPublish(const sensor_msgs::LaserScan &msg1,
                           const sensor_msgs::LaserScan &msg2)
{
  const auto usable = [](const sensor_msgs::LaserScan &s) {
    return s.ranges.size() > 1 && std::isfinite(s.angle_increment) && s.angle_increment != 0
        && std::isfinite(s.angle_min) && std::isfinite(s.angle_max)
        && std::any_of(s.ranges.begin(), s.ranges.end(), [&](float r) {
             return std::isfinite(r) && r >= s.range_min && r <= s.range_max;
           });
  };
  if (!usable(msg1) || !usable(msg2))
    return;

  double angle_min = msg1.angle_min;
  double angle_max = msg1.angle_max;
  double angle_increment = msg1.angle_increment;
  size_t node_count = msg1.ranges.size();

  sensor_msgs::LaserScan scan_msg;
  // 用两帧里更早的时间戳,保证该时刻的 tf 已可用,避免 rviz/gmapping 外推导致频闪
  scan_msg.header.stamp = (msg1.header.stamp < msg2.header.stamp) ? msg1.header.stamp : msg2.header.stamp;
  scan_msg.header.frame_id = frame_id;
  scan_msg.angle_min = angle_min;
  scan_msg.angle_max = angle_max;
  scan_msg.angle_increment = angle_increment;
  scan_msg.scan_time = (msg1.scan_time > 0) ? msg1.scan_time : 0.05;  // 一圈的时间,约 0.05s@20Hz
  // 两路数据已旋转、投影、取近点，融合数组不存在逐角度连续采样的时间顺序。
  scan_msg.time_increment = 0;
  scan_msg.range_min = std::min(msg1.range_min, msg2.range_min);
  scan_msg.range_max = std::max(msg1.range_max, msg2.range_max);
  scan_msg.ranges.assign(node_count, std::numeric_limits<float>::infinity());
  scan_msg.intensities.assign(node_count, 0.0f);

  // 把某一帧雷达投影到融合坐标系,取每格最近距离
  auto project = [&](const sensor_msgs::LaserScan &scan, double rotate, double xoff, double yoff) {
    for (size_t i = 0; i < scan.ranges.size(); i++) {
      float r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max)
        continue;
      double a = scan.angle_min + scan.angle_increment * i;
      double x = r * cos(a);
      double y = r * sin(a);
      double px = x * cos(DEG2RAD(rotate)) - y * sin(DEG2RAD(rotate)) + xoff;
      double py = x * sin(DEG2RAD(rotate)) + y * cos(DEG2RAD(rotate)) + yoff;
      double range = hypot(px, py);
      double ang = atan2(py, px);
      int idx = (int)round((ang - angle_min) / angle_increment);
      if (idx == (int)node_count &&
          std::abs(node_count * angle_increment - 2*M_PI) < std::abs(angle_increment))
        idx = 0;
      if (idx >= 0 && idx < (int)node_count && range < scan_msg.ranges[idx]) {
        scan_msg.ranges[idx] = (float)range;
        scan_msg.intensities[idx] = i < scan.intensities.size() ? scan.intensities[i] : 0.0f;
      }
    }
  };

  project(msg1, lidar1_rotate, lidar1_xoffset, lidar1_yoffset);
  project(msg2, lidar2_rotate, lidar2_xoffset, lidar2_yoffset);

  g_pub.publish(scan_msg);
}

static void tryFuse()
{
  if (!g_have_scan1 || !g_have_scan2) return;
  const double first = g_scan1.header.stamp.toSec();
  const double second = g_scan2.header.stamp.toSec();
  // 不把相隔超过一圈(约10Hz)的两侧点云当作同一时刻的障碍物。
  if (first <= 0 || second <= 0 || std::abs(first - second) > 0.10) {
    if (first <= second) g_have_scan1 = false;
    if (second <= first) g_have_scan2 = false;
    return;
  }
  g_have_scan1 = g_have_scan2 = false;
  fuseAndPublish(g_scan1, g_scan2);
}

static void scan1Cb(const sensor_msgs::LaserScan::ConstPtr &msg)
{
  boost::lock_guard<boost::mutex> lock(g_mutex);
  if (!g_scan1.ranges.empty() && msg->header.stamp <= g_scan1.header.stamp) return;
  g_scan1 = *msg;
  g_have_scan1 = true;
  tryFuse();
}

static void scan2Cb(const sensor_msgs::LaserScan::ConstPtr &msg)
{
  boost::lock_guard<boost::mutex> lock(g_mutex);
  if (!g_scan2.ranges.empty() && msg->header.stamp <= g_scan2.header.stamp) return;
  g_scan2 = *msg;
  g_have_scan2 = true;
  tryFuse();
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "lsm10_v2_double");
  ROS_INFO("Lsm10_v2_double init");
  ros::NodeHandle nh;
  ros::NodeHandle nh_private("~");
  nh_private.param<std::string>("frame_id", frame_id, "laser");
  nh_private.param<std::string>("scan_topic", scan_topic_, "/scan");
  nh_private.param<double>("lidar1_rotate", lidar1_rotate, 0);
  nh_private.param<double>("lidar2_rotate", lidar2_rotate, 0);
  nh_private.param<double>("lidar1_xoffset", lidar1_xoffset, 0);
  nh_private.param<double>("lidar2_xoffset", lidar2_xoffset, 0);
  nh_private.param<double>("lidar1_yoffset", lidar1_yoffset, 0);
  nh_private.param<double>("lidar2_yoffset", lidar2_yoffset, 0);

  ros::Subscriber sub1 = nh.subscribe<sensor_msgs::LaserScan>(
      "/scan1", 10, scan1Cb, ros::TransportHints().tcpNoDelay());
  ros::Subscriber sub2 = nh.subscribe<sensor_msgs::LaserScan>(
      "/scan2", 10, scan2Cb, ros::TransportHints().tcpNoDelay());
  g_pub = nh.advertise<sensor_msgs::LaserScan>(scan_topic_, 10);

  ros::spin();
  return 0;
}

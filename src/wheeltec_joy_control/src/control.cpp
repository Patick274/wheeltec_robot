#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Joy.h>
#include <std_msgs/Int8.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>
#include <cmath>
#include <string>
#include <vector>

// 手柄遥控节点: 底盘 + 升降柱
//
// 键位映射(全部可在 launch 中改参数):
//   左摇杆  axes[1]=前后, axes[0]=转向          (底盘)
//   右摇杆  axes[4]=线速度倍率, axes[3]=角速度倍率 (0~2倍)
//   A buttons[0]=普通转向模式, B buttons[1]=麦轮平移模式
//   十字键上/下 axes[7]      = 升降柱 升/降 (按住动, 松手停)
//   Y buttons[3] = 确认坐标(在下限位按)
//   X buttons[2] = 使能
//   LB buttons[4] = 悬空快速恢复(重锚+确认)
//   RB buttons[5] = 升降停止
//
// 发布/服务接口与 combined_keyboard.py 完全一致:
//   底盘 -> /cmd_vel_teleop (Twist, 经twist_mux仲裁)
//   升降 -> /lift/keyboard_command (Int8 心跳) + 4个服务
//   升降安全门禁(使能/确认/模式/锁存)由 lift_node 后端强制裁决,
//   本节点不复制判断, 只发命令; 被拒原因看 lift_node 日志.
//
// 心跳方式: 20Hz 定时器重发当前状态.
//   底盘: 推杆时持续发, 松手补一帧零速后沉默, twist_mux 超时让位导航.
//   升降: 按住时持续发方向, 松手补一帧 0; 后端另有0.4s超时兜底.
class WheeltecJoy
{
public:
  WheeltecJoy()
  {
    ros::NodeHandle pnh("~");
    // 底盘参数
    pnh.param<int>("axis_linear", axis_linear_, 1);
    pnh.param<int>("axis_angular", axis_angular_, 0);
    pnh.param<int>("axis_scale_linear", axis_scale_lin_, 4);
    pnh.param<int>("axis_scale_angular", axis_scale_ang_, 3);
    pnh.param<int>("btn_mode_normal", btn_mode_normal_, 0);    // A
    pnh.param<int>("btn_mode_mecanum", btn_mode_mecanum_, 1);  // B
    pnh.param<double>("vlinear", vlinear_, 0.3);
    pnh.param<double>("vangular", vangular_, 1.0);
    // 升降参数
    pnh.param<std::string>("lift_namespace", lift_ns_, "/lift");
    pnh.param<int>("axis_lift", axis_lift_, 7);        // 十字键上下; <0时改用按钮
    pnh.param<double>("lift_axis_sign", lift_axis_sign_, 1.0); // 上推为正则取1, 反了取-1
    pnh.param<int>("btn_lift_up", btn_lift_up_, 13);   // axis_lift<0时生效
    pnh.param<int>("btn_lift_down", btn_lift_down_, 14);
    pnh.param<int>("btn_lift_confirm", btn_lift_confirm_, 3);  // Y
    pnh.param<int>("btn_lift_enable", btn_lift_enable_, 2);    // X
    pnh.param<int>("btn_lift_resume", btn_lift_resume_, 4);    // LB
    pnh.param<int>("btn_lift_halt", btn_lift_halt_, 5);        // RB
    // /joy 新鲜度: 超过该时长没收到帧视为手柄掉线。
    // 要求 joy_node 的 autorepeat_rate(见joy_data.launch)明显快于该值。
    pnh.param<double>("joy_timeout", joy_timeout_, 0.5);

    // 键值数量下限: 取所有用到索引的最大值, 帧不足时整体丢弃
    need_axes_ = std::max(axis_linear_, std::max(axis_angular_,
                  std::max(axis_scale_lin_, axis_scale_ang_))) + 1;
    if (axis_lift_ >= 0)
      need_axes_ = std::max(need_axes_, (size_t)axis_lift_ + 1);
    need_buttons_ = std::max(btn_mode_normal_,
                    std::max(btn_mode_mecanum_,
                    std::max(btn_lift_confirm_,
                    std::max(btn_lift_enable_,
                    std::max(btn_lift_resume_,
                             btn_lift_halt_))))) + 1;
    if (axis_lift_ < 0)
      need_buttons_ = std::max(need_buttons_,
                      (size_t)std::max(btn_lift_up_, btn_lift_down_) + 1);

    base_pub_ = nh_.advertise<geometry_msgs::Twist>("cmd_vel", 1);
    lift_pub_ = nh_.advertise<std_msgs::Int8>(lift_ns_ + "/keyboard_command", 1);
    confirm_cli_ = nh_.serviceClient<std_srvs::Trigger>(lift_ns_ + "/confirm_keyboard_coordinates");
    enable_cli_  = nh_.serviceClient<std_srvs::SetBool>(lift_ns_ + "/enable_keyboard");
    resume_cli_  = nh_.serviceClient<std_srvs::Trigger>(lift_ns_ + "/reference_from_frame");
    halt_cli_    = nh_.serviceClient<std_srvs::Trigger>(lift_ns_ + "/keyboard_stop");
    joy_sub_ = nh_.subscribe<sensor_msgs::Joy>("joy", 10, &WheeltecJoy::joyCallback, this);
    timer_ = nh_.createTimer(ros::Duration(0.05), &WheeltecJoy::timerCallback, this);
  }

private:
  void joyCallback(const sensor_msgs::Joy::ConstPtr& joy)
  {
    last_joy_time_ = ros::Time::now();  // 任何帧都证明手柄在线, 供定时器新鲜度判断
    if (joy->axes.size() < need_axes_ || joy->buttons.size() < need_buttons_)
    {
      ROS_WARN_THROTTLE(2.0, "joy frame too small: axes=%zu(need %zu) buttons=%zu(need %zu), ignored",
                        joy->axes.size(), need_axes_, joy->buttons.size(), need_buttons_);
      return;
    }

    // ---- 底盘摇杆 -> 目标Twist(只更新状态, 由定时器统一发布) ----
    const double lin_key = joy->axes[axis_linear_];
    const double ang_key = joy->axes[axis_angular_];
    const double acce_x = joy->axes[axis_scale_lin_] + 1.0;   // 右摇杆倍率0~2
    const double acce_z = joy->axes[axis_scale_ang_] + 1.0;
    const int dir = (lin_key > 0) ? 1 : -1;  // 前进/后退, 倒车时转向反向

    double lin_x = 0.0, ang_z = 0.0;
    if (lin_key > 0) lin_x = vlinear_;
    else if (lin_key < 0) lin_x = -vlinear_;
    if (ang_key > 0) ang_z = vangular_;
    else if (ang_key < 0) ang_z = -vangular_;

    if (mec_mode_)
    {
      base_cmd_.linear.y = 0.2 * acce_z * ang_z;  // 麦轮左右平移
      base_cmd_.linear.x = lin_x * acce_x;
      base_cmd_.angular.z = 0.0;
    }
    else
    {
      base_cmd_.linear.x = lin_x * acce_x;
      base_cmd_.linear.y = 0.0;
      base_cmd_.angular.z = dir * ang_z * acce_z;
    }
    base_active_ = (std::fabs(base_cmd_.linear.x) > 1e-6) ||
                   (std::fabs(base_cmd_.linear.y) > 1e-6) ||
                   (std::fabs(base_cmd_.angular.z) > 1e-6);

    // ---- 升降方向(十字键轴或按钮, 按住生效) ----
    if (axis_lift_ >= 0)
    {
      const double v = joy->axes[axis_lift_] * lift_axis_sign_;
      lift_dir_ = (v > 0.5) ? 1 : (v < -0.5) ? -1 : 0;
    }
    else
    {
      lift_dir_ = joy->buttons[btn_lift_up_] ? 1 :
                  joy->buttons[btn_lift_down_] ? -1 : 0;
    }

    // ---- 按钮边沿触发(只在按下瞬间执行一次) ----    if (prev_buttons_.size() != joy->buttons.size())
      prev_buttons_.assign(joy->buttons.size(), 0);
    for (size_t i = 0; i < joy->buttons.size(); ++i)
    {
      if (!joy->buttons[i] || prev_buttons_[i])
        continue;  // 只看 0->1 跳变
      if ((int)i == btn_mode_normal_)
      {
        mec_mode_ = false;
        ROS_INFO("mode: normal steering");
      }
      else if ((int)i == btn_mode_mecanum_)
      {
        mec_mode_ = true;
        ROS_INFO("mode: mecanum strafe");
      }
      else if ((int)i == btn_lift_confirm_)
        callTrigger(confirm_cli_, "confirm_keyboard_coordinates");
      else if ((int)i == btn_lift_enable_)
        callEnable();
      else if ((int)i == btn_lift_resume_)
        callResume();
      else if ((int)i == btn_lift_halt_)
        callTrigger(halt_cli_, "keyboard_stop");
    }
    prev_buttons_ = joy->buttons;
  }

  void timerCallback(const ros::TimerEvent&)
  {
    // 手柄掉线防护: joy_node在设备断开后会停止一切发布(含autorepeat),
    // /joy 超过 joy_timeout_ 未更新即视为掉线, 底盘与升降一起归零,
    // 防止沿用最后一帧指令继续动作。掉线期间借助下方 was_active 各补发一帧零指令。
    if ((ros::Time::now() - last_joy_time_).toSec() > joy_timeout_)
    {
      if (base_active_ || lift_dir_ != 0)
        ROS_WARN_THROTTLE(1.0, "joy stale > %.1fs, force stop (gamepad disconnected?)", joy_timeout_);
      base_active_ = false;
      lift_dir_ = 0;
    }

    // 底盘: 推杆持续发, 松手补一帧零速后沉默
    if (base_active_ || base_was_active_)
      base_pub_.publish(base_active_ ? base_cmd_ : geometry_msgs::Twist());
    base_was_active_ = base_active_;

    // 升降: 按住持续发方向心跳, 松手补一帧0; 后端0.4s超时兜底
    if (lift_dir_ != 0 || lift_was_active_)
    {
      std_msgs::Int8 msg;
      msg.data = lift_dir_;
      lift_pub_.publish(msg);
    }
    lift_was_active_ = (lift_dir_ != 0);
  }

  void callTrigger(ros::ServiceClient& cli, const char* name)
  {
    std_srvs::Trigger srv;
    if (cli.call(srv))
      ROS_INFO("%s: %s", name, srv.response.message.c_str());
    else
      ROS_WARN("%s: call failed (lift_node not running?)", name);
  }

  void callEnable()
  {
    std_srvs::SetBool srv;
    srv.request.data = true;
    if (enable_cli_.call(srv))
      ROS_INFO("enable_keyboard: %s", srv.response.message.c_str());
    else
      ROS_WARN("enable_keyboard: call failed (lift_node not running?)");
  }

  void callResume()
  {
    // 悬空快速恢复: 重锚标定帧 -> 确认坐标, 与键盘 r 键一致
    std_srvs::Trigger anchor;
    if (!resume_cli_.call(anchor))
    {
      ROS_WARN("reference_from_frame: call failed (lift_node not running?)");
      return;
    }
    ROS_INFO("reference_from_frame: %s", anchor.response.message.c_str());
    if (!anchor.response.success &&
        anchor.response.message.find("already confirmed") == std::string::npos)
      return;
    callTrigger(confirm_cli_, "confirm_keyboard_coordinates");
  }

  ros::NodeHandle nh_;
  ros::Subscriber joy_sub_;
  ros::Publisher base_pub_, lift_pub_;
  ros::ServiceClient confirm_cli_, enable_cli_, resume_cli_, halt_cli_;
  ros::Timer timer_;

  int axis_linear_, axis_angular_, axis_scale_lin_, axis_scale_ang_;
  int btn_mode_normal_, btn_mode_mecanum_;
  double vlinear_, vangular_;
  std::string lift_ns_;
  int axis_lift_, btn_lift_up_, btn_lift_down_;
  double lift_axis_sign_;
  int btn_lift_confirm_, btn_lift_enable_, btn_lift_resume_, btn_lift_halt_;
  size_t need_axes_, need_buttons_;

  bool mec_mode_ = false;
  bool base_active_ = false, base_was_active_ = false;
  int lift_dir_ = 0;
  bool lift_was_active_ = false;
  double joy_timeout_ = 0.5;
  ros::Time last_joy_time_ = ros::Time::now();
  std::vector<int> prev_buttons_;
  geometry_msgs::Twist base_cmd_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "joy_control");
  WheeltecJoy node;
  ros::spin();
  return 0;
}

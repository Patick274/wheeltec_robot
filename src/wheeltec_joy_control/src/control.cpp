#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Joy.h>
#include <std_msgs/Int8.h>
#include <std_msgs/Time.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

// 手柄遥控节点: 底盘 + 升降柱 (2026-12-16 连续控制版)
//
// 键位映射(全部可在 launch 中改参数):
//   左摇杆  axes[1]=前后, axes[0]=转向            (底盘, 须先按RB武装)
//   右摇杆  axes[4]=线速度倍率, axes[3]=角速度倍率 (0~2倍)
//   A buttons[0]=普通转向模式(单击,延迟0.4s等第二击); 双击A=受监督收回到下限位
//     (需摇杆回中、扳机松开; 服务端门禁要求先LB失能)   B buttons[1]=麦轮平移模式
//   RT axes[5]=升降柱升, LT axes[2]=升降柱降 (扳机静息+1.0, 扣过半程生效,
//     按住连续动, 松手停; 两扳机同扣=冲突不动)
//   RB buttons[5]=一键确认坐标+使能: 底盘武装 + 升降(确认→失败自动重锚再确认→使能)
//   LB buttons[4]=停止+失能: 立即零速 → 升降停止 → 取消使能 → 底盘解除武装; 再动须按RB
//   Y  buttons[3]=单独确认坐标(RB已含, 备)
//   X 与十字键不映射。
//
// 发布/服务接口与 combined_keyboard.py 完全一致:
//   底盘 -> /cmd_vel_teleop (Twist, 经twist_mux仲裁)
//   升降 -> /lift/keyboard_command (Int8 心跳) + 5个服务
//   升降安全门禁(使能/确认/模式/锁存)由 lift_node 后端强制裁决,
//   本节点不复制判断, 只发命令; 被拒原因看 lift_node 日志.
//
// 心跳方式: 20Hz 定时器重发当前状态。
//   /joy 断流超过 joy_timeout(默认0.5s) 自动归零并要求回中(断流急停层)。
//   底盘: 武装后推杆持续发, 松手/失能补零后沉默。
//   升降: 扳机按住持续发方向, 松手/停止/失能后短时重发回中, 空闲静默。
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
    // 升降参数: RT/LT 扳机, 轴值低于阈值(默认0.0=半程)生效
    pnh.param<std::string>("lift_namespace", lift_ns_, "/lift");
    pnh.param<int>("axis_lift_up", axis_lift_up_, 5);     // RT
    pnh.param<int>("axis_lift_down", axis_lift_down_, 2); // LT
    pnh.param<double>("lift_trigger_below", lift_trigger_below_, 0.0);
    pnh.param<double>("lift_dir_sign", lift_dir_sign_, 1.0);  // 方向反了取 -1
    pnh.param<int>("btn_lift_confirm", btn_lift_confirm_, 3);  // Y
    pnh.param<int>("btn_lift_enable", btn_lift_enable_, 5);    // RB 确认+使能
    pnh.param<int>("btn_lift_disable", btn_lift_disable_, 4);  // LB 停止+失能
    pnh.param<int>("btn_lift_home", btn_lift_home_, 0);        // 双击A 收回到下限位
    pnh.param<double>("home_double_s", home_double_s_, 0.4);   // 双击窗口
    // /joy 新鲜度: 超过该时长没收到帧视为手柄掉线。
    // 要求 joy_node 的 autorepeat_rate(见joy_data.launch)明显快于该值。
    pnh.param<double>("joy_timeout", joy_timeout_, 0.5);

    for (int index : {axis_linear_, axis_angular_, axis_scale_lin_, axis_scale_ang_,
                      axis_lift_up_, axis_lift_down_, btn_mode_normal_, btn_mode_mecanum_,
                      btn_lift_confirm_, btn_lift_enable_, btn_lift_disable_, btn_lift_home_})
      if (index < 0) throw std::invalid_argument("negative joy index");
    if (!(lift_trigger_below_ > -1.0 && lift_trigger_below_ < 1.0) ||
        std::abs(lift_dir_sign_) != 1 ||
        !(home_double_s_ >= 0.2 && home_double_s_ <= 1.0) ||
        !(joy_timeout_ > 0 && joy_timeout_ <= 0.5) ||
        !(vlinear_ > 0 && vlinear_ <= 0.5) || !(vangular_ > 0 && vangular_ <= 1.0))
      throw std::invalid_argument("invalid joy mapping, speed or timeout");

    // 键值数量下限: 取所有用到索引的最大值, 帧不足时停止
    need_axes_ = (size_t)std::max(axis_linear_, std::max(axis_angular_,
                  std::max(axis_scale_lin_, std::max(axis_scale_ang_,
                  std::max(axis_lift_up_, axis_lift_down_))))) + 1;
    need_buttons_ = (size_t)std::max(btn_mode_normal_,
                    std::max(btn_mode_mecanum_,
                    std::max(btn_lift_confirm_,
                    std::max(btn_lift_enable_,
                             btn_lift_disable_)))) + 1;

    base_pub_ = nh_.advertise<geometry_msgs::Twist>("cmd_vel", 1);
    lift_pub_ = nh_.advertise<std_msgs::Int8>(lift_ns_ + "/keyboard_command", 1);
    confirm_cli_ = nh_.serviceClient<std_srvs::Trigger>(lift_ns_ + "/confirm_keyboard_coordinates");
    enable_cli_  = nh_.serviceClient<std_srvs::SetBool>(lift_ns_ + "/enable_keyboard");
    resume_cli_  = nh_.serviceClient<std_srvs::Trigger>(lift_ns_ + "/reference_from_frame");
    halt_cli_    = nh_.serviceClient<std_srvs::Trigger>(lift_ns_ + "/keyboard_stop");
    home_cli_    = nh_.serviceClient<std_srvs::Trigger>(lift_ns_ + "/home_to_lower_limit");
    keyboard_permit_ = nh_.advertise<std_msgs::Time>("/manual/keyboard_permit", 1);
    last_frame_ = ros::SteadyTime::now().toSec();
    joy_sub_ = nh_.subscribe<sensor_msgs::Joy>("joy", 1, &WheeltecJoy::joyCallback, this);
    timer_ = nh_.createWallTimer(ros::WallDuration(0.05), &WheeltecJoy::timerCallback, this);
  }

private:
  // 时间戳是短时键盘许可，零值立即撤销。只有手柄断流且结束回中补发才交还。
  void publishKeyboardPermit(bool grant)
  {
    std_msgs::Time msg;
    if (grant) msg.data = ros::Time::now();
    keyboard_permit_.publish(msg);
    granting_keyboard_ = grant;
  }

  void invalidate()
  {
    base_active_ = false;
    lift_dir_ = 0;
    pending_a_ = -1;
    need_neutral_ = true;
    publishCommands();
  }

  void joyCallback(const sensor_msgs::Joy::ConstPtr& joy)
  {
    const double now = ros::SteadyTime::now().toSec();
    // 回中也是在线。异常帧只能触发停止，不能直接把控制权交给键盘。
    last_frame_ = now;
    if (granting_keyboard_)
    {
      publishKeyboardPermit(false);
      // 留出旧键盘许可的 150 ms 有效期，再等一帧回中。LB 停止仍可用。
      handover_until_ = now + 0.2;
      need_neutral_ = true;
    }
    const double age = (ros::Time::now() - joy->header.stamp).toSec();
    if (joy->axes.size() < need_axes_ || joy->buttons.size() < need_buttons_ ||
        joy->header.stamp.isZero() || age < 0 || age > joy_timeout_ ||
        !std::all_of(joy->axes.begin(), joy->axes.end(),
                     [](float a){return std::isfinite(a) && std::abs(a) <= 1.001f;}) ||
        !std::all_of(joy->buttons.begin(), joy->buttons.end(),
                     [](int b){return b == 0 || b == 1;}))
    {
      invalidate();
      ROS_WARN_THROTTLE(2.0, "invalid or stale joy frame; return controls to neutral");
      return;
    }
    if (now - last_joy_time_ > joy_timeout_) invalidate();
    last_joy_time_ = now - age;
    if (prev_buttons_.size() != joy->buttons.size())
    {
      invalidate();
      prev_buttons_.assign(joy->buttons.size(), 0);
    }

    // ---- 底盘摇杆 -> 目标Twist(只更新状态, 由定时器统一发布) ----
    const double lin_key = joy->axes[axis_linear_];
    const double ang_key = joy->axes[axis_angular_];
    const double acce_x = std::max(0.0, std::min(2.0, joy->axes[axis_scale_lin_] + 1.0));   // 右摇杆倍率0~2
    const double acce_z = std::max(0.0, std::min(2.0, joy->axes[axis_scale_ang_] + 1.0));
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
    // 未武装(启动默认/LB失能后)底盘不出指令
    base_active_ = armed_ && ((std::fabs(base_cmd_.linear.x) > 1e-6) ||
                              (std::fabs(base_cmd_.linear.y) > 1e-6) ||
                              (std::fabs(base_cmd_.angular.z) > 1e-6));

    // ---- 升降方向(RT/LT扳机, 按住连续生效; 同扣为冲突不动) ----
    const bool rt = joy->axes[axis_lift_up_] < lift_trigger_below_;
    const bool lt = joy->axes[axis_lift_down_] < lift_trigger_below_;
    const int trig_dir = (rt == lt) ? 0 : (rt ? 1 : -1);
    lift_dir_ = armed_ ? trig_dir * (int)lift_dir_sign_ : 0;

    // LB 先发零，再停止+失能。按住期间屏蔽使能、确认、模式切换和升降方向。
    const bool disable = joy->buttons[btn_lift_disable_];
    if (disable || lift_needs_release_)
    {
      lift_needs_release_ = disable || trig_dir != 0;
      lift_dir_ = 0;
    }
    if (disable) base_active_ = false;  // 失能键当帧即停底盘
    if (need_neutral_ || disable || lift_needs_release_)
    {
      if (need_neutral_)
      {
        need_neutral_ = now < handover_until_ || lin_key != 0 || ang_key != 0 || trig_dir != 0 ||
            lift_needs_release_ || std::any_of(joy->buttons.begin(), joy->buttons.end(),
                                               [](int b){return b != 0;});
        base_active_ = false;
        lift_dir_ = 0;
      }
      const bool disable_edge = disable && !prev_buttons_[btn_lift_disable_];
      prev_buttons_ = joy->buttons;
      if (disable_edge)
      {
        publishCommands();  // 立即零速(底盘+升降)
        callTrigger(halt_cli_, "keyboard_stop");
        callDisable();
        armed_ = false;
        pending_a_ = -1;
        neutral_until_ = ros::SteadyTime::now().toSec() + 0.5;
        ROS_INFO("LB: stop + disable all; press RB to re-arm");
      }
      return;
    }
    // 扳机未松开时不同时确认或使能。
    const int services = joy->buttons[btn_lift_enable_] + joy->buttons[btn_lift_confirm_];
    if (services > 1 || (services && trig_dir))
    {
      lift_needs_release_ = true;
      lift_dir_ = 0;
      prev_buttons_ = joy->buttons;
      publishCommands();
      return;
    }
    // 按钮只在 0 -> 1 时触发。
    for (size_t i = 0; i < joy->buttons.size(); ++i)
    {
      if (!joy->buttons[i] || prev_buttons_[i])
        continue;  // 只看 0->1 跳变
      if ((int)i == btn_mode_normal_)
      {
        // A键: 单击=普通转向(延迟等第二击), 双击=受监督收回到下限位
        if (pending_a_ >= 0 && now - pending_a_ <= home_double_s_)
        {
          pending_a_ = -1;
          if (base_active_ || trig_dir)
            ROS_WARN("home needs neutral sticks and released triggers; ignored");
          else
            callTrigger(home_cli_, "home_to_lower_limit");
        }
        else
          pending_a_ = now;
      }
      else if ((int)i == btn_mode_mecanum_)
      {
        mec_mode_ = true;
        ROS_INFO("mode: mecanum strafe");
      }
      else if ((int)i == btn_lift_confirm_)
        callTriggerOk(confirm_cli_, "confirm_keyboard_coordinates");
      else if ((int)i == btn_lift_enable_)
        callConfirmEnable();
    }
    prev_buttons_ = joy->buttons;
  }

  void timerCallback(const ros::WallTimerEvent&)
  {
    const double now = ros::SteadyTime::now().toSec();
    publishKeyboardPermit(now - last_frame_ > joy_timeout_ && now >= neutral_until_
                          && !base_active_ && !lift_dir_ && !lift_was_active_);
    // 单击A的落实: 双击窗口已过仍无第二击
    if (pending_a_ >= 0 && now - pending_a_ > home_double_s_)
    {
      pending_a_ = -1;
      mec_mode_ = false;
      ROS_INFO("mode: normal steering");
    }
    // 此处只能检测 /joy 断流，不能识别接收器仍在重发旧状态的无线掉线。
    if (ros::SteadyTime::now().toSec() - last_joy_time_ > joy_timeout_)
    {
      if (base_active_ || lift_dir_ != 0)
        ROS_WARN_THROTTLE(1.0, "joy stale > %.1fs, force stop (gamepad disconnected?)", joy_timeout_);
      invalidate();
      return;
    }
    publishCommands();
  }

  void publishCommands()
  {
    // 底盘: 推杆持续发, 松手补一帧零速后沉默
    if (base_active_ || base_was_active_)
      base_pub_.publish(base_active_ ? base_cmd_ : geometry_msgs::Twist());
    base_was_active_ = base_active_;

    // 首帧零到达时轴可能仍在减速，短时重发，避免持续打断受监督收回。
    const double now = ros::SteadyTime::now().toSec();
    if (!lift_dir_ && lift_was_active_) neutral_until_ = now + 0.5;
    if (lift_dir_ != 0 || now < neutral_until_)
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

  // 成功或报"already confirmed"都视为坐标已确认。
  bool callTriggerOk(ros::ServiceClient& cli, const char* name)
  {
    std_srvs::Trigger srv;
    if (!cli.call(srv))
    {
      ROS_WARN("%s: call failed (lift_node not running?)", name);
      return false;
    }
    ROS_INFO("%s: %s", name, srv.response.message.c_str());
    return srv.response.success ||
           srv.response.message.find("already confirmed") != std::string::npos;
  }

  // RB 一键: 底盘武装 + 升降确认→(失败则重锚再确认)→使能。
  // 后端对每个服务独立裁决, 确认链失败只影响升降, 不影响底盘武装。
  void callConfirmEnable()
  {
    armed_ = true;
    ROS_INFO("base armed (RB)");
    if (callTriggerOk(confirm_cli_, "confirm_keyboard_coordinates") ||
        (callTriggerOk(resume_cli_, "reference_from_frame") &&
         callTriggerOk(confirm_cli_, "confirm_keyboard_coordinates")))
      callEnable();
    else
      ROS_WARN("lift confirm chain failed; lift stays disabled (base armed). See lift_node log.");
  }

  void callEnable()
  {
    std_srvs::SetBool srv;
    srv.request.data = true;
    if (enable_cli_.call(srv))
    {
      ROS_INFO("enable_keyboard: %s", srv.response.message.c_str());
      if (srv.response.success)
      {
        neutral_until_ = ros::SteadyTime::now().toSec() + 0.5;
        std_msgs::Int8 neutral;
        neutral.data = 0;
        lift_pub_.publish(neutral);
      }
    }
    else
      ROS_WARN("enable_keyboard: call failed (lift_node not running?)");
  }

  void callDisable()
  {
    std_srvs::SetBool srv;
    srv.request.data = false;
    if (enable_cli_.call(srv))
      ROS_INFO("enable_keyboard(false): %s", srv.response.message.c_str());
    else
      ROS_WARN("enable_keyboard(false): call failed (lift_node not running?)");
  }

  ros::NodeHandle nh_;
  ros::Subscriber joy_sub_;
  ros::Publisher base_pub_, lift_pub_, keyboard_permit_;
  bool granting_keyboard_ = false;
  double last_frame_ = 0, handover_until_ = 0;
  ros::ServiceClient confirm_cli_, enable_cli_, resume_cli_, halt_cli_, home_cli_;
  ros::WallTimer timer_;

  int axis_linear_, axis_angular_, axis_scale_lin_, axis_scale_ang_;
  int btn_mode_normal_, btn_mode_mecanum_;
  double vlinear_, vangular_;
  std::string lift_ns_;
  int axis_lift_up_, axis_lift_down_;
  double lift_trigger_below_, lift_dir_sign_;
  int btn_lift_confirm_, btn_lift_enable_, btn_lift_disable_, btn_lift_home_;
  double home_double_s_ = 0.4, pending_a_ = -1;
  size_t need_axes_, need_buttons_;

  bool mec_mode_ = false;
  bool armed_ = false;
  bool base_active_ = false, base_was_active_ = false;
  int lift_dir_ = 0;
  bool lift_was_active_ = false;
  double joy_timeout_ = 0.5;
  double last_joy_time_ = 0, neutral_until_ = 0;
  bool need_neutral_ = true, lift_needs_release_ = false;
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

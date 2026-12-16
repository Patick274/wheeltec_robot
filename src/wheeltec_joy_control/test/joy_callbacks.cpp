// Run the production callbacks with in-memory ROS transport and a controlled clock.
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <limits>
#include <iostream>
#define ROS_WARN_THROTTLE(...) ((void)0)
#define ROS_WARN(...) ((void)0)
#define ROS_INFO(...) ((void)0)
namespace geometry_msgs { struct Twist { struct Vec { double x=0,y=0,z=0; } linear,angular; }; }
namespace std_msgs { struct Int8 { int data; }; }
namespace std_srvs {
struct Trigger { struct { bool success=true; std::string message; } response; };
struct SetBool : Trigger { struct { bool data; } request; };
}
static double clock_s=1;
namespace ros {
struct Time {
  double t;
  static Time now(){ return {clock_s}; }
  Time operator-(Time other) const {return {t-other.t};}
  double toSec() const {return t;}
  bool isZero() const {return t==0;}
};
using SteadyTime=Time;
}
namespace std_msgs { struct Time {ros::Time data{0};}; }
static double keyboard_permit=-1;
namespace sensor_msgs {
struct Joy {
  using ConstPtr=std::shared_ptr<const Joy>;
  struct { ros::Time stamp; } header;
  // 默认全0: 扳机(LT/RT)阈值<0.0, 0即未扣; 真机静息为+1.0。
  std::vector<float> axes=std::vector<float>(8);
  std::vector<int> buttons=std::vector<int>(11);
};
}
static std::function<void(sensor_msgs::Joy::ConstPtr)> send;
static std::function<void()> tick;
static std::vector<std::string> calls;
static int direction=0;
static int neutrals=0;
static double speed=0, angz=0, liny=0;
namespace ros {
struct Subscriber {};
struct Publisher {
  void publish(std_msgs::Time v){keyboard_permit=v.data.toSec();}
  void publish(geometry_msgs::Twist v){speed=v.linear.x; angz=v.angular.z; liny=v.linear.y;}
  void publish(std_msgs::Int8 v){direction=v.data; if(!v.data) ++neutrals;}
};
struct ServiceClient {
  std::string name;
  template<class T> bool call(T&){calls.push_back(name); return true;}
};
struct Timer {};
struct TimerEvent {};
struct Duration { explicit Duration(double){} };
using WallTimer=Timer;
using WallTimerEvent=TimerEvent;
using WallDuration=Duration;
struct NodeHandle {
  explicit NodeHandle(const char* = ""){}
  template<class T> void param(const char*,T& v,T def){v=def;}
  template<class T> Publisher advertise(std::string,int){return {};}
  template<class T> ServiceClient serviceClient(std::string n){return {n};}
  template<class T,class F,class N> Subscriber subscribe(const char*,int,F fn,N* node){
    send=[=](sensor_msgs::Joy::ConstPtr msg){(node->*fn)(msg);}; return {};
  }
  template<class F,class N> Timer createTimer(Duration,F fn,N* node){
    tick=[=](){(node->*fn)(TimerEvent());}; return {};
  }
  template<class F,class N> Timer createWallTimer(Duration d,F fn,N* n){return createTimer(d,fn,n);}
};
void init(int,char**,const char*){}
void spin(){}
}
#define main joy_main
#include "../src/control.cpp"
#undef main

// 键位(新方案): RB=buttons[5]一键确认+使能+武装, LB=buttons[4]停止+失能,
// Y=buttons[3]单独确认, RT=axes[5]升(扣下=-1), LT=axes[2]降。底盘未武装不出指令。
int main(int argc,char** argv) {
  if(argc!=2) return 2;
  WheeltecJoy node;
  const std::string name=argv[1];
  sensor_msgs::Joy msg;
  auto frame=[&](){
    msg.header.stamp=ros::Time::now();
    send(std::make_shared<sensor_msgs::Joy>(msg));
    tick();
  };
  const std::string CONFIRM="/lift/confirm_keyboard_coordinates";
  const std::string ENABLE="/lift/enable_keyboard";
  const std::string STOP="/lift/keyboard_stop";
  if(name=="ownership"){
    tick();
    if(keyboard_permit!=0) return 1;
    clock_s+=.6; tick();
    if(keyboard_permit!=clock_s) return 2;
    // A neutral controller owns both channels before the next timer tick.
    msg.header.stamp=ros::Time::now();
    send(std::make_shared<sensor_msgs::Joy>(msg));
    if(keyboard_permit!=0) return 3;
    msg.axes[1]=1; clock_s+=.05; frame();
    if(speed!=0) return 7;
    clock_s+=.25; frame();
    if(speed!=0) return 8;
    msg.axes[1]=0;
    for(int i=0;i<25;i++){clock_s+=.05; frame(); if(keyboard_permit!=0) return 4;}
    msg.buttons[5]=1; frame(); msg.buttons[5]=0; frame();  // RB武装
    msg.axes[5]=-1; frame();                                // RT=升
    if(direction!=1) return 9;
    clock_s+=.51; tick();
    if(keyboard_permit!=0 || direction!=0) return 5;
    clock_s+=.55; tick();
    if(keyboard_permit!=clock_s) return 6;
    msg.axes.clear(); frame();
    return keyboard_permit!=0;
  }
  if(name=="startup"){
    msg.axes[1]=1; msg.axes[5]=-1; msg.buttons[5]=1; frame();
    return speed!=0 || direction!=0 || !calls.empty();
  }
  if(name=="base_disarmed"){
    frame();                    // 回中清除启动保护
    msg.axes[1]=1; frame();     // 未武装推杆不出指令
    if(speed!=0) return 1;
    msg.axes[5]=-1; frame();    // 未武装扳机不出方向
    return direction!=0;
  }
  frame();
  if(name=="enable_neutral"){
    msg.buttons[5]=1; frame();
    msg.buttons[5]=0; frame();
    return neutrals==0;
  }
  if(name=="held_enable"){
    msg.buttons[5]=1; msg.axes[5]=-1; frame(); frame();
    return direction!=0 || !calls.empty();
  }
  if(name=="conflicting"){
    msg.buttons[5]=msg.buttons[3]=1; frame();
    return !calls.empty();
  }
  if(name=="edge"){
    msg.buttons[5]=1; frame(); frame(); frame();
    msg.buttons[5]=0; frame(); msg.buttons[5]=1; frame();
    std::vector<std::string> want={CONFIRM,ENABLE,CONFIRM,ENABLE};
    return calls!=want;
  }
  if(name=="y_confirm_only"){
    msg.buttons[3]=1; frame();
    return calls!=std::vector<std::string>(1,CONFIRM);
  }
  const std::string HOME="/lift/home_to_lower_limit";
  if(name=="double_a_home"){
    // 双击A(0.3s内第二击): 调用受监督收回一次; 不误触模式切换
    msg.buttons[0]=1; frame(); msg.buttons[0]=0; frame();
    clock_s+=0.3;
    msg.buttons[0]=1; frame(); msg.buttons[0]=0; frame();
    if(std::count(calls.begin(),calls.end(),HOME)!=1) return 1;
    clock_s+=0.5; tick();
    if(std::count(calls.begin(),calls.end(),HOME)!=1) return 2;
    return 0;
  }
  // RB武装(确认+使能), 此后推杆/扳机生效
  msg.buttons[5]=1; frame(); msg.buttons[5]=0; frame();
  msg.axes[1]=1; msg.axes[5]=-1; frame();
  if(speed<=0 || direction!=1) return 3;
  if(name=="single_a_mode"){
    msg.axes[1]=0; msg.axes[5]=0; frame();      // 回中
    msg.buttons[1]=1; frame(); msg.buttons[1]=0; frame();  // B -> 麦轮
    msg.axes[0]=1; frame();                      // 转向杆: 麦轮模式走linear.y
    if(liny==0 || angz!=0) return 1;
    msg.buttons[0]=1; frame(); msg.buttons[0]=0; frame();  // 单击A
    clock_s+=0.2; tick();                        // 窗口未过, 仍是麦轮
    if(liny==0 || angz!=0) return 2;
    clock_s+=0.3; tick();                        // 窗口过, 落实普通转向(布局在下一帧刷新)
    frame();
    if(angz==0 || liny!=0) return 3;
    if(std::count(calls.begin(),calls.end(),HOME)) return 4;  // 单击不触发收回
    msg.axes[0]=0; frame();
    return 0;
  }
  if(name=="continuous"){
    // 推住+新帧 = 持续输出(已取消0.5s截止)
    for(int i=0;i<16;++i){clock_s+=0.05; frame();}
    if(speed<=0 || direction!=1) return 1;
    // 断流0.6s → 断流急停层归零并要求回中
    clock_s+=0.6; tick();
    if(speed!=0 || direction!=0) return 2;
    frame();                                   // 轴仍保持, 但需先回中
    if(speed!=0 || direction!=0) return 3;
    msg.axes[1]=0; msg.axes[5]=0; frame();
    msg.axes[1]=1; msg.axes[5]=-1; frame();
    return (speed<=0 || direction!=1) ? 4 : 0;
  }
  if(name=="release"){
    msg.axes[5]=0; frame(); clock_s+=0.1; tick();
    if(neutrals<2) return 1;
    clock_s+=1; tick(); const int count=neutrals; tick();
    return neutrals!=count;
  }
  if(name=="disconnect"){
    sensor_msgs::Joy lost;
    lost.header.stamp={0};
    send(std::make_shared<sensor_msgs::Joy>(lost));
    tick(); frame();
    return speed!=0 || direction!=0;
  }
  if(name=="short") {msg.axes.resize(2); frame();}
  else if(name=="nan") {msg.axes[1]=std::numeric_limits<float>::quiet_NaN(); frame();}
  else if(name=="late") {clock_s+=1; send(std::make_shared<sensor_msgs::Joy>(msg)); tick();}
  else if(name=="reconnect") {clock_s+=1; tick(); frame();}
  else if(name=="disable"){
    msg.buttons[4]=1; frame();                 // LB: 停止+失能
    if(direction!=0 || speed!=0) return 1;
    std::vector<std::string> want={CONFIRM,ENABLE,STOP,ENABLE};
    if(calls!=want) return 2;
    msg.buttons[4]=0; frame();
    msg.axes[5]=-1; frame();                   // 失能后扳机无效(且扳机未松,保持释放要求)
    if(direction!=0) return 3;
    msg.axes[1]=1; frame();                    // 失能后推杆无效
    if(speed!=0) return 4;
    msg.axes[1]=0; msg.axes[5]=0; frame();     // 全松,解除释放要求
    msg.buttons[5]=1; frame(); msg.buttons[5]=0; frame();  // RB重新武装
    msg.axes[1]=1; msg.axes[5]=-1; frame();
    return (speed<=0 || direction!=1) ? 5 : 0;
  }
  else if(name=="both_triggers"){
    msg.axes[2]=-1; frame();                   // LT+RT同扣=冲突不动
    if(direction!=0) return 1;
    msg.axes[2]=0; frame();                    // 松开LT, RT单独生效
    return direction!=1;
  }
  else if(name=="neutral") {
    clock_s+=1; tick(); msg.axes[1]=msg.axes[5]=0; frame();
    msg.axes[1]=1; msg.axes[5]=-1; frame();
    return speed<=0 || direction!=1;
  }
  else return 2;
  return speed!=0 || direction!=0;
}

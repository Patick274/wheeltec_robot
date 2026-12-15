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
  std::vector<float> axes=std::vector<float>(8);
  std::vector<int> buttons=std::vector<int>(11);
};
}
static std::function<void(sensor_msgs::Joy::ConstPtr)> send;
static std::function<void()> tick;
static std::vector<std::string> calls;
static int direction=0;
static int neutrals=0;
static double speed=0;
namespace ros {
struct Subscriber {};
struct Publisher {
  void publish(std_msgs::Time v){keyboard_permit=v.data.toSec();}
  void publish(geometry_msgs::Twist v){speed=v.linear.x;}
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
    msg.axes[7]=1; frame();
    if(direction!=1) return 9;
    clock_s+=.51; tick();
    if(keyboard_permit!=0 || direction!=0) return 5;
    clock_s+=.55; tick();
    if(keyboard_permit!=clock_s) return 6;
    msg.axes.clear(); frame();
    return keyboard_permit!=0;
  }
  if(name=="startup"){
    msg.axes[1]=1; msg.axes[7]=1; msg.buttons[2]=1; frame();
    return speed!=0 || direction!=0 || !calls.empty();
  }
  frame();
  if(name=="enable_neutral"){
    msg.buttons[2]=1; frame();
    msg.buttons[2]=0; frame();
    return neutrals==0;
  }
  if(name=="held_enable"){
    msg.buttons[2]=1; msg.axes[7]=1; frame(); frame();
    return direction!=0 || !calls.empty();
  }
  if(name=="conflicting"){
    msg.buttons[2]=msg.buttons[3]=1; frame();
    return !calls.empty();
  }
  if(name=="edge"){
    msg.buttons[2]=1; frame(); frame(); frame();
    msg.buttons[2]=0; frame(); msg.buttons[2]=1; frame();
    return calls!=std::vector<std::string>(2,"/lift/enable_keyboard");
  }
  msg.axes[1]=1; msg.axes[7]=1; frame();
  if(speed<=0 || direction!=1) return 3;
  if(name=="repeat"){
    // Fresh headers from autorepeat cannot extend a non-neutral movement forever.
    for(int i=0;i<16;++i){clock_s+=0.05; frame();}
    if(speed!=0 || direction!=0) return 1;
    msg.axes[1]=msg.axes[7]=0; frame();
    msg.axes[1]=msg.axes[7]=1; frame();
    return speed<=0 || direction!=1;
  }
  if(name=="release"){
    msg.axes[7]=0; frame(); clock_s+=0.1; tick();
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
  else if(name=="halt"){
    msg.buttons[2]=1; msg.buttons[5]=1; frame(); frame();
    msg.buttons[5]=0; frame();
    return direction!=0 || calls!=std::vector<std::string>(1,"/lift/keyboard_stop");
  }
  else if(name=="neutral") {
    clock_s+=1; tick(); msg.axes[1]=msg.axes[7]=0; frame();
    msg.axes[1]=msg.axes[7]=1; frame();
    return speed<=0 || direction!=1;
  }
  else return 2;
  return speed!=0 || direction!=0;
}

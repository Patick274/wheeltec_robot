// Run the production callbacks with in-memory ROS transport and a controlled clock.
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <limits>
#include <iostream>
#include <atomic>
#include <thread>
#include <chrono>
#include <mutex>
#define ROS_WARN_THROTTLE(...) ((void)0)
#define ROS_WARN(...) ((void)0)
#define ROS_INFO(...) ((void)0)
namespace geometry_msgs { struct Twist { struct Vec { double x=0,y=0,z=0; } linear,angular; }; }
namespace std_msgs { struct Int8 { int data; }; struct String {using ConstPtr=std::shared_ptr<const String>; std::string data;}; }
static std::string rejected, result;
static std::vector<bool> enable_values;
namespace std_srvs {
struct Trigger { struct { bool success=true; std::string message; } response; };
struct SetBool : Trigger { struct { bool data; } request; };
}
struct TestClock {
  std::atomic<double> value{1};
  operator double() const {return value.load();}
  void operator+=(double seconds){value.store(value.load()+seconds);}
};
static TestClock clock_s;
static std::mutex mock_mutex;
static std::vector<std::string> events;
static std::atomic<bool> block_prepare{false}, prepare_entered{false}, release_prepare{false};
namespace ros {
struct Time {
  double t;
  static Time now(){ return {clock_s}; }
  Time operator-(Time other) const {return {t-other.t};}
  double toSec() const {return t;}
  bool isZero() const {return t==0;}
};
using SteadyTime=Time; using WallTime=Time;
}
namespace std_msgs { struct Time {ros::Time data{0};}; }
static double keyboard_permit=-1;
static int joy_intents=0;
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
static std::function<void(std_msgs::String::ConstPtr)> state;
static std::string session="s1", phase="idle";
static bool parked=true, feedback=true;
static std::function<void()> tick;
static std::vector<std::string> calls;
static int direction=0;
static int neutrals=0;
static double speed=0, angz=0, liny=0;
namespace ros {
struct Subscriber {};
struct Publisher {
  std::string name;
  void publish(std_msgs::String v){std::lock_guard<std::mutex> lock(mock_mutex); result=v.data; events.push_back(v.data);}
  void publish(std_msgs::Time v){
    if(name=="/manual/keyboard_permit") keyboard_permit=v.data.toSec();
    if(name=="/manual/joy_intent") ++joy_intents;
  }
  void publish(geometry_msgs::Twist v){speed=v.linear.x; angz=v.angular.z; liny=v.linear.y;}
  void publish(std_msgs::Int8 v){direction=v.data; if(!v.data) ++neutrals;}
};
struct ServiceClient {
  std::string name;
  bool call(std_srvs::Trigger& srv){
    if (name=="/lift/prepare_manual" && block_prepare)
    {
      prepare_entered=true;
      for (int i=0; i<2000 && !release_prepare; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::lock_guard<std::mutex> lock(mock_mutex);
    calls.push_back(name); srv.response.success=name!=rejected;
    if(srv.response.success){
      if(name=="/lift/prepare_manual") phase="manual";
      if(name=="/lift/home_from_joy") phase="home";
      if(name=="/lift/interrupt_home" || name=="/lift/enable_keyboard") phase="idle";
    }
    srv.response.message=srv.response.success?"ok":"denied"; return true;
  }
  bool call(std_srvs::SetBool& srv){
    {std::lock_guard<std::mutex> lock(mock_mutex); enable_values.push_back(srv.request.data);}
    return call(static_cast<std_srvs::Trigger&>(srv));
  }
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
  template<class T> Publisher advertise(std::string name,int){return {name};}
  template<class T> ServiceClient serviceClient(std::string n){return {n};}
  template<class T,class F,class N> Subscriber subscribe(const char*,int,F fn,N* node){
    send=[=](sensor_msgs::Joy::ConstPtr msg){(node->*fn)(msg);}; return {};
  }
  template<class T,class F,class N> Subscriber subscribe(std::string,int,F fn,N* node){
    state=[=](std_msgs::String::ConstPtr msg){(node->*fn)(msg);}; return {};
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
// A/B/Y无动作，固定差速。RT=axes[5]升，LT=axes[2]降。
int main(int argc,char** argv) {
  if(argc!=2) return 2;
  const std::string name=argv[1];
  const bool asynchronous = name=="slow_rpc" || name=="slow_rpc_loss" || name=="slow_rpc_lb";
  WheeltecJoy node(asynchronous ? std::launch::async : std::launch::deferred);
  sensor_msgs::Joy msg;
  auto frame=[&](){
    std::string value;
    {std::lock_guard<std::mutex> lock(mock_mutex);
      value=session+" "+phase+(parked?" 1 ":" 0 ")+std::to_string(static_cast<double>(clock_s));}
    if(feedback) state(std::make_shared<std_msgs::String>(std_msgs::String{value}));
    msg.header.stamp=ros::Time::now();
    send(std::make_shared<sensor_msgs::Joy>(msg));
    tick();
  };
  const std::string RB="/lift/prepare_manual";
  const std::string CONFIRM="/lift/confirm_keyboard_coordinates";
  const std::string ENABLE="/lift/enable_keyboard";
  const std::string STOP="/lift/keyboard_stop";
  if(name=="nav_takeover"){
    frame(); clock_s+=.25; frame();
    if(joy_intents!=0) return 1;
    msg.axes[1]=1; frame();  // 未武装推杆也应接管自主导航。
    if(joy_intents!=1) return 2;
    msg.axes[1]=0; frame();
    msg.buttons[5]=1; frame();
    if(joy_intents!=2) return 3;
    msg.buttons[5]=0; msg.buttons[4]=1; frame();
    return joy_intents!=3;
  }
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
  if(asynchronous){
    block_prepare=true;
    msg.buttons[5]=1; frame();
    for(int i=0;i<1000 && !prepare_entered;++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if(!prepare_entered){release_prepare=true;return 1;}
    msg.buttons[5]=0;
    if(name=="slow_rpc_loss"){
      clock_s+=.6; tick();
      if(keyboard_permit!=0){release_prepare=true;return 2;}
    } else {
      for(int i=0;i<14;++i){clock_s+=.05;frame();}
      std::lock_guard<std::mutex> lock(mock_mutex);
      if(std::find(events.begin(),events.end(),"joy_stream timeout disarmed")!=events.end()){
        release_prepare=true;return 3;
      }
    }
    if(name=="slow_rpc_lb"){msg.buttons[4]=1;frame();msg.buttons[4]=0;frame();}
    release_prepare=true;
    for(int i=0;i<200;++i){
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      frame();
      if(name=="slow_rpc" && neutrals>0) break;
      if(name=="slow_rpc_loss"){
        std::lock_guard<std::mutex> lock(mock_mutex);
        if(std::find(calls.begin(),calls.end(),"/lift/stop")!=calls.end()) break;
      }
      if(name=="slow_rpc_lb"){
        std::lock_guard<std::mutex> lock(mock_mutex);
        if(std::find(enable_values.begin(),enable_values.end(),false)!=enable_values.end() &&
           phase=="idle" && result.find("lift_disable accepted")!=std::string::npos) break;
      }
    }
    if(name=="slow_rpc_lb") {
      for(int i=0;i<10;++i){std::this_thread::sleep_for(std::chrono::milliseconds(2));frame();}
    }
    msg.axes[1]=1; msg.axes[5]=-1; frame();
    if(name=="slow_rpc") return speed<=0 || direction!=1;
    if(name=="slow_rpc_lb") return speed<=0 || direction!=0;
    std::lock_guard<std::mutex> lock(mock_mutex);
    return speed!=0 || direction!=0 || std::count(calls.begin(),calls.end(),"/lift/stop")!=1;
  }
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
    msg.buttons[5]=msg.buttons[4]=1; frame();
    return std::count(calls.begin(),calls.end(),RB)!=0;
  }
  if(name=="edge"){
    msg.buttons[5]=1; frame(); frame(); frame();
    msg.buttons[5]=0; frame(); msg.buttons[5]=1; frame();
    std::vector<std::string> want={RB,RB};
    return calls!=want;
  }
  if(name=="unused_buttons"){
    msg.buttons[0]=msg.buttons[1]=msg.buttons[3]=1; frame();
    if(!calls.empty()) return 1;
    msg.buttons[5]=1; frame();
    return calls!=std::vector<std::string>{RB};
  }
  auto settle=[&](){for(int i=0;i<12;++i){clock_s+=.05; frame();}};
  const std::string HOME="/lift/home_from_joy";
  auto press=[&](int key){msg.buttons[key]=1; frame(); msg.buttons[key]=0; frame();};
  if(name=="lb_settling"){
    press(5); press(4); phase="settling"; frame();
    msg.axes[1]=1; msg.axes[5]=-1; frame();
    if(speed<=0 || direction!=0) return 1;
    msg.axes[1]=msg.axes[5]=0; phase="idle"; frame();
    press(5); msg.axes[1]=1; msg.axes[5]=-1; frame();
    return speed<=0 || direction!=1;
  }
  if(name=="lb_fast" || name=="lb_cancel" || name=="lb_wait_loss"){
    press(5); press(4); parked=false; press(4);
    settle();
    if(std::count(calls.begin(),calls.end(),HOME)) return 1;
    if(name=="lb_cancel") press(5);
    if(name=="lb_wait_loss"){clock_s+=.55; tick();}
    parked=true; settle();
    return std::count(calls.begin(),calls.end(),HOME)!=(name=="lb_fast" ? 1 : 0);
  }
  if(name=="session" || name=="feedback_lost" || name=="external_home"){
    press(5); msg.axes[1]=1; msg.axes[5]=-1; frame();
    if(name=="session") session="s2";
    if(name=="feedback_lost"){feedback=false; settle(); settle();}
    if(name=="external_home"){phase="home"; direction=0;} // 检查本帧没有再发旧方向
    frame();
    if(speed || direction) return 1;
    feedback=true; msg.axes[1]=msg.axes[5]=0; frame(); press(5);
    msg.axes[1]=1; msg.axes[5]=-1; frame();
    return speed<=0 || direction!=1;
  }
  if(name=="home_done"){
    press(5); press(4); settle(); press(4);
    if(phase!="home") return 1;
    clock_s+=.05; phase="idle"; frame(); calls.clear(); press(5);
    return calls!=std::vector<std::string>{RB};
  }
  if(name=="confirm_rejected"){
    rejected=RB; press(5); msg.axes[5]=-1; frame();
    return calls!=std::vector<std::string>{RB} || direction || result.find("denied")==std::string::npos;
  }
  if(name=="lb_result"){
    press(5); rejected=ENABLE; press(4);
    if(enable_values!=std::vector<bool>{false} || result.find("denied")==std::string::npos ||
       result.find("unconfirmed")==std::string::npos) return 1;
    msg.axes[5]=-1; frame(); if(direction) return 2;
    msg.axes[5]=0; frame(); rejected.clear(); press(4); press(5);
    msg.axes[5]=-1; frame();
    return direction!=1;
  }
  if(name=="lb_link"){
    press(5); press(4);
    for(int i=0;i<15;++i){clock_s+=.05; frame();}
    if(result.find("lift_disable accepted")==std::string::npos || keyboard_permit>0) return 1;
    clock_s+=.6; tick();
    if(result!="joy_stream timeout armed" || keyboard_permit<=0) return 2;
    msg.axes[5]=-1; frame();
    if(result!="joy_stream online armed" || direction || keyboard_permit>0) return 3;
    clock_s+=.25; msg.axes[5]=0; frame(); msg.axes[5]=-1; frame();
    if(direction) return 4;
    msg.axes[5]=0; frame(); press(5); msg.axes[5]=-1; frame();
    return direction!=1;
  }
  if(name=="rb_retry"){
    press(5); rejected=RB; press(5);
    msg.axes[1]=1; msg.axes[5]=-1; frame();
    return speed!=0 || direction!=0;
  }
  if(name=="lb_home" || name=="home_held" || name=="home_armed" ||
     name=="home_interrupt" || name=="home_interrupt_rejected" || name=="home_interrupt_held" || name=="home_lost" ||
     name=="lb_held" || name=="lb_disable_rejected" || name=="lb_confirm_rejected" || name=="home_no_zero"){
    if(name=="home_armed"){
      press(4); settle(); press(4);
      return std::count(calls.begin(),calls.end(),HOME)!=1;
    }
    press(5);
    if(name=="lb_disable_rejected") rejected=ENABLE;
    press(4);
    if(name=="lb_held"){
      settle(); msg.buttons[4]=1; frame(); frame(); frame();
      return std::count(calls.begin(),calls.end(),HOME)!=1;
    }
    settle();
    if(name=="home_held") msg.axes[1]=1;
    if(name=="lb_confirm_rejected") rejected=CONFIRM;
    press(4);
    const int homes=std::count(calls.begin(),calls.end(),HOME);
    if(name=="home_held" || name=="lb_disable_rejected" || name=="lb_confirm_rejected") return homes!=0;
    if(std::count(calls.begin(),calls.end(),CONFIRM)!=1) return 6;
    if(homes!=1) return 1;
    if(name=="home_lost"){
      clock_s+=.6; tick(); tick();
      return std::count(calls.begin(),calls.end(),"/lift/stop")!=1 || direction || speed;
    }
    if(name=="home_no_zero"){
      const int n=neutrals;
      for(int i=0;i<20;++i){clock_s+=.05; frame();}
      return neutrals!=n;
    }
    msg.axes[1]=1; msg.axes[5]=-1; frame();
    if(speed || direction) return 2;
    if(name=="home_interrupt_held"){
      calls.clear(); press(5);
      if(calls!=std::vector<std::string>{"/lift/interrupt_home"} || speed || direction) return 5;
      msg.axes[1]=msg.axes[5]=0; frame(); press(5);
      msg.axes[1]=1; msg.axes[5]=-1; frame();
      return speed<=0 || direction!=1;
    }
    msg.axes[1]=msg.axes[5]=0; frame();
    if(name=="home_interrupt" || name=="home_interrupt_rejected"){
      if(name=="home_interrupt_rejected") rejected="/lift/interrupt_home";
      calls.clear(); press(5);
      if(calls.empty() || calls[0]!="/lift/interrupt_home") return 3;
      if(name=="home_interrupt_rejected"){
        msg.axes[1]=1; msg.axes[5]=-1; frame();
        return calls.size()!=1 || speed || direction;
      }
      if(calls!=std::vector<std::string>{"/lift/interrupt_home",RB}) return 4;
      msg.axes[1]=1; msg.axes[5]=-1; frame();
      return speed<=0 || direction!=1;
    }
    return 0;
  }
  // RB武装(确认+使能), 此后推杆/扳机生效
  msg.buttons[5]=1; frame(); msg.buttons[5]=0; frame();
  msg.axes[1]=1; msg.axes[5]=-1; frame();
  if(speed<=0 || direction!=1) return 3;
  if(name=="fixed_diff"){
    msg.axes[5]=0; msg.axes[1]=0; msg.axes[0]=1; frame();
    if(speed!=0 || liny!=0 || angz<=0) return 21;
    const double full=angz;
    msg.axes[0]=-1; frame();
    if(speed!=0 || liny!=0 || angz!=-full) return 22;
    msg.axes[0]=0.5; msg.axes[1]=-0.5; frame();
    if(speed>=0 || liny!=0 || angz!=full/2) return 23;
    const double half_back=speed;
    msg.axes[1]=1; msg.axes[0]=1; frame();
    if(speed!=-2*half_back || angz!=full) return 24;
    const size_t before=calls.size();
    for(int key : {0,1,3}){
      press(key);
      if(liny!=0 || angz==0 || speed<=0) return 1;
    }
    return calls.size()!=before;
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
    std::vector<std::string> want={RB,STOP,ENABLE};
    if(calls!=want) return 2;
    msg.buttons[4]=0; frame();
    msg.axes[5]=-1; frame();                   // 失能后扳机无效(且扳机未松,保持释放要求)
    if(direction!=0) return 3;
    msg.axes[1]=1; frame();                    // 失能后推杆无效
    if(speed<=0) return 4;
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
    clock_s+=1;
    state(std::make_shared<std_msgs::String>(std_msgs::String{"s1 manual 1 "+std::to_string(clock_s)}));
    tick(); msg.axes[1]=msg.axes[5]=0; frame();
    msg.axes[1]=1; msg.axes[5]=-1; frame();
    return speed<=0 || direction!=1;
  }
  else return 2;
  return speed!=0 || direction!=0;
}

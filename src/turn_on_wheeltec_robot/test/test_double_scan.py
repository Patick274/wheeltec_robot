"""Compile the actual C++ fusion callbacks with ROS transport replaced by a counter."""
import tempfile
import unittest
import subprocess
import shutil
from pathlib import Path


class DoubleScan(unittest.TestCase):
    @unittest.skipUnless(shutil.which('g++'), 'g++ needed')
    def test_each_input_consumed_once(self):
        cpp = (Path(__file__).resolve().parents[2] / 'lsm10_v2/src/lsm10_double.cpp').read_text(encoding='utf8')
        body = cpp[cpp.index('#ifndef DEG2RAD'):cpp.index('int main(')]
        stubs = """
#define _USE_MATH_DEFINES
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>
#include <string>
namespace boost { struct mutex {}; template<class T> struct lock_guard { explicit lock_guard(T&){} }; }
namespace sensor_msgs {
struct Stamp {
  double value=0;
  Stamp& operator=(double t) {value=t;return *this;}
  Stamp& operator+=(double t) {value+=t;return *this;}
  double toSec() const {return value;}
  bool operator<(Stamp other) const {return value<other.value;}
  bool operator<=(Stamp other) const {return value<=other.value;}
};
struct LaserScan {
  using ConstPtr=const LaserScan*;
  struct {Stamp stamp;std::string frame_id;} header;
  double angle_increment=1,angle_min=-3,angle_max=3,range_min=0.1,range_max=12,scan_time=0.05,time_increment=0;
  std::vector<float> ranges={1,2,3,4,5,6},intensities={1,1,1,1,1,1};
};}
namespace ros { struct Publisher {int n=0;void publish(const sensor_msgs::LaserScan&){++n;}}; }
"""
        cases = """
int main(){
  sensor_msgs::LaserScan a,b;
  a.header.stamp=b.header.stamp=1;
  scan1Cb(&a); scan2Cb(&b);
  if(g_pub.n!=1) return 1;
  a.header.stamp+=0.05; scan1Cb(&a); scan1Cb(&a);
  if(g_pub.n!=1) return 2;
  scan2Cb(&b); if(g_pub.n!=1) return 3;
  b.header.stamp+=0.05; b.intensities.clear(); scan2Cb(&b);
  if(g_pub.n!=2) return 4;
  a.header.stamp+=0.05; b.header.stamp+=0.05;
  b.ranges.assign(6,std::numeric_limits<float>::infinity());
  scan1Cb(&a); scan2Cb(&b);
  if(g_pub.n!=2) return 5;
  b.ranges.assign(6,1.f);
  a.header.stamp+=0.05; scan1Cb(&a);
  b.header.stamp+=0.5; scan2Cb(&b);
  if(g_pub.n!=2) return 6;
  a.header.stamp=b.header.stamp; scan1Cb(&a);
  return g_pub.n!=3;
}
"""
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / 'check.exe'
            subprocess.run(['g++','-std=c++11','-x','c++','-','-o',str(exe)],
                           input=(stubs+body+cases).encode(), check=True, timeout=30)
            self.assertEqual(subprocess.run([str(exe)], timeout=5).returncode, 0)

    @unittest.skipUnless(shutil.which('g++'), 'g++ needed')
    def test_packet_stream_and_fixed_angles(self):
        include = Path(__file__).resolve().parents[2] / 'lsm10_v2/include'
        cases = r'''
#include "lsm10_v2/scan_packet.h"
int main() {
  ls::DistancePacket packet{}, result{};
  packet[0]=0xA5; packet[1]=0x5A; packet[4]=1;
  // Sample 1 is no return and sample 2 still belongs to its original bin.
  packet[6]=0x03; packet[7]=0xE8; packet[8]=0xFF; packet[9]=0xFF;
  packet[10]=0x07; packet[11]=0xD0;
  ls::PacketStream stream;
  stream.append("\x00\x33", 2);
  const char* bytes=reinterpret_cast<const char*>(packet.data());
  stream.append(bytes,1);
  if(stream.next(result)) return 1;
  stream.append(bytes+1,17);
  if(stream.next(result)) return 2;
  stream.append(bytes+18,72);
  if(!stream.next(result) || result!=packet || stream.next(result)) return 3;
  if(ls::word(result,8)!=0xFFFF || ls::word(result,10)!=2000) return 4;
  if(ls::scan_index(0,0)!=0 || ls::scan_index(0,1)!=1007 || ls::scan_index(0,2)!=1006) return 5;
  if(ls::scan_index(15,0)!=966 || ls::scan_index(345,41)!=1) return 6;
  std::array<bool,ls::samples_per_scan> seen{};
  for(int sector=0;sector<24;++sector) for(int ray=0;ray<42;++ray) {
    const int index=ls::scan_index(sector*15,ray);
    if(index<0 || index>=ls::samples_per_scan || seen[index]) return 7;
    seen[index]=true;
  }
  return 0;
}
'''
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / 'packet.exe'
            subprocess.run(['g++', '-std=c++11', '-I', str(include), '-x', 'c++', '-', '-o', str(exe)],
                           input=cases.encode(), check=True, timeout=30)
            self.assertEqual(subprocess.run([str(exe)], timeout=5).returncode, 0)

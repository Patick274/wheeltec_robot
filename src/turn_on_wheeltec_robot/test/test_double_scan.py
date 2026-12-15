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
struct LaserScan {
  using ConstPtr=const LaserScan*;
  struct {double stamp=0;std::string frame_id;} header;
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
  return g_pub.n!=2;
}
"""
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / 'check.exe'
            subprocess.run(['g++','-std=c++11','-x','c++','-','-o',str(exe)],
                           input=(stubs+body+cases).encode(), check=True, timeout=30)
            self.assertEqual(subprocess.run([str(exe)], timeout=5).returncode, 0)

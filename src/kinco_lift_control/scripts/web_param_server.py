#!/usr/bin/env python3
"""Web调参界面:手机/电脑浏览器访问 http://<jetson_ip>:8088.

零依赖(标准库http.server),仅局域网使用(无认证).
GET / 页面, GET /api/state 当前参数+锁定状态, POST /api/lift 升降速度区, POST /api/base 底盘速度.
升降持久化由lift服务端写回lift.yaml;底盘set_param后combined_keyboard自动写base_speeds.yaml.
"""
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rospy
from std_msgs.msg import String
from kinco_lift_control.srv import UpdateSpeedZones
from kinco_lift.teleop import SpeedZones

HTML = """<!DOCTYPE html>
<html lang="zh">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>升降柱+底盘 参数设置</title>
<style>
body{font-family:sans-serif;margin:12px;background:#1b1f24;color:#e6edf3;max-width:640px}
h2{font-size:1.1em}
.card{background:#242a31;border-radius:8px;padding:10px 12px;margin:8px 0}
.row{display:flex;align-items:center;gap:8px;margin:10px 0}
label{flex:0 0 11em;font-size:.9em}
input[type=range]{flex:1}
input[type=number]{width:6.5em;font-size:1em;background:#0d1117;color:#e6edf3;border:1px solid #444;border-radius:4px;padding:2px 4px}
button{font-size:1.05em;padding:8px 22px;border:none;border-radius:6px;background:#238636;color:#fff;cursor:pointer}
button:disabled{background:#555;cursor:not-allowed}
#status{font-size:.9em;padding:6px 8px;border-radius:6px;background:#0d1117}
#status.lock{color:#f0883e}#status.ok{color:#3fb950}
#msg{min-height:1.4em;font-size:.9em;color:#f0883e}
.unit{font-size:.8em;color:#8b949e;width:3.5em}
</style>
</head>
<body>
<h2>升降柱 + 底盘 参数设置</h2>
<div id="status">加载中…</div>
<div class="card">
<h2>升降速度区 <span style="font-size:.7em;color:#8b949e">(锁定/使能中禁止保存)</span></h2>
<div class="row"><label>快速 cruise</label><input type="range" id="fast_r" min="10" max="1000" step="10" oninput="sync('fast',this.value)"><input type="number" id="fast" step="10" oninput="sync('fast_r',this.value);dirty()"><span class="unit">rpm</span></div>
<div class="row"><label>慢速 approach</label><input type="range" id="slow_r" min="1" max="1000" step="1" oninput="sync('slow',this.value)"><input type="number" id="slow" step="1" oninput="sync('slow_r',this.value);dirty()"><span class="unit">rpm</span></div>
<div class="row"><label>上行降速距上限位</label><input type="range" id="up_r" min="1" max="500" step="0.5" oninput="sync('up',this.value)"><input type="number" id="up" step="0.5" oninput="sync('up_r',this.value);dirty()"><span class="unit">mm</span></div>
<div class="row"><label>下行降速距下限位</label><input type="range" id="down_r" min="1" max="500" step="0.5" oninput="sync('down',this.value)"><input type="number" id="down" step="0.5" oninput="sync('down_r',this.value);dirty()"><span class="unit">mm</span></div>
<div class="row"><label>停止余量</label><input type="range" id="margin_r" min="0.5" max="100" step="0.5" oninput="sync('margin',this.value)"><input type="number" id="margin" step="0.5" oninput="sync('margin_r',this.value);dirty()"><span class="unit">mm</span></div>
<div class="row"><button id="saveLift" onclick="saveLift()">保存升降速度区</button></div>
</div>
<div class="card">
<h2>底盘速度</h2>
<div class="row"><label>线速度 linear</label><input type="range" id="lin_r" min="0.01" max="1.0" step="0.01" oninput="sync('lin',this.value)"><input type="number" id="lin" step="0.01" oninput="sync('lin_r',this.value);dirty()"><span class="unit">m/s</span></div>
<div class="row"><label>角速度 angular</label><input type="range" id="ang_r" min="0.01" max="2.0" step="0.01" oninput="sync('ang',this.value)"><input type="number" id="ang" step="0.01" oninput="sync('ang_r',this.value);dirty()"><span class="unit">rad/s</span></div>
<div class="row"><button onclick="saveBase()">保存底盘速度</button></div>
</div>
<div id="msg"></div>
<script>
let st=null, edited=false;
function sync(a,v){document.getElementById(a).value=v; edited=true;}
function dirty(){edited=true;}
function v(id){return parseFloat(document.getElementById(id).value);}
function set(id,x){document.getElementById(id).value=x; const r=document.getElementById(id+'_r'); if(r) r.value=x;}
async function poll(){
  try{
    const r=await fetch('/api/state'); st=await r.json();
    const el=document.getElementById('status');
    if(st.error){el.textContent='lift节点未启动: '+st.error; el.className=''; return;}
    el.textContent=(st.locked?'[锁定:'+st.lock_reason+'] ':'[可编辑] ')+
      'enabled='+st.enabled+' busy='+st.busy+' vel='+st.vel_rpm.toFixed(1)+'rpm pos='+(st.position_mm==null?'?':st.position_mm.toFixed(1))+'mm';
    el.className=st.locked?'lock':'ok';
    document.getElementById('saveLift').disabled=st.locked;
    if(!edited){
      set('fast',st.fast); set('slow',st.slow); set('up',st.up_mm); set('down',st.down_mm);
      set('margin',st.margin); set('lin',st.base_linear); set('ang',st.base_angular);
    }
  }catch(e){document.getElementById('status').textContent='连接失败: '+e;}
}
async function post(url,body){
  const r=await fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  return await r.json();
}
async function saveLift(){
  const res=await post('/api/lift',{fast:v('fast'),slow:v('slow'),up_mm:v('up'),down_mm:v('down'),margin:v('margin')});
  document.getElementById('msg').textContent=(res.success?'已热更新并持久化':'拒绝: '+res.message);
  if(res.success) edited=false;
}
async function saveBase(){
  const res=await post('/api/base',{linear:v('lin'),angular:v('ang')});
  document.getElementById('msg').textContent=(res.success?'底盘已保存(约1s生效,yaml自动持久化)':'拒绝: '+res.message);
  if(res.success) edited=false;
}
setInterval(poll,1000); poll();
</script>
</body>
</html>
"""


class WebTuner:
    LIFT_NS = '/lift'
    BASE_NS = '/combined_keyboard'

    def __init__(self):
        self.status, self.status_time = {}, None
        self.sub = rospy.Subscriber(self.LIFT_NS + '/status', String, self.status_cb, queue_size=1)
        self.update_srv = rospy.ServiceProxy(self.LIFT_NS + '/update_speed_zones', UpdateSpeedZones)

    def status_cb(self, msg):
        try:
            state = json.loads(msg.data)
            if isinstance(state, dict):
                self.status, self.status_time = state, time.monotonic()
        except (ValueError, TypeError):
            pass

    def fresh(self):
        return self.status_time is not None and time.monotonic() - self.status_time <= 0.75

    def lock_reason(self):
        if not self.fresh():
            return None
        s = self.status
        for key in ('enabled', 'busy', 'stop_latched', 'recovering'):
            if s.get(key):
                return key
        if s.get('upper_escape_phase'):
            return 'upper_escape'
        return None

    def read_params(self):
        """每次实时读rosparam,保证与lift服务端persist后的最新值一致."""
        g = lambda key: rospy.get_param(self.LIFT_NS + '/' + key)
        counts = float(g('encoder_counts_per_rev'))
        mm_rev = float(g('mm_per_motor_rev'))
        return {
            'fast': float(g('keyboard_cruise_rpm')),
            'slow': float(g('keyboard_approach_rpm')),
            'up_slow': int(g('keyboard_up_slow_counts')),
            'down_slow': int(g('keyboard_down_slow_counts')),
            'margin': float(g('keyboard_stop_margin_mm')),
            'lower': int(g('keyboard_lower_position_counts')),
            'upper': int(g('keyboard_upper_position_counts')),
            'counts': counts,
            'mm_rev': mm_rev,
            'direction': int(rospy.get_param(self.LIFT_NS + '/up_direction', 1)),
            'max_rpm': float(rospy.get_param(self.LIFT_NS + '/max_motor_rpm', 1000.0)),
            'max_speed': float(rospy.get_param(self.LIFT_NS + '/max_speed_mm_s', 37.5)),
            'base_linear': float(rospy.get_param(self.BASE_NS + '/base_linear_speed', 0.15)),
            'base_angular': float(rospy.get_param(self.BASE_NS + '/base_angular_speed', 0.25)),
        }

    def api_state(self):
        try:
            p = self.read_params()
        except (rospy.ROSException, KeyError, TypeError, ValueError) as exc:
            return {'error': str(exc)}
        per_mm = p['counts'] / p['mm_rev']
        s = self.status if self.fresh() else {}
        vel_rpm = s.get('velocity_raw', 0) * 1875.0 / (512.0 * p['counts']) if p['counts'] else 0
        lock = self.lock_reason()
        return {
            'fast': p['fast'], 'slow': p['slow'],
            'up_mm': round((p['upper'] - p['up_slow']) / per_mm, 1),
            'down_mm': round((p['down_slow'] - p['lower']) / per_mm, 1),
            'margin': p['margin'],
            'base_linear': p['base_linear'], 'base_angular': p['base_angular'],
            'locked': bool(lock), 'lock_reason': lock or '',
            'enabled': bool(s.get('enabled')), 'busy': bool(s.get('busy')),
            'vel_rpm': vel_rpm, 'position_mm': s.get('position_mm'),
        }

    def api_lift(self, data):
        try:
            fast = float(data['fast'])
            slow = float(data['slow'])
            up_mm = float(data['up_mm'])
            down_mm = float(data['down_mm'])
            margin = float(data['margin'])
        except (KeyError, TypeError, ValueError):
            return {'success': False, 'message': '参数缺失或不是数值.'}
        if not all(math.isfinite(x) and x > 0 for x in (fast, slow, up_mm, down_mm, margin)):
            return {'success': False, 'message': '所有参数必须是正数.'}
        lock = self.lock_reason()
        if lock:
            return {'success': False, 'message': '升降柱处于%s状态;先停止并取消使能.' % lock}
        p = self.read_params()
        per_mm = p['counts'] / p['mm_rev']
        up_slow = int(p['upper'] - round(up_mm * per_mm))
        down_slow = int(p['lower'] + round(down_mm * per_mm))
        try:
            zones = SpeedZones({
                'keyboard_lower_position_counts': p['lower'],
                'keyboard_upper_position_counts': p['upper'],
                'keyboard_down_slow_counts': down_slow,
                'keyboard_up_slow_counts': up_slow,
                'keyboard_cruise_rpm': fast,
                'keyboard_approach_rpm': slow,
                'keyboard_stop_margin_mm': margin,
            }, p['counts'], p['mm_rev'], p['direction'])
        except (ValueError, OverflowError) as exc:
            return {'success': False, 'message': '本地校验失败: %s' % exc}
        if zones.fast > p['max_rpm'] or zones.fast * p['mm_rev'] / 60 > p['max_speed']:
            return {'success': False, 'message': '快速超过上限 %.4g rpm (%.4g mm/s).' % (p['max_rpm'], p['max_speed'])}
        try:
            resp = self.update_srv(fast, slow, up_slow, down_slow, margin)
        except rospy.ServiceException as exc:
            return {'success': False, 'message': 'update_speed_zones服务不可用: %s' % exc}
        return {'success': bool(resp.success), 'message': resp.message}

    def api_base(self, data):
        try:
            linear = float(data['linear'])
            angular = float(data['angular'])
        except (KeyError, TypeError, ValueError):
            return {'success': False, 'message': '参数缺失或不是数值.'}
        if not (math.isfinite(linear) and math.isfinite(angular) and
                0.01 <= linear <= 1.0 and 0.01 <= angular <= 2.0):
            return {'success': False, 'message': '线速度0.01-1.0 m/s,角速度0.01-2.0 rad/s.'}
        rospy.set_param(self.BASE_NS + '/base_linear_speed', round(linear, 4))
        rospy.set_param(self.BASE_NS + '/base_angular_speed', round(angular, 4))
        return {'success': True, 'message': 'saved'}


class Handler(BaseHTTPRequestHandler):
    server_version = 'LiftParamWeb/1.0'

    def log_message(self, fmt, *args):
        pass  # 浏览器轮询太频繁,不打日志

    def _send(self, body, ctype, code=200):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send(json.dumps(obj).encode('utf-8'), 'application/json; charset=utf-8', code)

    def do_GET(self):
        if self.path == '/':
            self._send(HTML.encode('utf-8'), 'text/html; charset=utf-8')
        elif self.path == '/api/state':
            self._json(self.server.tuner.api_state())
        else:
            self._json({'error': 'not found'}, 404)

    def do_POST(self):
        try:
            length = int(self.headers.get('Content-Length') or 0)
            data = json.loads(self.rfile.read(length) or b'{}')
        except (ValueError, OverflowError):
            return self._json({'success': False, 'message': 'bad json'}, 400)
        tuner = self.server.tuner
        if self.path == '/api/lift':
            self._json(tuner.api_lift(data))
        elif self.path == '/api/base':
            self._json(tuner.api_base(data))
        else:
            self._json({'error': 'not found'}, 404)


def main():
    rospy.init_node('web_param_server')
    tuner = WebTuner()
    port = int(rospy.get_param('~port', 8088))
    bind = rospy.get_param('~bind', '0.0.0.0')
    httpd = ThreadingHTTPServer((bind, port), Handler)
    httpd.tuner = tuner
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    rospy.logwarn('Web param tuner at http://%s:%d (LAN only, no auth).', bind, port)
    rospy.on_shutdown(httpd.shutdown)
    rospy.spin()


if __name__ == '__main__':
    try:
        main()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        pass
    except OSError as exc:
        raise SystemExit('Web param server failed to bind: %s' % exc)

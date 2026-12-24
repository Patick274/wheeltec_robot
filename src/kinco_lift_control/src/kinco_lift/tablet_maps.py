"""Map snapshots and strictly local launch groups for the PHM tablet."""
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import tempfile
import threading
import time
from array import array

from PIL import Image


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Snapshot:
    # Map-server trinary thresholds; row 0 of the ROS grid is the lower edge.
    table = bytes(254 if i <= 25 else 0 if 65 <= i <= 100 else 205 for i in range(256))

    def __init__(self, msg):
        info = msg.info
        w, h, r = info.width, info.height, info.resolution
        pos = info.origin.position
        self.origin = (pos.x, pos.y, yaw(info.origin.orientation))
        if (msg.header.frame_id.strip('/') != 'map' or not 0 < w*h <= 16000000
                or len(msg.data) != w*h or not math.isfinite(r) or r <= 0
                or not all(map(math.isfinite, self.origin))):
            raise ValueError('无效的 /map 栅格、坐标系或分辨率')
        raw = array('b', msg.data).tobytes().translate(self.table)
        self.image = Image.frombytes('L', (w, h), raw).transpose(Image.FLIP_TOP_BOTTOM)
        self.meta = dict(width=w, height=h, resolution=r, origin=self.origin)
        self.meta['revision'] = hashlib.sha256(str(self.meta).encode()+raw).hexdigest()[:20]
        self.png = None

    def render(self):
        if self.png is None:
            output = io.BytesIO()
            self.image.save(output, format='PNG', compress_level=2)
            self.png = output.getvalue()
        return self.png

    def validate_pose(self, data):
        if self.meta['revision'] != data.get('revision'):
            raise ValueError('地图已更新，请重新选点')
        x, y, angle = (float(data[k]) for k in ('x', 'y', 'yaw'))
        if not all(map(math.isfinite, (x, y, angle))):
            raise ValueError('坐标无效')
        ox, oy, a = self.origin
        c, s, r = math.cos(a), math.sin(a), self.meta['resolution']
        i = math.floor(((x-ox)*c+(y-oy)*s)/r)
        j = math.floor((-(x-ox)*s+(y-oy)*c)/r)
        w, h = self.image.size
        if not (0 <= i < w and 0 <= j < h and self.image.getpixel((i, h-1-j)) == 254):
            raise ValueError('请在地图已知空白区域选点')
        return x, y, angle

    def save(self, root, name):
        dest = map_path(root, name).parent
        if dest.exists():
            raise ValueError('地图重名，请修改名称')
        if not self.image.histogram()[254]:
            raise ValueError('地图尚无已知空白区域')
        tmp = Path(tempfile.mkdtemp(dir=str(root), prefix='.writing-'))
        try:
            self.image.save(str(tmp/'map.pgm'), format='PPM')
            config = dict(image='map.pgm', resolution=self.meta['resolution'],
                          origin=list(self.origin), negate=0, occupied_thresh=.65, free_thresh=.196)
            # YAML flow mapping, compatible with map_server.
            (tmp/'map.yaml').write_text(json.dumps(config)+'\n', encoding='ascii')
            tmp.rename(dest)
        finally:
            if tmp.exists():
                shutil.rmtree(tmp)
        return name


def map_path(root, name):
    if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z0-9_\-\u4e00-\u9fff]{1,48}', name):
        raise ValueError('地图名仅限 1–48 位中英文、数字、短横线或下划线')
    path = root/name/'map.yaml'
    if path.parent.is_symlink() or path.is_symlink():
        raise ValueError('不允许链接目录或文件')
    return path


class Overlay:
    """Never kill nodes by name. Only stop the roslaunch group created here."""
    def __init__(self, root, topics):
        self.root, self.topics = root, topics
        root.mkdir(parents=True, exist_ok=True)
        self.proc, self.mode, self.name = None, 'idle', ''
        self.lock = threading.Lock()
        self.note = ''
        self.snapshot = None
        self.generation = 0

    def maps(self):
        return sorted((p.name for p in self.root.iterdir() if not p.name.startswith('.')
                       and (p/'map.yaml').is_file() and (p/'map.pgm').is_file()), reverse=True)

    def reset(self):
        self.generation += 1
        self.snapshot, self.proc, self.mode, self.name = None, None, 'idle', ''

    def check(self):
        if self.proc is not None and self.proc.poll() is not None:
            self.note = 'roslaunch 已退出，检查 ROS 日志 (code %s)' % self.proc.returncode
            self.reset()

    def start(self, mode, name='', planner='teb'):
        self.check()
        if self.proc:
            raise ValueError('先结束当前雷达、建图或导航')
        if set(self.topics()) & {'/scan', '/map', '/move_base/status'}:
            raise ValueError('已有外部雷达或地图节点，请先从原启动端结束，避免重复启动')
        if mode == 'lidar':
            args = ['turn_on_wheeltec_robot', 'wheeltec_lidar.launch']
        elif mode == 'mapping':
            args = ['all_control_command', 'outdoor_overlay.launch', 'mode:=mapping']
        elif mode == 'navigation':
            path = map_path(self.root, name)
            if not path.is_file() or planner not in ('teb', 'dwa'):
                raise ValueError('请选择已保存的地图和有效规划器')
            args = ['all_control_command', 'navigation.launch', 'map_file:='+str(path),
                    'local_planner:='+planner]
        else:
            raise ValueError('未知模式')
        self.reset()
        self.proc = subprocess.Popen(['roslaunch']+args, start_new_session=True)
        self.mode, self.name, self.note = mode, name, '启动请求已提交，等待话题反馈'

    def stop(self):
        if self.proc and self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                raise ValueError('节点退出超时，请检查 ROS 进程')
        self.reset()
        self.note = '网页启动的节点已结束'

    def execute(self, action, data):
        with self.lock:
            self.check()
            if action in ('finish', 'archive'):
                snap = self.snapshot
                required = 'mapping' if action == 'finish' else 'idle'
                if self.mode != required or not snap or '/map' not in self.topics():
                    raise ValueError('等待建图产生有效 /map')
                name = data.get('name') or time.strftime('PHM_%Y%m%d_%H%M%S')
                snap.save(self.root, name)
                if action == 'finish':
                    self.stop()
                self.note = '已保存地图 ' + name
            elif action == 'close':
                if self.mode == 'mapping':
                    raise ValueError('请先保存地图，或单独确认放弃建图')
                self.stop()
            elif action == 'discard' and self.mode == 'mapping':
                self.stop()
            else:
                self.start(action, data.get('name', ''), data.get('planner', 'teb'))
            return self.note

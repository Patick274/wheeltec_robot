"""lift.yaml行级写回:替换5个键盘速度区key的value,注释行(在key上方)不受影响.

写前备份.bak,写后yaml.safe_load读回验证.任何前端(rqt/Web/TUI)调服务端热更新后统一持久化.
"""
import re
import shutil
from datetime import datetime

import yaml

ZONE_KEYS = ('keyboard_cruise_rpm', 'keyboard_approach_rpm', 'keyboard_up_slow_counts',
             'keyboard_down_slow_counts', 'keyboard_stop_margin_mm')


def write_lift_yaml(path, values):
    """values: dict key->格式化字符串(float用repr, int用str).找不到key或验证失败抛ValueError."""
    with open(path) as handle:
        text = handle.read()
    for key, val in values.items():
        text, n = re.subn(r'^' + key + r':\s*.*$', key + ': ' + val, text, count=1, flags=re.MULTILINE)
        if n != 1:
            raise ValueError('%s 行替换次数=%d,文件格式异常.' % (key, n))
    backup = path + '.' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.bak'
    shutil.copy(path, backup)
    with open(path, 'w') as handle:
        handle.write(text)
    with open(path) as handle:
        data = yaml.safe_load(handle)
    for key, val in values.items():
        if str(data.get(key)) != val:
            raise ValueError('写回验证失败: %s=%s,期望%s' % (key, data.get(key), val))
    return backup

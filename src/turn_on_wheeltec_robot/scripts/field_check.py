#!/usr/bin/env python3
"""ROS1 只记录和读取。无运动发布器、服务请求或设备控制。"""
import argparse
import json
import math
from pathlib import Path
import subprocess
import time
from contextlib import contextmanager

TOPICS = ('/joy', '/manual/keyboard_permit', '/manual/joy_result', '/manual/joy_intent', '/scan1', '/scan2', '/scan', '/odom', '/cmd_vel_teleop',
          '/cmd_vel_planned', '/cmd_vel_nav', '/cmd_vel_nav_checked', '/cmd_vel',
          '/lift/status', '/lift/manual_state', '/lift/joy_home_lease', '/lift/keyboard_command', '/lift/base_motion_permit',
          '/outdoor_guard/state', '/move_base/status', '/move_base/cancel', '/move_base/goal', '/move_base/result',
          '/amcl_pose', '/initialpose', '/move_base_simple/goal', '/lift/base_motion_request',
          '/tf', '/tf_static', '/usb_cam/camera_info')


@contextmanager
def kernel_record(folder, enabled):
    """与ROS包同时记录主机内核事件，时间戳由journal提供，不修改USB或系统设置。"""
    proc = None
    try:
        if enabled:
            with (folder/'kernel.jsonl').open('w', encoding='utf8') as out, (
                    folder/'kernel.stderr').open('w', encoding='utf8') as err:
                try:
                    proc = subprocess.Popen(['journalctl', '-f', '--since', 'now',
                                             '-o', 'json', '--no-pager', '_TRANSPORT=kernel'],
                                            stdout=out, stderr=err)
                except OSError as exc:
                    err.write(str(exc))
                try:
                    yield
                finally:
                    if proc is not None:
                        proc.terminate()
                        try:
                            proc.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            proc.kill()
                            proc.wait()
        else:
            yield
    finally:
        if enabled:
            print('Kernel log permission/errors:', folder/'kernel.stderr', flush=True)


def stop_window(samples, event):
    """(bag time, cumulative planar odom distance, motion indicator), first stable dwell."""
    before = [row for row in samples if row[0] <= event]
    if not before:
        return None
    previous, origin, speed = before[-1]
    if event-previous > .2 or not math.isfinite(speed) or speed <= .01:
        return None
    stopped = None
    for stamp, distance, speed in samples:
        if stamp <= event:
            continue
        if not 0 < stamp-previous <= .2 or not all(map(math.isfinite, (distance,speed))):
            return None
        previous = stamp
        if speed > .01:
            stopped = None
        elif stopped is None:
            stopped = (stamp, distance)
        elif stamp-stopped[0] >= .5:
            return {'delay_s': stopped[0]-event, 'travel_m': stopped[1]-origin,
                    'dwell_confirmed_s': stamp-event}
    return None


def merge_evidence(report, kernel_file, exit_file=None):
    """按主机实时时钟对齐。缺采集或仿真时间不匹配时不作因果推断。"""
    start, end = report['start_unix_s'], report['end_unix_s']
    report['evidence'] = {}
    for source, path in (('kernel', kernel_file), ('lift_exit', exit_file)):
        if path is None or start is None:
            continue
        matched = invalid = 0
        try:
            with path.open(encoding='utf8', errors='replace') as stream:
                for line in stream:
                    try:
                        row = json.loads(line)
                        if source == 'kernel':
                            stamp = int(row['__REALTIME_TIMESTAMP']) / 1e6
                            detail = str(row['MESSAGE'])
                            if not any(k in detail.lower() for k in
                                       ('usb', 'xpad', 'kvaser', 'urb', 'can0', 'bus-off')):
                                continue
                        else:
                            stamp = float(row['unix_s'])
                            detail = {k: row[k] for k in ('event', 'pid', 'child', 'wstatus', 'signal',
                                                          'code', 'exception', 'session_id', 'previous_session_id',
                                                          'attempt', 'retry_s', 'error', 'recovery_state',
                                                          'statusword', 'position', 'error_status', 'error_status2')
                                      if k in row}
                        if start <= stamp <= end:
                            report['timeline'].append((stamp-start, source, detail))
                            matched += 1
                    except (ValueError, TypeError, KeyError, OverflowError):
                        invalid += 1
            report['evidence'][source] = dict(matched=matched, invalid=invalid)
        except OSError as exc:
            report['evidence'][source] = dict(unavailable=str(exc))
    report['timeline'].sort(key=lambda row: row[0])


def summarize(records, event_offset):
    stats, last, stamps = {}, {}, {}
    odom, commands, states, joy_results = [], [], [], []
    lift_sessions = []
    timeline = []
    buttons, previous_state = None, None
    start, end, previous, distance = None, None, None, 0.
    for topic, msg, t in records:
        if start is None:
            start = t
        end = t
        row = stats.setdefault(topic, dict(count=0, max_gap_s=0., nonadvancing_stamp=0,
                                           start_gap_s=t-start, stamp_outside_200ms=0))
        row['count'] += 1
        gap = t-last.get(topic, t)
        row['max_gap_s'] = max(row['max_gap_s'], gap)
        if topic in ('/joy', '/lift/status') and gap > (.5 if topic == '/joy' else .75):
            timeline.append((t-start, topic + '_gap_s', gap))
        last[topic] = t
        if hasattr(msg, 'header'):
            stamp = msg.header.stamp.to_sec()
            if not math.isfinite(stamp) or stamp <= stamps.get(topic, 0):
                row['nonadvancing_stamp'] += 1
            if not 0 <= t-stamp <= .2:
                row['stamp_outside_200ms'] += 1
            stamps[topic] = stamp
        if topic == '/joy':
            values = getattr(msg, 'buttons', ())
            if len(values) < 6 or msg.header.stamp.to_sec() == 0:
                timeline.append((t-start, 'joy_invalid_or_lost', None))
                buttons = None
            else:
                current = tuple(values[4:6])
                if buttons is not None:
                    for i, name in enumerate(('LB', 'RB')):
                        if buttons[i] != current[i]:
                            timeline.append((t-start, name, 'down' if current[i] else 'up'))
                buttons = current
        elif topic == '/odom':
            p, v = msg.pose.pose.position, msg.twist.twist
            if previous is not None:
                distance += math.hypot(p.x-previous[0], p.y-previous[1])
            previous = (p.x, p.y)
            # Independent thresholds: 0.01 m/s translation and 0.02 rad/s rotation.
            speed = max(math.hypot(v.linear.x, v.linear.y), abs(v.angular.z)*.5)
            if not math.isfinite(v.angular.z):
                speed = math.inf
            odom.append((t, distance, speed))
        elif topic == '/cmd_vel':
            commands.append((t, msg.linear.x == msg.linear.y == msg.angular.z == 0))
        elif topic == '/manual/joy_result':
            joy_results.append((t-start, msg.data))
            timeline.append((t-start, 'joy_result', msg.data))
        elif topic == '/lift/status':
            try:
                status = json.loads(msg.data)
            except (TypeError, ValueError):
                status = None
            if not isinstance(status, dict):
                timeline.append((t-start, 'invalid_lift_status', None))
                continue
            state = {k: status.get(k) for k in ('session_id', 'connected', 'drive_enabled',
                     'frame_confirmed', 'reference_counts', 'lower_limit', 'upper_limit',
                     'stop_latched', 'recovering', 'error_status', 'error_status2',
                     'feedback_valid', 'can_poisoned', 'can_recovery_state', 'can_reconnect_pending')}
            if state != previous_state:
                timeline.append((t-start, 'lift', dict(state, counts=status.get('position_counts'),
                                                       rpm=status.get('velocity_rpm'), message=status.get('message'))))
                previous_state = state
            if status.get('connected') is not True:
                continue
            position = status.get('position_counts')
            if type(position) is not int:
                continue
            session = status.get('session_id')
            if not lift_sessions or session != lift_sessions[-1]['session_id']:
                previous_counts = lift_sessions[-1]['last_counts'] if lift_sessions else None
                # 两次采样间可能有真实运动，只记录差值，不将其解释成原点偏移。
                lift_sessions.append(dict(session_id=session, first_s=t-start, first_counts=position,
                                          startup_counts=status.get('startup_counts'),
                                          delta_counts=position-previous_counts if previous_counts is not None else None))
            lift_sessions[-1].update(last_s=t-start, last_counts=position,
                                     frame_confirmed=status.get('frame_confirmed'))
        elif topic == '/outdoor_guard/state':
            states.append((t-start, msg.data))
    event = None if event_offset is None or start is None else start + event_offset
    for topic, row in stats.items():
        row['end_gap_s'] = end - last[topic]
    feedback = stats.get('/odom', {})
    valid = not (feedback.get('nonadvancing_stamp') or feedback.get('stamp_outside_200ms'))
    stop = stop_window(odom, event) if valid and event is not None else None
    delay = None if event is None else next((t-event for t,zero in commands if t >= event and zero), None)
    restart = None if delay is None else next(
        (t-event for t,zero in commands if t-event >= delay and not zero), None)
    return dict(topics=stats, guard=states, joy_results=joy_results, lift_sessions=lift_sessions,
                start_unix_s=start, end_unix_s=end, timeline=timeline,
                event_offset_s=event_offset,
                first_zero_delay_s=delay, nonzero_after_zero_delay_s=restart,
                stop=stop, missing=[t for t in TOPICS if t not in stats],
                note='Bag receipt times. Null means insufficient evidence. Odom is not a physical stop measurement.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='mode', required=True)
    rec = sub.add_parser('record')
    rec.add_argument('--seconds', type=int, default=60)
    rec.add_argument('--dir', type=Path, default=Path.home()/'phm_trials')
    rec.add_argument('--rect', action='store_true')
    rec.add_argument('--kernel', action='store_true', help='also collect read-only kernel journal for USB/CAN diagnosis')
    audit = sub.add_parser('audit')
    audit.add_argument('bag', type=Path)
    audit.add_argument('--exit-log', type=Path, help='path to phm_lift/exit.jsonl on the same host clock')
    audit.add_argument('--event', type=float, help='seconds from first monitored record')
    args = p.parse_args()
    if args.mode == 'record':
        if not 1 <= args.seconds <= 600:
            p.error('Duration must be 1..600 seconds')
        folder = args.dir / time.strftime('%Y%m%d_%H%M%S')
        folder.mkdir(parents=True, exist_ok=False)
        topics = list(TOPICS) + (['/usb_cam/image_rect'] if args.rect else [])
        print('Recording only:', folder, flush=True)
        with kernel_record(folder, args.kernel):
            subprocess.run(['rosbag','record','--duration='+str(args.seconds),
                            '-O',str(folder/'trial.bag'), *topics], check=True)
    else:
        import rosbag
        if args.event is not None and not 0 <= args.event < math.inf:
            p.error('Bad event offset')
        with rosbag.Bag(str(args.bag), 'r') as bag:
            report = summarize(((topic,msg,t.to_sec()) for topic,msg,t in
                                bag.read_messages(topics=list(TOPICS))), args.event)
        merge_evidence(report, args.bag.parent/'kernel.jsonl', args.exit_log)
        print(json.dumps(report, indent=2, allow_nan=False, ensure_ascii=False))


if __name__ == '__main__':
    main()

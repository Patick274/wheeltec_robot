"""Append-only process evidence independent of rosout and ROS shutdown order."""
import faulthandler
import json
import os
from pathlib import Path
import sys
import time
import traceback


def directory():
    return Path(os.environ.get('ROS_LOG_DIR') or
                Path(os.environ.get('ROS_HOME') or Path.home() / '.ros') / 'log') / 'phm_lift'


def record(event, **fields):
    try:
        path = directory()
        path.mkdir(parents=True, exist_ok=True)
        row = dict(event=event, unix_s=time.time(), pid=os.getpid(), **fields)
        with (path / 'exit.jsonl').open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(row, default=str) + '\n')
    except OSError as exc:
        print('Lift trace unavailable:', exc, file=sys.stderr)


def run_traced(main):
    record('python_start')
    crash = None
    try:
        try:
            crash = (directory() / 'fault.log').open('a')
            faulthandler.enable(file=crash, all_threads=True)
        except (OSError, RuntimeError) as exc:
            record('faulthandler_unavailable', error=str(exc))
        main()
    except BaseException as exc:
        record('python_exit', code=exc.code if isinstance(exc, SystemExit) else 1,
               exception=type(exc).__name__, traceback=traceback.format_exc())
        raise
    else:
        record('python_return', code=0)
    finally:
        if crash is not None:
            faulthandler.disable()
            crash.close()

"""Linux roslaunch prefix. Keep the child's process group, exit status and signals."""
import os
import signal
import subprocess
import sys
import traceback

from kinco_lift.exit_trace import record


def watch(argv):
    child = subprocess.Popen(argv)
    record('spawn', child=child.pid)
    # roslaunch signals the whole group. Also forward direct signals to this wrapper.
    def forward(signum, _frame):
        try:
            os.kill(child.pid, signum)
        except ProcessLookupError:
            pass
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, forward)
    _, status = os.waitpid(child.pid, 0)
    sig = os.WTERMSIG(status) if os.WIFSIGNALED(status) else None
    code = None if sig else os.WEXITSTATUS(status)
    child.returncode = -sig if sig else code
    record('waitpid', child=child.pid, wstatus=status, signal=sig, code=code)
    if sig:
        if sig != signal.SIGKILL:
            signal.signal(sig, signal.SIG_DFL)
        os.kill(os.getpid(), sig)
    return code


if __name__ == '__main__':
    try:
        sys.exit(watch(sys.argv[1:]))
    except Exception:
        record('wrapper_failure', traceback=traceback.format_exc())
        raise

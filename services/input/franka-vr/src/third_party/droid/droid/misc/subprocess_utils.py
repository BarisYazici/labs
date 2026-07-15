import multiprocessing
import subprocess
import threading


def run_terminal_command(command):
    # NOTE: stdout/stderr are INHERITED from the parent (run_server.py) on
    # purpose. The polymetis C++ controllers launched here (launch_robot.sh /
    # launch_gripper.sh) print the real libfranka diagnostics — most importantly
    # the franka::ControlException reason when the FR3 trips a reflex / locks its
    # brakes (e.g. "cartesian_reflex", "joint_velocity_violation",
    # "communication constraints violation"). Previously stdout was captured into
    # a PIPE that nobody read, so that reason was invisible (and the unread pipe
    # could even fill and stall the controller). Inheriting surfaces it in the
    # server's output stream. (stdin stays a PIPE — harmless legacy of the old
    # sudo-password path.) Tee the whole server if you want a persistent log:
    #   python .../run_server.py 2>&1 | tee /tmp/droid_server.log
    process = subprocess.Popen(
        command, stdin=subprocess.PIPE, shell=True, executable="/bin/bash", encoding="utf8"
    )

    return process


def run_threaded_command(command, args=(), daemon=True):
    thread = threading.Thread(target=command, args=args, daemon=daemon)
    thread.start()

    return thread


def run_multiprocessed_command(command, args=()):
    process = multiprocessing.Process(target=command, args=args)
    process.start()

    return process

"""Small, fail-closed motor handoff; never sends a velocity command."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def process_identity(pid):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        return None if fields[0] == 'Z' else fields[19]
    except (OSError, IndexError):
        return None


def port_owners(device):
    target = os.stat(device).st_rdev
    owners = set()
    import stat
    inaccessible = False
    for directory in Path('/proc').glob('[0-9]*/fd'):
        try:
            for fd in directory.iterdir():
                try:
                    info = fd.stat()
                    if stat.S_ISCHR(info.st_mode) and info.st_rdev == target:
                        owners.add(int(directory.parent.name))
                except FileNotFoundError:
                    pass
        except PermissionError:
            inaccessible = True
        except FileNotFoundError:
            pass
    if inaccessible:
        # Do not silently assume an unreadable process cannot own the device.
        result = subprocess.run(['sudo', '-n', '/usr/bin/fuser', device],
                                capture_output=True, text=True, timeout=3)
        if result.returncode not in (0, 1) or (result.returncode == 1 and result.stderr.strip()):
            raise RuntimeError('Full serial ownership inspection unavailable; privileged read access required')
        owners.update(int(value) for value in result.stdout.split())
    return owners


class SerialGuard:
    """Advisory lease plus kernel TIOCEXCL; the latter covers noncooperating opens."""
    def __init__(self, device):
        self.device, self.fd = device, None

    def __enter__(self):
        if port_owners(self.device):
            raise RuntimeError('Serial port is already owned')
        self.fd = os.open(self.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            # Vendor must open once before exclusion is installed (claim below).
            if port_owners(self.device) != {os.getpid()}:
                raise RuntimeError('Serial ownership changed during acquisition')
        except BaseException:
            self.__exit__(None, None, None)
            raise
        return self

    def claim(self):
        import termios
        fcntl.ioctl(self.fd, termios.TIOCEXCL)
        if port_owners(self.device) != {os.getpid()}:
            raise RuntimeError('Unexpected serial owner')

    def __exit__(self, *_):
        if self.fd is not None:
            import termios
            try:
                fcntl.ioctl(self.fd, termios.TIOCNXCL)
            finally:
                os.close(self.fd)
                self.fd = None


def wait_until(predicate, seconds, message):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(.05)
    raise RuntimeError(message)


def terminate(pid, identity, device):
    if process_identity(pid) == identity:
        os.kill(pid, signal.SIGTERM)
    wait_until(lambda: process_identity(pid) != identity, 8, 'Process did not terminate; no replacement started')
    wait_until(lambda: not port_owners(device), 3, 'Serial port was not released')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', required=True)
    parser.add_argument('--stock-pid', type=int, required=True)
    parser.add_argument('--log-dir', type=Path, required=True)
    parser.add_argument('--hardware-approved', action='store_true')
    args = parser.parse_args()
    if not args.hardware_approved:
        parser.error('Explicit motor handoff approval required')
    def interrupted(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    from .actuation import load_profile
    profile = load_profile(Path(args.profile))
    from socket import gethostname
    if gethostname().split('.')[0] != profile['robot_id']:
        raise RuntimeError('Profile host mismatch')
    from pinky_bringup.bringup import SERIAL_PORT_NAME
    import rclpy
    rclpy.init(domain_id=profile['ros_domain_id'])
    probe = rclpy.create_node('person_follow_session_probe')
    child = restored = None
    changed = False
    identity = process_identity(args.stock_pid)
    root = Path(f'/proc/{args.stock_pid}')
    command = root.joinpath('cmdline').read_bytes().decode().rstrip('\0').split('\0')
    if not identity or not any(x.endswith('/pinky_bringup/bringup') for x in command):
        raise RuntimeError('Expected vendor motor process required')
    env = dict(x.split('=', 1) for x in root.joinpath('environ').read_bytes().decode().split('\0') if '=' in x)
    cwd = os.readlink(root / 'cwd')
    args.log_dir.mkdir(parents=True, exist_ok=True)
    state = args.log_dir / 'restore.json'
    fd = os.open(state, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, 'w') as output:
        json.dump(dict(command=command, env=env, cwd=cwd), output)
    health = args.log_dir / 'motor-health.json'
    try:
        # No controller/Nav2/teleop publisher may be present during this no-motion test.
        end = time.monotonic() + 2
        while time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=.05)
        topics = [profile['ros_namespace'] + '/cmd_vel', profile['motor_topic']]
        if any(probe.get_publishers_info_by_topic(t) for t in topics):
            raise RuntimeError('Command publishers present; leave existing motor untouched')
        if port_owners(SERIAL_PORT_NAME) != {args.stock_pid}:
            raise RuntimeError('Unexpected serial ownership')
        changed = True
        terminate(args.stock_pid, identity, SERIAL_PORT_NAME)
        from .actuation import MOTOR, STOCK_MOTOR
        wait_until(lambda: _graph_clear(probe, profile['ros_namespace'], (MOTOR, STOCK_MOTOR)), 10,
                   'Old ROS endpoints remain; handoff aborted')
        with (args.log_dir / 'adapter.log').open('w') as output:
            child = subprocess.Popen([sys.executable, '-B', '-m', 'person_following.robot_control.motor_node',
                                      '--profile', args.profile, '--hardware-approved', '--no-motion',
                                      '--health-file', str(health)], stdout=output, stderr=subprocess.STDOUT)
            def ready():
                if child.poll() is not None:
                    raise RuntimeError('Adapter exited during initialization')
                try:
                    data = json.loads(health.read_text())
                    return (data['pid'] == child.pid and data['initialized'] and data['no_motion']
                            and data['motor_armed'] and data['fault_reason'] is None
                            and data['bus_watchdog'] is not None
                            and data['feedback_count'] >= 3
                            and data['feedback_valid'] and time.time_ns() - data['feedback_wall_ns'] < 300_000_000
                            and port_owners(SERIAL_PORT_NAME) == {child.pid})
                except (OSError, ValueError, KeyError):
                    return False
            wait_until(ready, 12, 'Adapter did not produce fresh motor feedback')
            print('Adapter initialized, serial ownership and fresh feedback confirmed', flush=True)
    finally:
        try:
            if child is not None:
                if child.poll() is None:
                    terminate(child.pid, process_identity(child.pid), SERIAL_PORT_NAME)
                child.wait(timeout=2)
            if changed and process_identity(args.stock_pid) == identity:
                raise RuntimeError("Original motor did not stop; restoration must not duplicate it")
            if changed:
                if port_owners(SERIAL_PORT_NAME):
                    raise RuntimeError('Recovery blocked: serial owner remains')
                if any(probe.get_publishers_info_by_topic(t) for t in topics):
                    raise RuntimeError('Recovery blocked: command publishers appeared; restore.json retained')
                with (args.log_dir / 'restored.log').open('w') as output:
                    restored = subprocess.Popen(command, env=env, cwd=cwd, stdout=output, stderr=subprocess.STDOUT,
                                                start_new_session=True)
                    from nav_msgs.msg import Odometry
                    from rclpy.qos import qos_profile_sensor_data
                    samples = []
                    sub = probe.create_subscription(Odometry, profile['odom_topic'],
                        lambda msg: samples.append(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec),
                        qos_profile_sensor_data)
                    def recovered():
                        rclpy.spin_once(probe, timeout_sec=.05)
                        if restored.poll() is not None:
                            raise RuntimeError('Restored vendor motor exited')
                        pubs = probe.get_publishers_info_by_topic(profile['odom_topic'])
                        return (port_owners(SERIAL_PORT_NAME) == {restored.pid} and len(samples) >= 3
                                and samples[-1] > samples[-2] and 0 <= time.time_ns()-samples[-1] < 300_000_000
                                and len(pubs) == 1 and pubs[0].node_name == STOCK_MOTOR)
                    try:
                        wait_until(recovered, 12, 'Vendor recovery feedback not confirmed')
                    except BaseException:
                        terminate(restored.pid, process_identity(restored.pid), SERIAL_PORT_NAME)
                        raise
                    finally:
                        probe.destroy_subscription(sub)
                    print('Vendor restored: exclusive serial ownership and fresh feedback confirmed', flush=True)
        finally:
            probe.destroy_node()
            rclpy.try_shutdown()


def _graph_clear(probe, namespace, names):
    import rclpy
    rclpy.spin_once(probe, timeout_sec=.05)
    return not any((name, namespace) in probe.get_node_names_and_namespaces() for name in names)


if __name__ == '__main__':
    main()

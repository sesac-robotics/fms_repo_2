#!/usr/bin/env python3
"""Record Pinky load every second; print a summary at the end (Ctrl+C or --seconds).

  python3 ~/usage.py --seconds 90      (run in a second terminal while chase.py runs)

Saves logs/usage_<time>.csv next to this script. No extra packages (reads /proc, /sys, vcgencmd).
CPU % per process: 100% = one core (Pi 5 has 4 cores = 400%).
"""
import argparse
import os
import subprocess
import time
from collections import defaultdict
from pathlib import Path

HZ = os.sysconf('SC_CLK_TCK')


def cpu_times():
    with open('/proc/stat') as f:
        v = [int(x) for x in f.readline().split()[1:]]
    idle = v[3] + v[4]
    return sum(v), idle


def procs():
    out = {}
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/stat') as f:
                s = f.read()
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode(errors='replace').strip()
        except OSError:
            continue
        rest = s[s.rfind(')') + 2:].split()
        ticks = int(rest[11]) + int(rest[12])
        rss_kb = int(rest[21]) * os.sysconf('SC_PAGE_SIZE') // 1024
        out[pid] = (ticks, rss_kb, label(cmd, s[s.find('(') + 1:s.rfind(')')]))
    return out


def label(cmd, comm):
    for key, name in (('chase.py', 'chase.py'), ('approach.py', 'approach.py'), ('run_v2', 'v2'),
                      ('assembly.py', 'v2'), ('sllidar', 'lidar_driver'), ('bringup', 'bringup'),
                      ('robot_state_publisher', 'robot_state_pub'), ('relay_ns', 'relay'),
                      ('battery', 'battery'), ('ros2 bag', 'rosbag'), ('usage.py', 'usage.py')):
        if key in cmd:
            return name
    return comm


def mem():
    m = {}
    with open('/proc/meminfo') as f:
        for line in f:
            k, v = line.split(':')
            m[k] = int(v.split()[0])
    return (m['MemTotal'] - m['MemAvailable']) // 1024, m['MemTotal'] // 1024


def temp():
    try:
        return int(Path('/sys/class/thermal/thermal_zone0/temp').read_text()) / 1000
    except OSError:
        return float('nan')


def freq():
    try:
        return int(Path('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq').read_text()) // 1000
    except OSError:
        return 0


def throttled():
    for f in ('/sys/devices/platform/soc/soc:firmware/get_throttled',
              '/sys/devices/platform/axi/axi:firmware/get_throttled'):
        try:
            return hex(int(Path(f).read_text().strip(), 16))
        except (OSError, ValueError):
            pass
    try:
        return subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True,
                              timeout=1).stdout.strip().split('=')[-1] or 'n/a'
    except Exception:
        return 'n/a'


def short(th):
    return th if len(th) < 12 else 'n/a'


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--seconds', type=float, default=90)
    a = p.parse_args()
    (Path(__file__).resolve().parent / 'logs').mkdir(exist_ok=True)
    path = Path(__file__).resolve().parent / 'logs' / f'usage_{time.strftime("%m%d_%H%M%S")}.csv'
    log = open(path, 'w')
    log.write('t,cpu_total_pct,mem_used_mb,temp_c,freq_mhz,throttled,top\n')
    total0, idle0 = cpu_times()
    p0, start = procs(), time.monotonic()
    rows, per = [], defaultdict(list)
    print(f'recording -> {path}  (Ctrl+C to stop early)', flush=True)
    try:
        while time.monotonic() - start < a.seconds:
            time.sleep(1.0)
            total1, idle1 = cpu_times()
            p1 = procs()
            dt = (total1 - total0) / os.cpu_count() / HZ  # seconds elapsed
            cpu = 100 * (1 - (idle1 - idle0) / max(1, total1 - total0)) * os.cpu_count()
            group = defaultdict(float)
            rss = defaultdict(int)
            for pid, (ticks, kb, name) in p1.items():
                if pid in p0:
                    group[name] += 100 * (ticks - p0[pid][0]) / HZ / max(dt, 1e-3)
                rss[name] += kb
            top = sorted(group.items(), key=lambda kv: -kv[1])[:5]
            used, tot = mem()
            t, fr, th = temp(), freq(), short(throttled())
            rows.append((cpu, used, t, fr, th))
            for name, v in group.items():
                per[name].append((v, rss[name]))
            top_s = ' '.join(f'{n}={v:.0f}%' for n, v in top)
            log.write(f'{time.monotonic() - start:.0f},{cpu:.0f},{used},{t:.1f},{fr},{th},{top_s}\n')
            log.flush()
            print(f'{time.monotonic() - start:4.0f}s cpu {cpu:5.0f}%/400  mem {used}/{tot}MB  {t:.1f}C  '
                  f'{fr}MHz  thr={th}  | {top_s}', flush=True)
            total0, idle0, p0 = total1, idle1, p1
    except KeyboardInterrupt:
        pass
    log.close()
    if not rows:
        return
    n = len(rows)
    cpu = sorted(r[0] for r in rows)
    print('\n==== summary ({} s) ====='.format(n))
    print(f'CPU total  mean {sum(cpu) / n:.0f}%  max {cpu[-1]:.0f}%   (of 400% = 4 cores)')
    print(f'memory     max {max(r[1] for r in rows)} MB used of {mem()[1]} MB')
    print(f'temp       start {rows[0][2]:.1f}C  max {max(r[2] for r in rows):.1f}C  end {rows[-1][2]:.1f}C')
    print(f'cpu freq   min {min(r[3] for r in rows)} MHz  max {max(r[3] for r in rows)} MHz')
    print(f'throttled  {sorted(set(r[4] for r in rows))}   (0x0 = never)')
    print('top processes (mean CPU %, one core = 100%; max RSS MB):')
    for name, vals in sorted(per.items(), key=lambda kv: -sum(v for v, _ in kv[1]) / n)[:8]:
        print(f'  {name:18s} {sum(v for v, _ in vals) / n:6.1f}%   {max(r for _, r in vals) / 1024:6.0f} MB')
    print(f'saved: {path}')


if __name__ == '__main__':
    main()

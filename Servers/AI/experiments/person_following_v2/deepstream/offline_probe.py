"""CPU supervisor; launch requires separate GPU lease. Never grants motion."""
import json
import os
from pathlib import Path
import socket
import subprocess
import time
import hashlib
import csv
from session import Session


def main():
    root = Path(os.environ.get('PFV2_ROOT', '/'))
    output = root / os.environ.get('PFV2_OUTPUT', 'task-output')
    source = root / 'task-source'
    assets = root / 'assets'
    relative_video = 'dynamic/forward_backward/1_forward_backward_20261124_152311_334986.mp4'
    with open(root / 'consent.csv', newline='') as handle:
        if not any(row['video'] == relative_video and row['approved'].upper() == 'TRUE'
                   for row in csv.DictReader(handle)):
            raise ValueError('Consent missing')
    video = str(root / 'video/1_forward_backward_20261124_152311_334986.mp4')
    if hashlib.sha256(Path(video).read_bytes()).hexdigest() != '1dd14201e4224c7e6ec94ab0d9b591d790d7d579c6cee96547e7aa2183f64c08':
        raise ValueError('Video hash mismatch')
    for filename, expected in {
        'config_infer_pico.txt': '3c8371fc3bb30238ab59dfd8f6ac891202c90cfdecea465c94e65e3f6c1dbb7f',
        'native_nvdcf_onnx.yml': '71d8b72e94e513093fcef68e8094ac34178d88a4f1e5f166154069bf89a86a46',
    }.items():
        if hashlib.sha256((source/filename).read_bytes()).hexdigest() != expected:
            raise ValueError('Config hash mismatch')
    config = output / 'infer.txt'
    if config.exists():
        raise ValueError('Fresh output required')
    for name, expected in {
        'pico480-fp32.engine': 'eaf58e142c75858be1cc2076572c2d8600433f13a787ea1731eea6fe74d24b7b',
        'libnvdsparse_pico.so': '64a21bd58454445f14cd1dd1b8384edc5d1806a2f5c40b77204f36bff4187390',
    }.items():
        if hashlib.sha256((assets/name).read_bytes()).hexdigest() != expected:
            raise ValueError('Asset hash mismatch')
    text = (source / 'config_infer_pico.txt').read_text()
    # Omit ONNX entirely so unavailable/incompatible engine cannot rebuild.
    config.write_text('\n'.join(line for line in text.splitlines()
                                if not line.startswith('onnx-file='))
                      .replace('/output/', str(assets) + '/'))
    reid = assets / 'tao-reid-fp32.engine'
    if hashlib.sha256(reid.read_bytes()).hexdigest() != 'af09af7e371ad4d88d485d1e579c1a48ac8a7838e08d166f75ef0bc67d1ec44c':
        raise ValueError('NvDCF engine hash mismatch')
    tracker_config = output / 'tracker.yml'
    tracker_config.write_text((source / 'native_nvdcf_onnx.yml').read_text()
                              .replace('/task-output/nvdcf-reid-fp32.engine', str(reid))
                              .replace('/resources/resnet50_market1501_aicity156.onnx', ''))
    # Engine path stays existing read-only: no rebuild fallback allowed; launcher
    # must prevalidate exact engine/parser hashes before granting inference.
    launch = ('nvstreammux name=mux batch-size=1 width=640 height=480 live-source=0 ! '
              f'nvinfer name=pgie config-file-path={config} ! '
              'nvtracker name=tracker tracker-width=640 tracker-height=384 '
              'll-lib-file=/opt/nvidia/deepstream/deepstream/lib/libnvds_nvmultiobjecttracker.so '
              f'll-config-file={tracker_config} ! fakesink sync=false '
              f'uridecodebin name=decode uri=file://{video} ! queue max-size-buffers=1 ! mux.sink_0')
    receive, send = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    receive.settimeout(.1)
    # Child uses explicit inherited fd number; no dependency on shell fd ordering.
    session = Session(root / 'session-state/epoch')
    env = dict(os.environ, PFV2_PUSH_FD=str(send.fileno()), PFV2_EPOCH=str(session.epoch))
    process = subprocess.Popen([str(source / 'sdk_runner'), launch,
                                str(output/'sdk.jsonl'), '29'],
                               pass_fds=(send.fileno(),), env=env)
    send.close()
    try:
        import asyncio
        from benchmark_bridge import bridge
        asyncio.run(bridge(receive, process, output, session.epoch))
    finally:
        if process.poll() is None:
            process.kill()
        process.wait(timeout=2)
        receive.close()
        session.close()
    return process.returncode


if __name__ == '__main__':
    raise SystemExit(main())

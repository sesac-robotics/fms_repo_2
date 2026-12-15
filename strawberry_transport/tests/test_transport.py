import socket
import threading
import time
import uuid
import pytest
from strawberry_transport.protocol import packetize, Reassembler, PAYLOAD
from strawberry_transport.receiver import Receiver
from strawberry_transport.relay import run


def metadata(fid=1):
    return {'stream_id':str(uuid.uuid4()), 'frame_id':fid, 'robot_id':1,'capture_timestamp':123.,'pose_timestamp':122.9,'x':1.25,'y':2.,'yaw':.3,'pose_valid':True}

def test_out_of_order_duplicates_late_and_digest():
    m=metadata();data=b'jpeg-data'*1000;p=list(packetize(data,m));assert max(map(len,p))<=PAYLOAD
    a=Reassembler();assert a.feed(p[-1]) is None;assert a.feed(p[-1]) is None
    for packet in reversed(p[:-1]): result=a.feed(packet)
    assert result[1]==data and result[0]['x']==1.25
    assert a.feed(p[0]) is None and a.stats['late']==1 and a.stats['duplicate']==1
    m2=metadata();p=list(packetize(data,m2));bad=bytearray(p[-1]);bad[-1]^=1;p[-1]=bytes(bad)
    for packet in p:result=a.feed(packet)
    assert result is None and a.stats['invalid']==1

def test_expiry_and_bounds():
    t=[0.];a=Reassembler(timeout=.3,max_pending=2,clock=lambda:t[0]);p=list(packetize(b'x'*5000,metadata()))
    assert a.feed(p[0]) is None;t[0]=1;a.expire();assert a.stats['expired']==1
    assert a.feed(b'x'*1201) is None and a.stats['invalid']==1

def test_direct_udp_metadata_matches():
    recv=Receiver('127.0.0.1',0,robot_id=1,trace_frames=True).start();sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:
        m=metadata();data=b'jpeg'*3000
        for p in packetize(data,m):sock.sendto(p,recv.sock.getsockname())
        end=time.monotonic()+2
        while not recv.get() and time.monotonic()<end:time.sleep(.01)
        got=recv.get();assert got and got[0]['frame_id']==1 and got[0]['x']==1.25 and got[1]==data
        assert recv.completed_frames==[(m['stream_id'],1)]
    finally:sock.close();recv.close()

def test_udp_relay_preserves_jpeg_and_metadata():
    import subprocess, sys
    recv=Receiver('127.0.0.1',0,robot_id=1).start()
    probe=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);probe.bind(('127.0.0.1',0));port=probe.getsockname()[1];probe.close()
    relay=subprocess.Popen([sys.executable,'-m','strawberry_transport.relay','--bind','127.0.0.1','--port',str(port),'--target','127.0.0.1','--target-port',str(recv.sock.getsockname()[1])],stdout=subprocess.DEVNULL)
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:
        time.sleep(.2);m=metadata();data=b'frame-payload'*1000
        for packet in packetize(data,m):sock.sendto(packet,('127.0.0.1',port))
        end=time.monotonic()+2
        while not recv.get() and time.monotonic()<end:time.sleep(.01)
        got=recv.get();assert got and got[0]['stream_id']==m['stream_id'] and got[0]['pose_timestamp']==m['pose_timestamp'] and got[1]==data
    finally:
        relay.terminate();relay.wait(timeout=3);sock.close();recv.close()

def test_relay_receive_buffer_configuration():
    from strawberry_transport.relay import open_receiver
    with pytest.raises(ValueError):open_receiver(('127.0.0.1',0),0)
    receiver=open_receiver(('127.0.0.1',0),4*1024*1024)
    try:
        assert receiver.getsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF)>0
        assert receiver.getsockname()[1]>0
    finally:receiver.close()

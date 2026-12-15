"""Bounded content-length MJPEG parser for the inspected existing stream."""
from email.message import Message


def parts(response):
    message = Message()
    message['Content-Type'] = response.headers.get('Content-Type','')
    if message.get_content_type() != 'multipart/x-mixed-replace' or not message.get_param('boundary'):
        raise ValueError('explicit multipart stream required')
    boundary = b'--'+message.get_param('boundary').encode('ascii')
    while True:
        line = response.readline(4097)
        if not line: return
        if len(line)>4096: raise ValueError('boundary length')
        if line.rstrip()!=boundary: continue
        headers = {}
        for _ in range(32):
            line = response.readline(4097)
            if line in (b'\r\n',b'\n'): break
            if len(line)>4096 or b':' not in line: raise ValueError('header')
            key,value = line.split(b':',1)
            headers[key.decode().lower()] = value.strip().decode()
        size = int(headers['content-length'])
        if not 0<size<=4*1024*1024: raise ValueError('JPEG size')
        jpeg = response.read(size)
        if len(jpeg)!=size: raise ValueError('truncated JPEG')
        yield headers,jpeg

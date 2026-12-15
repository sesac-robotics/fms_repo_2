"""Forward localhost HTTP and WebSocket TCP traffic into the existing Docker container."""
import argparse
import os
import socket
from socketserver import BaseRequestHandler,ThreadingTCPServer
import subprocess
import threading

RELAY="""
import os,selectors,socket,sys
port=int(sys.argv[1])
with socket.create_connection(('127.0.0.1',port),timeout=5) as sock:
    sock.settimeout(None)
    poll=selectors.DefaultSelector()
    poll.register(0,selectors.EVENT_READ)
    poll.register(sock,selectors.EVENT_READ)
    while True:
        for key,_ in poll.select():
            if key.fileobj==0:
                data=os.read(0,32768)
                if not data:
                    poll.unregister(0)
                    sock.shutdown(socket.SHUT_WR)
                else:
                    sock.sendall(data)
            else:
                data=sock.recv(32768)
                if not data:
                    sys.exit(0)
                sys.stdout.buffer.write(data)
                sys.stdout.buffer.flush()
"""


def serve(container,local_port,remote_port):
    class Relay(BaseRequestHandler):
        def handle(self):
            with subprocess.Popen(["docker","exec","-i",container,"python","-u","-c",RELAY,str(remote_port)],
                                  stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,bufsize=0) as process:
                def transmit():
                    try:
                        while data:=self.request.recv(32768):
                            process.stdin.write(data)
                    except OSError:
                        pass
                    finally:
                        process.stdin.close()
                incoming=threading.Thread(target=transmit,daemon=True)
                incoming.start()
                try:
                    while data:=os.read(process.stdout.fileno(),32768):
                        self.request.sendall(data)
                except OSError:
                    pass
                finally:
                    if process.poll() is None:
                        process.terminate()
                    try:
                        self.request.shutdown(socket.SHUT_RDWR)
                    except OSError:
                        pass
                    incoming.join(timeout=1)

    class Server(ThreadingTCPServer):
        allow_reuse_address=True
        daemon_threads=True

    with Server(("127.0.0.1",local_port),Relay) as server:
        print(f"Local AI monitoring: http://127.0.0.1:{local_port}/",flush=True)
        server.serve_forever()


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--container",default="strawberry-ai")
    p.add_argument("--port",type=int,default=8767)
    p.add_argument("--remote-port",type=int,default=8767)
    args=p.parse_args()
    serve(args.container,args.port,args.remote_port)

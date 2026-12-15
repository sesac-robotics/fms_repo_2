import socket
for port in (15112,19642):
    try:
        with socket.create_connection(('host.docker.internal',port),2):
            print(port,'reachable',flush=True)
    except OSError as error:
        print(port,repr(error),flush=True)

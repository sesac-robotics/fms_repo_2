"""Forward a Docker-only annotation service to Windows localhost using docker exec."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import subprocess

CLIENT = """
import http.client, json, sys
port, method, path, headers = sys.argv[1:]
client = http.client.HTTPConnection('127.0.0.1', int(port), timeout=20)
client.request(method, path, body=sys.stdin.buffer.read() if method == 'POST' else None,
               headers=json.loads(headers))
response = client.getresponse()
print(json.dumps([response.status, response.getheader('Content-Type')]), flush=True)
sys.stdout.buffer.write(response.read())
"""


def forward(container, local_port, remote_port):
    class Handler(BaseHTTPRequestHandler):
        def proxy(self):
            length = int(self.headers.get("Content-Length", 0))
            host = self.headers.get("Host", "").partition(":")[0]
            if host not in {"127.0.0.1", "localhost"} or self.path.startswith("//") or not 0 <= length < 65536:
                self.send_error(400)
                return
            headers = {key: self.headers[key] for key in ("X-Annotation-Token", "Content-Type")
                       if key in self.headers}
            command = ["docker", "exec", "-i", container, "python", "-c", CLIENT,
                       str(remote_port), self.command, self.path, json.dumps(headers)]
            try:
                response = subprocess.run(command, input=self.rfile.read(length), capture_output=True,
                                          check=True, timeout=25)
                head, body = response.stdout.split(b"\n", 1)
                status, content_type = json.loads(head)
            except (subprocess.SubprocessError, OSError, ValueError):
                self.send_error(502, "Container annotation service is unavailable")
                return
            self.send_response(status)
            self.send_header("Content-Type", content_type or "application/octet-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        do_GET = proxy
        do_POST = proxy

    with ThreadingHTTPServer(("127.0.0.1", local_port), Handler) as server:
        print(f"Annotation UI: http://127.0.0.1:{server.server_port}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--container", default="strawberry-ai")
    parser.add_argument("--local-port", type=int, default=8765)
    parser.add_argument("--remote-port", type=int, default=8765)
    opts = parser.parse_args()
    forward(opts.container, opts.local_port, opts.remote_port)

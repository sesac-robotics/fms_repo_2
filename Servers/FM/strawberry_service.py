"""FM integration boundary for the strawberry AI worker and UDP relay."""
from __future__ import annotations
import os
import sys
import threading
from pathlib import Path
import httpx
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from strawberry_transport.relay import run
from Servers.AI.app.archive_manifest import TOKEN_HEADER

class StrawberryService:
    def __init__(self, url, relay_bind, relay_port, ai_host, ai_port):
        self.http=httpx.Client(base_url=url.rstrip('/'),timeout=3)
        self.relay_args=((relay_bind,relay_port),(ai_host,ai_port))
        token = os.getenv("STRAWBERRY_ARCHIVE_TOKEN")
        self.archive_headers = {TOKEN_HEADER: token} if token else {}
        self.thread=None
    def start(self):
        self.thread=threading.Thread(target=run,args=self.relay_args,daemon=True,name='strawberry-udp-relay');self.thread.start()
    def start_session(self, payload, *, managed=False):
        response=self.http.post('/strawberry/session/start',json=payload,
                                headers=self.archive_headers if managed else None)
        response.raise_for_status()
        return response.json()
    def confirm_archive(self, manifest):
        response = self.http.post(f"/strawberry/sessions/{manifest['session_id']}/archive-ack",
                                  json=manifest, headers=self.archive_headers, timeout=30)
        response.raise_for_status()
        return response.json()
    def stop_session(self, session_id=None):
        response=self.http.post('/strawberry/session/stop', params={"session_id": session_id} if session_id else None);response.raise_for_status();return response.json()
    def sessions(self, task_id=None):
        return self.read('/strawberry/sessions', params={'task_id': task_id} if task_id is not None else None)
    def results(self,session,limit,offset):
        if not session.startswith('run_') or '/' in session or '\\' in session:raise ValueError('invalid session')
        return self.read(f'/strawberry/sessions/{session}/results', params={'limit': limit, 'offset': offset})

    def read(self, path, params=None):
        response = self.http.get(path, params=params)
        response.raise_for_status()
        return response.json()

    def open_media(self, path):
        response = self.http.send(self.http.build_request('GET', path), stream=True)
        try:
            response.raise_for_status()
        except httpx.HTTPError:
            response.close()
            raise
        return response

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

class StrawberryService:
    def __init__(self, url, relay_bind, relay_port, ai_host, ai_port):
        self.http=httpx.Client(base_url=url.rstrip('/'),timeout=10)
        self.relay_args=((relay_bind,relay_port),(ai_host,ai_port))
        self.thread=None
    def start(self):
        self.thread=threading.Thread(target=run,args=self.relay_args,daemon=True,name='strawberry-udp-relay');self.thread.start()
    def start_session(self, payload):
        response=self.http.post('/strawberry/session/start',json=payload);response.raise_for_status();return response.json()
    def stop_session(self):
        response=self.http.post('/strawberry/session/stop');response.raise_for_status();return response.json()
    def sessions(self):
        response=self.http.get('/strawberry/sessions');response.raise_for_status();return response.json()
    def results(self,session,limit,offset):
        if not session.startswith('run_') or '/' in session or '\\' in session:raise ValueError('invalid session')
        response=self.http.get('/strawberry/sessions/'+session+'/results',params={'limit':limit,'offset':offset});response.raise_for_status();return response.json()

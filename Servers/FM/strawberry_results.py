"""Read completed AI inspection results for an FM-owned durable consumer.

The caller must persist accepted object UUIDs and its offset atomically with its
own storage. A failed callback leaves the offset unchanged for safe replay.
"""
from __future__ import annotations
import httpx

class StrawberryResultsClient:
    def __init__(self, base_url, *, timeout=10, client=None):
        self.client = client or httpx.Client(base_url=base_url.rstrip('/'), timeout=timeout)
        self.owns_client = client is None

    def collect(self, session, accept, *, offset=0, page_size=100):
        if not session.startswith('run_') or '/' in session or '\\' in session:
            raise ValueError('invalid session')
        if offset < 0 or not 1 <= page_size <= 1000:
            raise ValueError('invalid pagination')
        status = self.client.get('/strawberry/sessions')
        status.raise_for_status()
        sessions = status.json().get('sessions', [])
        selected = next((x for x in sessions if x.get('session') == session), None)
        if not selected:
            raise ValueError('session not found')
        if selected.get('status') not in ('COMPLETED', 'FAILED', 'CANCELLED'):
            raise RuntimeError('session is not final; pagination may shift')
        while True:
            response = self.client.get(f'/strawberry/sessions/{session}/results', params={'limit': page_size, 'offset': offset})
            response.raise_for_status()
            rows = response.json()['results']
            for row in rows:
                accept(row['object_uuid'], row['result'])
                offset += 1
            if len(rows) < page_size:
                return offset

    def close(self):
        if self.owns_client:
            self.client.close()

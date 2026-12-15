"""Test-only subprocess: actual worker, tracker, queue and video with stub models."""
import json
import os
import signal
import sqlite3
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
class WorkerSystemTest(unittest.TestCase):
    def test_no_input_waits_until_shutdown(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); status=root/'engine.json'
            env={**os.environ,'STRAWBERRY_INPUT':'','STRAWBERRY_RUNS_DIR':str(root/'runs'),'STRAWBERRY_STATUS_FILE':str(status),'STRAWBERRY_MIN_FREE':'0','PYTHONDONTWRITEBYTECODE':'1','OPENBLAS_NUM_THREADS':'1'}
            child=subprocess.Popen([sys.executable,str(ROOT/'tests'/'fake_worker_entry.py')],cwd=ROOT,env=env,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True)
            try:
                until=time.monotonic()+20; current={}
                while time.monotonic()<until:
                    if status.exists():
                        try: current=json.loads(status.read_text())
                        except ValueError: pass
                    if current.get('state') in ('ready','failed') or child.poll() is not None: break
                    time.sleep(.05)
                self.assertEqual(current.get('input'),'idle',str(current))
                self.assertIsNone(child.poll())
                child.send_signal(signal.SIGTERM)
                self.assertEqual(child.wait(timeout=8),0)
            finally:
                if child.poll() is None: child.kill(); child.wait()
                child.stderr.close()

    def test_invalid_input_is_failed_not_completed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); status=root/'engine.json'
            env={**os.environ,'STRAWBERRY_INPUT':str(root/'missing.avi'),'STRAWBERRY_RUNS_DIR':str(root/'runs'),'STRAWBERRY_STATUS_FILE':str(status),'STRAWBERRY_MIN_FREE':'0','PYTHONDONTWRITEBYTECODE':'1','OPENBLAS_NUM_THREADS':'1'}
            child=subprocess.run([sys.executable,str(ROOT/'tests'/'fake_worker_entry.py')],cwd=ROOT,env=env,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True,timeout=20)
            self.assertNotEqual(child.returncode,0)
            self.assertEqual(json.loads(status.read_text())['state'],'failed')
            self.assertEqual(json.loads((root/'runs'/'run_active'/'session_status.json').read_text())['status'],'FAILED')

    def test_video_lifecycle_and_durable_result(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); video=root/'video.avi'; status=root/'engine.json'
            writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*'MJPG'),10,(160,100))
            self.assertTrue(writer.isOpened())
            rng=np.random.default_rng(4)
            for _ in range(12): writer.write(rng.integers(30,210,(100,160,3),dtype=np.uint8))
            writer.release()
            env={**os.environ,'STRAWBERRY_INPUT':str(video),'STRAWBERRY_RUNS_DIR':str(root/'runs'), 'STRAWBERRY_STATUS_FILE':str(status),'STRAWBERRY_INPUT_FPS':'10','STRAWBERRY_PROCESSING_FPS':'10','STRAWBERRY_RECORD_VIDEO':'0','STRAWBERRY_MIN_FREE':'0','PYTHONDONTWRITEBYTECODE':'1','OPENBLAS_NUM_THREADS':'1'}
            child=subprocess.Popen([sys.executable,str(ROOT/'tests'/'fake_worker_entry.py')],cwd=ROOT,env=env,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True)
            try:
                until=time.monotonic()+25; current={}
                while time.monotonic()<until:
                    if status.exists():
                        try: current=json.loads(status.read_text())
                        except ValueError: pass
                    if current.get('state')=='failed' or current.get('input')=='finished' or child.poll() is not None: break
                    time.sleep(.05)
                self.assertEqual(current.get('input'),'finished',f'{current}, exit={child.poll()}')
                run=root/'runs'/'run_active'
                self.assertEqual(json.loads((run/'session_status.json').read_text())['status'],'COMPLETED')
                self.assertTrue((run/'preview.jpg').is_file())
                with sqlite3.connect(run/'durable_spool'/'spool.sqlite') as db:
                    rows=db.execute('SELECT result FROM final_results').fetchall()
                self.assertTrue(rows)
                self.assertEqual(json.loads(rows[0][0])['attributes']['disease']['state'],'UNKNOWN')
                child.send_signal(signal.SIGTERM)
                self.assertEqual(child.wait(timeout=8),0)
            finally:
                if child.poll() is None: child.kill(); child.wait()
                child.stderr.close()

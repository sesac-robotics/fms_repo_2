import json
import sys
import tempfile
import unittest
from pathlib import Path
from app.engine_process import EngineProcess

class EngineProcessTest(unittest.TestCase):
    def test_ready_and_graceful_shutdown(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); status=root/'status.json'; child=root/'worker.py'
            child.write_text("import json,signal,sys,time\nfrom pathlib import Path\np=Path(sys.argv[1])\ndef stop(*args):\n p.write_text(json.dumps({'state':'stopped'})); sys.exit(0)\nsignal.signal(signal.SIGTERM,stop)\np.write_text(json.dumps({'state':'ready'}))\nwhile True: time.sleep(.05)\n")
            engine=EngineProcess([sys.executable,str(child),str(status)],status,root,timeout=3,shutdown_timeout=3)
            try:
                engine.start(); self.assertEqual(engine.status()['state'],'ready'); engine.stop()
                self.assertEqual(json.loads(status.read_text())['state'],'stopped')
                self.assertEqual(engine.process.returncode,0)
            finally: engine.stop()
    def test_initialization_failure_is_not_ready(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); status=root/'status.json'; child=root/'worker.py'
            child.write_text("import json,sys; from pathlib import Path; Path(sys.argv[1]).write_text(json.dumps({'state':'failed','error':'model missing'})); sys.exit(1)")
            engine=EngineProcess([sys.executable,str(child),str(status)],status,root,timeout=3,shutdown_timeout=3)
            with self.assertRaisesRegex(RuntimeError,'model missing'): engine.start()
    def test_second_engine_cannot_claim_same_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); status=root/'status.json'; child=root/'worker.py'
            child.write_text("import json,sys,time; from pathlib import Path; Path(sys.argv[1]).write_text(json.dumps({'state':'ready'})); time.sleep(30)")
            one=EngineProcess([sys.executable,str(child),str(status)],status,root,timeout=3,shutdown_timeout=2)
            two=EngineProcess([sys.executable,str(child),str(status)],status,root,timeout=3,shutdown_timeout=2)
            try:
                one.start()
                with self.assertRaisesRegex(RuntimeError,'another strawberry engine'):
                    two.start()
                self.assertEqual(one.status()['state'],'ready')
            finally: one.stop()
    def test_startup_timeout_stops_child(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); child=root/'worker.py'; child.write_text('import time; time.sleep(30)')
            engine=EngineProcess([sys.executable,str(child)],root/'status.json',root,timeout=.2,shutdown_timeout=2)
            with self.assertRaises(TimeoutError): engine.start()
            self.assertIsNotNone(engine.process.poll())

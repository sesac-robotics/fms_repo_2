import asyncio
import os
import tempfile
import unittest
from unittest.mock import AsyncMock, patch
from types import SimpleNamespace
from app.main import app, lifespan, follow_register, follow_track, RegisterRequest, TrackRequest, health

class FakeEngine:
    def __init__(self, command, status_path, cwd, **kwargs):
        self.command=command; self.started=False; self.stopped=False
    def start(self): self.started=True
    def stop(self): self.stopped=True
    def status(self): return {'state':'ready' if self.started and not self.stopped else 'failed'}

async def immediate(fn, *args):
    return fn(*args)

class ServerLifecycleTest(unittest.TestCase):
    def test_lifespan_and_existing_follow_proxy(self):
        async def run():
            with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {'STRAWBERRY_PYTHON':'/fake/python','STRAWBERRY_RUNS_DIR':tmp}), patch('app.main.EngineProcess', FakeEngine), patch('app.main.asyncio.to_thread', immediate):
                async with lifespan(app):
                    engine=app.state.engine
                    self.assertTrue((await health(SimpleNamespace(app=app)))['strawberry_ready'])
                    with patch('app.main.forward',new_callable=AsyncMock,return_value={'ok':True}) as forward:
                        self.assertEqual(await follow_register(RegisterRequest(robot_id=1,task_id=1,image='x')),{'ok':True})
                        self.assertEqual(await follow_track(TrackRequest(robot_id=1,person_id='p',image='x')),{'ok':True})
                        self.assertEqual([c.args[1] for c in forward.call_args_list],['/follow/register','/follow/track'])
                self.assertTrue(engine.stopped)
                self.assertIsNone(app.state.engine)
        asyncio.run(run())

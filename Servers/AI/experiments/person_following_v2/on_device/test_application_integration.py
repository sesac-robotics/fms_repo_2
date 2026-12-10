"""Real spawned-app CPU fault tests; no camera/device, all outputs zero."""
import argparse
import json
from pathlib import Path
import time
import unittest
from application import launch_app

CONTROLLER = None


class ApplicationTests(unittest.TestCase):
    def setUp(self):
        self.process,self.channel = launch_app(CONTROLLER,Path(__file__).with_name('fake_blocking_inference.py'),100_000_000)
        self.call('open',binding=dict(source='fixture',epoch=1,target_id=3,generation=1))

    def tearDown(self):
        if self.process.is_alive():
            try: self.call('shutdown')
            except Exception: pass
        self.process.join(3)
        if self.process.is_alive(): self.process.kill()
        self.channel.close()

    def call(self,action,**fields):
        self.channel.send(dict(action=action,**fields))
        self.assertTrue(self.channel.poll(3),'app control loop stalled')
        return self.channel.recv()

    def packet(self,epoch=1,sequence=1):
        return json.dumps(dict(schema_version=1,source='fixture',source_epoch=epoch,
            sequence=sequence,frame_sequence=sequence,capture_clock_id='untrusted-fixture',
            capture_time_ns=1,publish_time_ns=2,target_id=3,lock_generation=1,
            status='valid',bbox_xyxy=[.2,.2,.5,.9],confidence=.9,range_m=None,bearing_rad=None))

    def until(self,predicate,limit=2):
        deadline = time.monotonic()+limit
        while time.monotonic()<deadline:
            state = self.call('snapshot')
            if predicate(state): return state
            time.sleep(.005)
        self.fail('condition did not arrive: '+str(state))

    def seed(self,epoch=1):
        self.assertTrue(self.call('submit',job=dict(payload=self.packet(epoch)))['ok'])
        return self.until(lambda s:s['latest'] is not None)

    def assert_zero(self,state):
        self.assertTrue(state['outputs'])
        self.assertTrue(all(output==[0.,0.] for output in state['outputs']))

    def test_watchdog_while_inference_holds_gil(self):
        seeded = self.seed()
        self.call('submit',job=dict(payload=self.packet(sequence=2),busy_s=1.))
        state = self.until(lambda s:s['latest'] is None and any(e.get('reason')=='deadline' for e in s['events']))
        delivered = next(e for e in state['events'] if e['kind']=='delivered')
        invalidated = next(e for e in state['events'] if e.get('reason')=='deadline')
        delay_ms = (invalidated['time_ns']-delivered['time_ns'])/1e6
        self.assertGreaterEqual(delay_ms,100)
        self.assertLess(delay_ms,250,'watchdog scheduling delay exceeded CPU-test bound')
        self.assertGreater(state['active_workers'],0,'blocking inference was not still running')
        self.assert_zero(state)
        print(json.dumps(dict(test='blocking_watchdog',invalidation_ms=delay_ms,outputs=state['outputs'])))

    def test_kill_and_explicit_eof_without_terminal_packet(self):
        self.seed()
        self.call('submit',job=dict(payload=self.packet(sequence=2),busy_s=1.))
        self.call('kill_worker')
        state = self.until(lambda s:s['latest'] is None and any(e.get('reason')=='worker_eof' for e in s['events']))
        self.assert_zero(state)
        self.call('open',binding=dict(source='fixture',epoch=2,target_id=3,generation=1))
        self.seed(2)
        self.call('eof')
        state = self.call('snapshot')
        self.assertIsNone(state['latest'])
        self.assert_zero(state)
        print(json.dumps(dict(test='kill_and_eof',reasons=[e.get('reason') for e in state['events'] if e['kind']=='invalidated'])))

    def test_retired_callback_cannot_mutate_new_controller(self):
        # Old worker continues while a new session/controller is bound.
        old = self.call('snapshot')['token']
        self.call('submit',job=dict(payload=self.packet(),busy_s=.4))
        self.call('eof')
        opened = self.call('open',binding=dict(source='fixture',epoch=2,target_id=3,generation=1))
        self.assertNotEqual(old,opened['token'])
        self.seed(2)
        state = self.until(lambda s:s['rejected']>=1)
        rejected = [e for e in state['events'] if e['kind']=='retired_result_rejected']
        self.assertEqual(rejected[0]['session'],old)
        # New session may have expired independently; no old callback delivered.
        self.assertFalse(any(e['kind']=='delivered' and e['token']==old for e in state['events']))
        self.assert_zero(state)
        print(json.dumps(dict(test='old_callback',rejected=state['rejected'],events=state['events'])))

    def test_capacity_one_pending_overwrites(self):
        self.call('submit',job=dict(payload=self.packet(),busy_s=.15))
        self.call('submit',job=dict(payload=self.packet(sequence=2)))
        self.call('submit',job=dict(payload=self.packet(sequence=3)))
        state = self.until(lambda s:sum(e['kind']=='delivered' for e in s['events'])==2)
        sequences = [e['sequence'] for e in state['events'] if e['kind']=='delivered']
        self.assertEqual(sequences,[1,3])
        self.assert_zero(state)
        print(json.dumps(dict(test='capacity_one',delivered_sequences=sequences)))

    def test_direct_receive_ack_without_workers_and_retired_token(self):
        token = self.call('snapshot')['token']
        ack = self.call('receive_v1',payload=self.packet(),token=token)
        self.assertTrue(ack['ok'])
        self.assertTrue(ack['accepted'])
        self.call('eof')
        new = self.call('open',binding=dict(source='fixture',epoch=2,target_id=3,generation=1))
        self.assertFalse(self.call('receive_v1',payload=self.packet(),token=token)['ok'])
        self.assertIsNone(self.call('snapshot')['latest'])
        self.assertTrue(self.call('receive_v1',payload=self.packet(2),token=new['token'])['ok'])
        state = self.until(lambda s:s['latest'] is None and s['token'] is None)
        self.assertFalse(any(e['kind']=='worker_started' for e in state['events']))
        self.assert_zero(state)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--controller-module',required=True)
    args,rest = parser.parse_known_args()
    CONTROLLER = str(Path(args.controller_module).resolve(strict=True))
    unittest.main(argv=[__file__,*rest])

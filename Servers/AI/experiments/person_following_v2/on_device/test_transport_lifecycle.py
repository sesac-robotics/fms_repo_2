import json
import unittest
from observation import Publisher, LatestReceiver
from transport_lifecycle import ControllerTransport, finish


class EndTests(unittest.TestCase):
    def setup_live(self):
        p = Publisher('fixture',100,0)
        r = LatestReceiver(100,'fixture',0)
        self.assertTrue(r.receive(p.publish(1,0,[0,0,1,1],target_id=1,now_ns=1),10))
        return p,r

    def test_terminal_and_disconnect(self):
        p,r = self.setup_live()
        packets = []
        finish(p,1,20,packets.append,r.disconnect,1,1)
        packet = json.loads(packets[0])
        self.assertEqual(packet['status'],'invalid')
        self.assertIsNone(packet['bbox_xyxy'])
        self.assertEqual(packet['frame_sequence'],2)
        self.assertIsNone(r.latest)
        self.assertIsNone(r.read(21))

    def test_broken_send_still_disconnects(self):
        p,r = self.setup_live()
        def fail(payload): raise OSError('closed transport')
        with self.assertRaises(OSError): finish(p,1,20,fail,r.disconnect)
        self.assertIsNone(r.latest)

    def test_eof_without_packet_and_deadline(self):
        for event in ('eof','deadline'):
            with self.subTest(event=event):
                _,r = self.setup_live()
                bridge = ControllerTransport(r,100)
                self.assertTrue(bridge.received(10))
                self.assertTrue(bridge.poll(110))
                if event == 'eof': bridge.eof()
                else: self.assertFalse(bridge.poll(111))
                self.assertIsNone(r.latest)
                self.assertFalse(bridge.received(112))

    def test_receiver_timeout_clears_cache(self):
        _,r = self.setup_live()
        self.assertIsNone(r.read(111))
        self.assertIsNone(r.latest)

    def test_late_packet_cannot_revive_session_without_poll(self):
        p,r = self.setup_live()
        bridge = ControllerTransport(r,100)
        bridge.received(10)
        self.assertFalse(bridge.received(111))
        self.assertIsNone(r.latest)
        _,r = self.setup_live()
        self.assertFalse(r.receive(p.publish(2,100,[0,0,1,1],target_id=1,now_ns=101),111))
        self.assertIsNone(r.latest)


if __name__ == '__main__':
    unittest.main()

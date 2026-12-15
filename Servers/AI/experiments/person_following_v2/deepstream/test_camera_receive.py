import asyncio
import io
import unittest
from camera_receive import parts, metadata, Frame, FrameSlot
from camera_receive import NoRedirect


class Response(io.BytesIO):
    headers={'Content-Type':'multipart/x-mixed-replace; boundary=frame'}


class CameraTests(unittest.IsolatedAsyncioTestCase):
    def test_current_and_legacy(self):
        jpeg=b'\xff\xd8fixture\xff\xd9'
        for length in (b'', f'Content-Length: {len(jpeg)}\r\n'.encode()):
            body=b'--frame\r\nContent-Type: image/jpeg\r\n'+length+b'\r\n'+jpeg+b'\r\n--frame--\r\n'
            self.assertEqual(list(parts(Response(body)))[0][1], jpeg)
        self.assertEqual(metadata({}), (None,None,None))
        self.assertEqual(metadata({'x-capture-timestamp-ns':'123','x-clock-domain':'unix_realtime_ns','x-frame-id':'7'}), (123,'unix_realtime_ns',7))

    def test_invalid_parts(self):
        with self.assertRaises(ValueError):
            NoRedirect().redirect_request(None,None,302,'redirect',{},'http://unapproved/video_feed')
        for body in (b'bad\r\n', b'--frame\r\nContent-Length: 9000000\r\n\r\n',
                     b'--frame\r\nContent-Length: 4\r\n\r\nx'):
            with self.assertRaises(ValueError):
                list(parts(Response(body)))

    async def test_thread_latest_notification_coalescing(self):
        slot=FrameSlot(asyncio.get_running_loop())
        def produce():
            for sequence in range(10000):
                slot.offer(Frame(sequence,b'jpeg',sequence,None,None,None))
        await asyncio.to_thread(produce)
        self.assertEqual((await slot.take()).sequence,9999)
        self.assertEqual(slot.replaced,9999)
        self.assertFalse(slot.pending)
        self.assertIsNone(slot.slot)

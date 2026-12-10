"""Focused actual disconnect implementation joins its observer thread."""
import threading,time
from simultaneous_controller import Controller
c=Controller.__new__(Controller)
c.lock=threading.RLock();c.latest=({},1);c.stop_event=threading.Event()
c.thread=threading.Thread(target=lambda:c.stop_event.wait(2))
c.thread.start();c.disconnect()
assert c.latest is None and not c.thread.is_alive()
print('disconnect observer join passed')

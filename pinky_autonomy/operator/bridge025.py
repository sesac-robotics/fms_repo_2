"""050 on-host adapter. Loads the unmodified 025 module from the working directory."""
import sys,time,threading,json,os
from handoff import Clearance,Channel

def adapt(module,namespace):
    from std_msgs.msg import String
    observer=Clearance()
    class Drive(module.AisleDrive):
        def command(self,points,pose,now=None):
            result=super().command(points,pose,now)
            if now is not None:
                observer.observe(pose,self.heading,self.width,self._to_aisle(points),now)
            return result

    class Onboard(module.Onboard):
        def __init__(self,args):
            if args.local_start or args.short_test_state!='AUTO' or not args.lidar_guard:
                raise ValueError('050 requires remote AUTO and lidar guard')
            super().__init__(args)
            self.channel=Channel()
            self.session_lock=threading.RLock()
            self.frame_req=(0,False,0.)
            self.reply=self.create_publisher(String,namespace+'/state',10)
            self.create_subscription(String,namespace+'/request',self.control,10)

        def on_enable(self,msg):
            # Ignore the legacy Bool even if an old operator is on the same domain.
            pass

        def control(self,msg):
            try:
                req,stamp,go=json.loads(msg.data)
            except (TypeError,ValueError):
                return
            with self.session_lock:
                if self.channel.accept(req,stamp,go,time.monotonic()):
                    with self.lock:
                        self.enable_t=stamp if go else -1e9
                    if not go:
                        self.stop()

        def snapshot(self):
            with self.session_lock:
                values=super().snapshot()
                if self.frame_req[0]!=self.channel.token:
                    observer.__init__()
                self.frame_req=(self.channel.token,self.channel.active,time.monotonic())
                return values

        def send(self,lin,ang):
            with self.session_lock:
                if (not self.channel.active or self.channel.token!=self.frame_req[0] or
                    time.monotonic()-self.channel.stamp>.5 or not self.frame_req[1]):
                    lin=ang=0.
                super().send(lin,ang)

        def status(self,text):
            with self.session_lock:
                token,active,t=self.frame_req
                if (token,active)!=(self.channel.token,self.channel.active):
                    return
                now=time.monotonic()
                if active and text.startswith('PAUSED'):
                    return
                margin=observer.margin if observer.updated and now-observer.updated<.45 else None
                self.reply.publish(String(data=json.dumps([token,t,text,margin],allow_nan=False)))

    return Drive,Onboard

if __name__=='__main__':
    sys.path.insert(0,os.getcwd())
    import path_follow_onboard as module
    module.AisleDrive,module.Onboard=adapt(module,os.environ['HANDOFF_NS'])
    module.main()

"""Existing application LocalController injection; no alternate launcher."""
from controller import Controller,NoMotionSink

class LocalController(Controller):
    def attach_local(self, core):
        self.local = core
        # The caller binds explicit selected source/session/target/generation.
        # Policy and real scan/TF/feedback are supplied independently to core.
    def receive_local(self,item,received_ns,ingress_ns,*,same_host_verified=False):
        if not hasattr(self,'local'):return False
        accepted=self.local.receive_local(item,received_ns,ingress_ns,same_host_verified=same_host_verified)
        self.latest=self.local.observation.latest
        return accepted
    def intent(self,now_ns,*,safety=None):
        # Existing app call without local evidence remains no-motion.
        return (0.,0.)
    def local_tick(self,tick_ns,wall_ns):
        core=getattr(self,'local',None)
        internal=(0.,0.) if core is None else core.proposal(tick_ns,wall_ns)
        return dict(internal_intent=internal,published=NoMotionSink().emit(internal),ready=False)
    def disconnect(self):
        super().disconnect()
        core=getattr(self,'local',None)
        if core is not None:core.stop()

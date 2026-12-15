from collections import Counter, OrderedDict
from dataclasses import asdict
from .contracts import ObjectState, InspectionResult

def containment(lesion, fruit):
    x1,y1,x2,y2=lesion;a,b,c,d=fruit
    inter=max(0,min(x2,c)-max(x1,a))*max(0,min(y2,d)-max(y1,b))
    return inter/max((x2-x1)*(y2-y1),1e-9)

class ObjectStore:
    """Single-writer state. Observations remain tied to their capture frame."""
    def __init__(self, history_limit=120, lost_frames=30, alarm_hits=3, ttl_frames=120, health_fresh_frames=30):
        if history_limit<1 or lost_frames<0 or alarm_hits<1 or ttl_frames<0:
            raise ValueError('invalid object-state lifetime/window settings')
        self.history_limit,self.lost_frames,self.alarm_hits,self.ttl_frames=history_limit,lost_frames,alarm_hits,ttl_frames
        if health_fresh_frames<0:raise ValueError('health_fresh_frames must be nonnegative')
        self.health_fresh_frames=health_fresh_frames
        self.scope=None; self.reset()

    def reset(self):
        self.scope=None;self.objects={};self.frames=OrderedDict();self.results=set();self.unlinked={};self.frame_observations=[]
        self.latest=-1;self.result_drops=Counter();self.frame_drops=0

    def begin(self, packet, detections, tracks):
        scope=packet.source_id,packet.session_id
        if self.scope != scope:
            self.reset();self.scope=scope
        if packet.frame_id <= self.latest:
            self.frame_drops+=1;return False
        self.latest=packet.frame_id
        self.frames[packet.key] = {t.track_id:t for t in tracks if t.observed}
        while len(self.frames)>self.history_limit:self.frames.popitem(last=False)
        by_id={d.detection_id:d for d in detections}
        current=set()
        for t in tracks:
            current.add(t.track_id)
            if not t.observed:continue
            state=self.objects.setdefault(t.track_id,ObjectState(
                ':'.join((*scope,t.track_id)),t.track_id,t.bbox,packet.frame_id))
            state.latest_bbox=t.bbox;state.last_frame=packet.frame_id;state.tracking_state='active'
            state.observations+=1
            detection=by_id.get(t.detection_id)
            if detection and detection.attributes.get('ripeness'):
                state.ripeness_observations.append(dict(frame_id=packet.frame_id,
                    label=detection.attributes['ripeness'],confidence=detection.confidence,
                    score_source='joint_detector',model_id=detection.model_id))
                state.ripeness_observations=state.ripeness_observations[-100:]
        for tid,state in self.objects.items():
            if tid not in current and state.tracking_state!='ended':
                state.tracking_state='ended' if packet.frame_id-state.last_frame>self.lost_frames else 'lost'
                if state.tracking_state=='ended':state.finalized=True
        return True

    def apply(self, result):
        if (result.source_id,result.session_id)!=self.scope:
            self.result_drops['wrong_session']+=1;return False
        # A request can fail then be retried with a NEW request ID, never apply twice.
        if result.request_id in self.results:
            self.result_drops['duplicate']+=1;return False
        if result.frame_key not in self.frames or self.latest-result.frame_id>self.ttl_frames:
            self.result_drops['expired']+=1;return False
        self.results.add(result.request_id)
        tracks=self.frames[result.frame_key]
        if result.track_id is not None and result.track_id not in tracks:
            self.result_drops['unknown_track']+=1;return False
        targets=[result.track_id] if result.track_id is not None else list(tracks)
        if result.kind not in ('disease','roi_attribute','ripeness'):
            if result.track_id is None:
                self.frame_observations.append(asdict(result));self.frame_observations=self.frame_observations[-100:]
                return True
            state=self.objects[result.track_id]
            if not any((o['model_id'],o['frame_id'],o['kind'])==(result.model_id,result.frame_id,result.kind)
                       for o in state.attribute_observations):
                state.attribute_observations.append(dict(model_id=result.model_id,frame_id=result.frame_id,
                    kind=result.kind,attributes=result.attributes,candidates=result.candidates,status=result.status,error=result.error))
                state.attribute_observations=state.attribute_observations[-100:]
            return True
        if result.kind=='ripeness':
            if result.track_id is None:
                self.result_drops['attribute_requires_track']+=1;return False
            state=self.objects[result.track_id]
            key=(result.model_id,result.frame_id)
            if not any((o['model_id'],o['frame_id'])==key for o in state.ripeness_observations):
                state.inspection_history.append(result.request_id)
                if result.status=='ok' and 'ripeness' in result.attributes:
                    state.ripeness_observations.append(dict(frame_id=result.frame_id,model_id=result.model_id,
                        score_source='classifier',**result.attributes['ripeness']))
                    state.ripeness_observations.sort(key=lambda o:o['frame_id'])
            return True
        if result.status != 'ok':
            for tid in targets:self._record(tid,result,'inspection_skipped' if result.status=='skipped' else 'inference_failed',None)
            return True
        attached={tid:[] for tid in targets}
        for index,c in enumerate(result.candidates):
            if result.track_id is not None:
                owner=result.track_id
            else:
                ranked=sorted([(containment(c['bbox'],t.bbox),tid) for tid,t in tracks.items()],reverse=True)
                owner=(ranked[0][1] if ranked and ranked[0][0]>=.6 and
                       (len(ranked)==1 or ranked[0][0]-ranked[1][0]>=.2) else None)
            if owner is None:
                key=f'{result.request_id}:{index}'
                self.unlinked[key]=dict(frame_id=result.frame_id,candidate=c,reason='ambiguous_or_unmatched',
                                        linked_to=None,request_id=result.request_id,model_id=result.model_id)
            else:attached[owner].append(c)
        priority={'disease':3,'suspect':2,'rejected':1}
        for tid,cs in attached.items():
            decision=max(cs,key=lambda c:priority.get(c['decision'],0))['decision'] if cs else 'no_candidate'
            self._record(tid,result,decision,cs)
        return True

    def _record(self,tid,result,decision,candidates,allow_merge=False):
        state=self.objects.get(tid)
        if state is None:return
        observation=dict(request_id=result.request_id,frame_id=result.frame_id,model_id=result.model_id,
                         decision=decision,candidates=candidates,error=result.error)
        # At most one state vote per model/frame, even if caller creates new request IDs.
        vote=(result.model_id,result.frame_id)
        existing=next((o for o in state.disease_observations if (o['model_id'],o['frame_id'])==vote),None)
        if existing:
            if allow_merge:
                merged=list(existing.get('candidates') or [])
                keys={(c.get('candidate_id'),tuple(c['bbox'])) for c in merged}
                for c in candidates or []:
                    key=c.get('candidate_id'),tuple(c['bbox'])
                    if key not in keys:merged.append(c);keys.add(key)
                candidates=merged
                rank={'disease':3,'suspect':2,'rejected':1}
                decision=max(merged,key=lambda c:rank[c['decision']])['decision']
                observation['decision']=decision;observation['candidates']=merged
                state.disease_observations.remove(existing)
            elif existing['decision'] in ('inference_failed','inspection_skipped') and decision not in ('inference_failed','inspection_skipped'):
                state.disease_observations.remove(existing)
            else:return
        state.disease_observations.append(observation)
        state.disease_observations.sort(key=lambda o:o['frame_id'])
        state.disease_observations=state.disease_observations[-100:]
        if result.request_id not in state.inspection_history:state.inspection_history.append(result.request_id)
        state.inspection_history=state.inspection_history[-100:]
        state.current_state=state.disease_observations[-1]['decision']
        # Rolling observations, each from a distinct captured frame. Failure is not normal.
        recent=state.disease_observations[-10:]
        hits=len({o['frame_id'] for o in recent if o['decision']=='disease'})
        state.cumulative_alarm |= hits>=self.alarm_hits

    def reconcile_unlinked(self, candidate_key, track_id, evidence_frame, projected_bbox=None, evidence=None):
        """Explicit, evidence-backed attachment; never nearest-current-box reassignment."""
        record=self.unlinked[candidate_key]
        frame=next((f for k,f in self.frames.items() if k[2]==evidence_frame),{})
        if record['linked_to'] is not None or track_id not in frame:
            return False
        box=record['candidate']['bbox']
        if evidence_frame!=record['frame_id']:
            # Later-frame association requires an explicit geometric/temporal projection.
            # The manager does not pretend two frames' coordinates are interchangeable.
            if projected_bbox is None or not evidence:return False
            box=projected_bbox
        ranked=sorted([(containment(box,t.bbox),tid) for tid,t in frame.items()],reverse=True)
        if not ranked or ranked[0][1]!=track_id or ranked[0][0]<.6:return False
        if len(ranked)>1 and ranked[0][0]-ranked[1][0]<.2:return False
        record['linked_to']=track_id
        record['association_evidence']=dict(frame_id=evidence_frame,projected_bbox=box,method=evidence)
        r=InspectionResult(record['request_id'],*self.scope,record['frame_id'],record['model_id'],[record['candidate']])
        self._record(track_id,r,record['candidate']['decision'],[record['candidate']],allow_merge=True)
        return True

    def snapshot(self):
        objects=[]
        for state in self.objects.values():
            row=state.to_dict()
            last=state.disease_observations[-1]['frame_id'] if state.disease_observations else None
            age=self.latest-last if last is not None else None
            fresh=age is not None and age<=self.health_fresh_frames
            row.update(last_inspection_frame=last,inspection_age_frames=age,inspection_fresh=fresh,
                       inspection_status=state.current_state if fresh or last is None else 'stale')
            objects.append(row)
        return dict(objects=objects,
            counts=dict(current=sum(s.tracking_state=='active' for s in self.objects.values()),
                cumulative_tracks=len(self.objects),alarmed_fruits=sum(s.cumulative_alarm for s in self.objects.values()),
                unlinked_candidates=sum(r['linked_to'] is None for r in self.unlinked.values()),
                unlinked_rejected=sum(r['linked_to'] is None and r['candidate']['decision']=='rejected' for r in self.unlinked.values()),
                unlinked_lesions=sum(r['linked_to'] is None and r['candidate']['decision'] in ('disease','suspect') for r in self.unlinked.values())),
            drops=dict(results=dict(self.result_drops),frames=self.frame_drops),
            unlinked=self.unlinked,frame_observations=self.frame_observations)

    def finish(self):
        for state in self.objects.values():
            state.tracking_state='ended';state.finalized=True

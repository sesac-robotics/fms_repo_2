"""Object observations, bounded scheduling and immutable finalization. One state writer."""
from collections import Counter,deque
from concurrent.futures import Future
from dataclasses import asdict,replace
import json
from pathlib import Path
import threading
import time
import uuid
import cv2
import numpy as np
from .contracts import InspectionRequest,result_for,json_default
from .object_models import Job
from .observations import ObservationPool,capture,intersection


class ObjectPipeline:
    def __init__(self,detector,tracker,models,config=None,output=None):
        self.detector,self.tracker=detector,tracker;self.config=config or {};self.mode=self.config.get('mode','D')
        if self.mode not in ('B','C','D'):raise ValueError('Object mode must be B/C/D; A uses preserved runner')
        self.models={c['model_id']:(adapter,c) for adapter,c in models}
        if len(self.models)!=len(models):raise ValueError('model_id must be unique')
        self.pool=ObservationPool(**self.config.get('observations',{}));self.records={};self.current={};self.scope=None
        self.queues={mid:deque() for mid in self.models};self.inflight=None;self.counters=Counter()
        self.rotation=0;self.closed=False;self.last_frame=-1;self.final_count=0;self.final_metrics=Counter()
        self.max_pending=self.config.get('max_pending_images',8);self.deadline=self.config.get('finalize_seconds',1.)
        self.max_objects=self.config.get('max_live_objects',256);self.latest_tracks=[];self.started=time.monotonic()
        if self.max_pending<1 or self.deadline<0 or self.max_objects<1:raise ValueError('invalid execution bounds')
        self.output=Path(output) if output else None;self.files={};self.recent_final=deque(maxlen=16)
        if self.output:
            self.output.mkdir(parents=True,exist_ok=True)
            for name in ('objects','inspections','observations','batches'):
                self.files[name]=(self.output/(name+'.jsonl')).open('a')

    def log(self,kind,row):
        if kind in self.files:
            self.files[kind].write(json.dumps(row,ensure_ascii=False,default=json_default)+'\n');self.files[kind].flush()

    def reset(self,scope):
        # Freeze the old session. In-flight work remains bound to its old object UUID.
        for record in list(self.records.values()):self.finalize(record,'session_reset')
        self.current.clear();self.scope=scope;self.last_frame=-1;self.tracker.reset()

    def process(self,packet,*,detections=None,tracks=None,media_timestamp=None):
        if self.closed:raise RuntimeError('pipeline closed')
        scope=(packet.source_id,packet.session_id)
        if scope!=self.scope:self.reset(scope)
        if packet.frame_id<=self.last_frame:self.counters['duplicate_or_old_frames']+=1;return None
        start=time.monotonic();self.last_frame=packet.frame_id;self.poll()
        if detections is None:
            from .adapters import deduplicate
            detections=deduplicate(self.detector.infer(packet),**self.config.get('nms',{'mode':'class_agnostic','iou':.7}))
        if tracks is None:tracks=self.tracker.update(packet,detections)
        if len({t.track_id for t in tracks})!=len(tracks):raise ValueError('duplicate tracker IDs')
        self.latest_tracks=tracks;byid={d.detection_id:d for d in detections};seen=set();stamp=packet.capture_timestamp if media_timestamp is None else media_timestamp
        current_observations={}
        for track in tracks:
            if not track.observed or track.detection_id not in byid:continue
            key=(*scope,track.track_id);uid=self.current.get(key);record=self.records.get(uid)
            if record is not None:
                old=record['bbox'];new=track.bbox
                distance=np.hypot((old[0]+old[2]-new[0]-new[2])/2,(old[1]+old[3]-new[1]-new[3])/2)
                size=max(old[2]-old[0],old[3]-old[1],new[2]-new[0],new[3]-new[1],1)
                if distance>self.config.get('jump_ratio',3.)*size:
                    record['tracking']='ended';record['closing_at']=start+self.deadline
                    record['end_reason']='identity_jump';self.current.pop(key,None);record=None
                    self.counters['identity_jumps']+=1
            if record is None:
                if len(self.records)>=self.max_objects:self.counters['object_capacity_drops']+=1;continue
                uid=uuid.uuid4().hex
                record=dict(object_id=uid,key=key,source_id=packet.source_id,session_id=packet.session_id,track_id=track.track_id,
                    first_frame=packet.frame_id,last_frame=packet.frame_id,first_observed_at=stamp,last_observed_at=stamp,
                    first_capture_monotonic=packet.capture_timestamp,
                    bbox=track.bbox,tracking='active',closing_at=None,end_reason=None,observations=0,eligible_observations=0,
                    models={mid:dict(status='uninspected',attempts=0,actual_images=0,attempted=[],results=[],pending=False,
                        last_frame=-10**9,best_requested_quality=-1.) for mid in self.models})
                self.records[uid]=record;self.current[key]=uid;self.counters['tracks_created']+=1
            uid=record['object_id'];seen.add(uid);record.update(last_frame=packet.frame_id,last_observed_at=stamp,bbox=track.bbox,tracking='active',closing_at=None)
            neighbor=[tuple(t.bbox) for t in tracks if t.observed and t.track_id!=track.track_id]
            obs=capture(packet,track,byid[track.detection_id],uid,stamp,neighbor,self.config.get('quality',{}))
            record['observations']+=1
            if obs is None:self.counters['invalid_observations']+=1;continue
            if any(c.get('scope')=='frame' for _,c in self.models.values()):
                # Frame association needs geometry, not another retained Crop array.
                current_observations[uid]=replace(obs,image=np.empty((0,0,3),np.uint8),mask=None,thumb=np.empty((0,0),np.uint8))
            record['eligible_observations']+=bool(obs.quality['eligible'])
            self.log('observations',obs.metadata())
            # B preserves periodic sampling; C/D use quality and diversity Top-K.
            if self.mode!='B' and not obs.quality['eligible']:self.counters['quality_rejected']+=1;continue
            if self.pool.add(obs,periodic=self.mode=='B') is None:self.counters['observation_drops']+=1
            elif uid in current_observations:current_observations[uid].mask=obs.mask
        for uid,record in list(self.records.items()):
            if uid in seen:continue
            if record['tracking']!='ended':
                delta=packet.frame_id-record['last_frame']
                if delta>self.config.get('lost_frames',30):
                    record.update(tracking='ended',closing_at=start+self.deadline,end_reason='tracking_ended')
                else:record['tracking']='lost'
        self.inspect_frame_models(packet,current_observations)
        self.schedule();self.dispatch();self.poll();self.expire()
        self.counters['frames']+=1
        return dict(frame_id=packet.frame_id,source_id=packet.source_id,session_id=packet.session_id,
            tracks=[asdict(t) for t in tracks],objects=[self.snapshot(r) for r in self.records.values()],
            process_ms=(time.monotonic()-start)*1000,pool_bytes=self.pool.bytes)

    def pending_images(self):return sum(len(q) for q in self.queues.values())+(len(self.inflight[1]) if self.inflight else 0)

    def eligible_for_inspection(self,record,mid):
        """Choose one retained observation using the same policy during streaming and drain."""
        cfg=self.models[mid][1];policy=cfg.get('policy',{});state=record['models'][mid]
        if cfg.get('scope')=='frame' or state['pending']:return None
        budget=policy.get('budget',3 if cfg.get('kind')=='ripeness' and self.mode=='D' else 5 if self.mode in ('B','D') else 1)
        if state['attempts']>=budget or record['last_frame']-state['last_frame']<policy.get('min_interval_frames',8):return None
        choices=[o for o in self.pool.for_object(record['object_id']) if o.observation_id not in state['attempted']]
        if not choices:return None
        obs=max(choices,key=lambda o:(o.quality['score'],o.frame_id));aggregate=self.aggregate(cfg,state['results'])
        improved=obs.quality['score']>=state['best_requested_quality']+policy.get('quality_gain',.08)
        if state['attempts']==0 or self.mode=='B' or aggregate['status'] in ('uncertain','failed') or improved or self.mode=='D' and cfg.get('kind')=='disease':return obs
        return None

    def schedule(self):
        if not self.models:return
        mids=list(self.models);mids=mids[self.rotation:]+mids[:self.rotation];self.rotation=(self.rotation+1)%len(mids)
        for mid in mids:
            adapter,cfg=self.models[mid];policy=cfg.get('policy',{})
            if cfg.get('scope')=='frame':continue
            default_budget=3 if cfg.get('kind')=='ripeness' else 5
            budget=policy.get('budget',default_budget if self.mode=='D' else 1 if self.mode=='C' else 5)
            candidates=[]
            for record in self.records.values():
                if record['closing_at'] is not None and time.monotonic()>record['closing_at']:continue
                state=record['models'][mid];obs=self.eligible_for_inspection(record,mid)
                if obs is None:continue
                candidates.append((state['attempts']>0,record['first_frame'],state['attempts'],record,obs))
            candidates.sort(key=lambda v:v[:3])
            submitted=0
            for _,_,_,record,obs in candidates:
                if submitted>=max(1,self.max_pending//max(len(mids),1)):break
                if self.pending_images()>=self.max_pending:self.counters['queue_capacity_deferrals']+=1;break
                state=record['models'][mid];req=InspectionRequest(uuid.uuid4().hex,obs.source_id,obs.session_id,obs.frame_id,
                    obs.image,track_id=obs.track_id,kind=cfg.get('kind','attribute'),transform=(1.,1.,float(obs.origin[0]),float(obs.origin[1])))
                job=Job(req,obs,mid,time.monotonic());self.queues[mid].append(job);obs.pins+=1
                state.update(status='pending',pending=True,last_frame=record['last_frame'],best_requested_quality=max(state['best_requested_quality'],obs.quality['score']))
                state['attempted'].append(obs.observation_id);state['attempts']+=1;self.counters['requests_submitted']+=1
                submitted+=1

    def inspect_frame_models(self,packet,observations):
        from .state import containment
        from dataclasses import replace
        for mid,(adapter,cfg) in self.models.items():
            if cfg.get('scope')!='frame' or (self.counters['frames']%cfg.get('every',10)):continue
            req=InspectionRequest(uuid.uuid4().hex,packet.source_id,packet.session_id,packet.frame_id,packet.image,kind=cfg.get('kind','disease'))
            started=time.monotonic()
            try:r=adapter.inspector.inspect(req)
            except Exception as exc:r=result_for(req,mid,status='failed',error=str(exc))
            finished=time.monotonic();adapter.counters['frame_calls']=adapter.counters.get('frame_calls',0)+1
            if hasattr(adapter.inspector,'namespace'):
                count=sum(bool(v) for v in (adapter.inspector.namespace['args'].imgsz,adapter.inspector.namespace['args'].imgsz2))
                for key in ('yolo_calls','yolo_images'):adapter.counters[key]=adapter.counters.get(key,0)+count
            attached={uid:[] for uid in observations}
            for c in r.candidates:
                ranked=sorted([(containment(c['bbox'],o.bbox),uid) for uid,o in observations.items()],reverse=True)
                if ranked and ranked[0][0]>=.6 and (len(ranked)==1 or ranked[0][0]-ranked[1][0]>=.2):attached[ranked[0][1]].append(c)
                else:self.counters['frame_unlinked_candidates']+=1
            for uid,obs in observations.items():
                state=self.records[uid]['models'][mid];cs=attached[uid];checks=[];qualified=False;uncertain=False
                for c in cs:
                    ok,reason=self.surface(Job(req,obs,mid,started),c);checks.append(dict(qualified=ok,reason=reason,bbox=c['bbox']))
                    if c['decision'] in ('disease','suspect'):
                        qualified|=ok and c['decision']=='disease'
                        uncertain|=not ok or c['decision']=='suspect'
                status='failed' if r.status!='ok' else 'abnormal_candidate' if qualified else 'uncertain' if uncertain else 'no_candidate' if not cs else 'valid'
                row=dict(object_id=uid,model_id=mid,observation_id=obs.observation_id,frame_id=obs.frame_id,
                    observed_at=obs.observed_at,requested_at=started,started_at=started,completed_at=finished,
                    latency_ms=(finished-started)*1000,queue_ms=0.,raw=asdict(replace(r,candidates=cs)),
                    accepted=True,status=status,surface_checks=checks,execution_scope='shared_full_frame',quality=obs.quality)
                state['results'].append(row);state['status']=status;state['attempts']+=1
                # Bound long-lived full-frame histories independently of ROI budgets.
                state['results']=state['results'][-100:]
                state['shared_frame_observations']=state.get('shared_frame_observations',0)+1
                self.log('inspections',row)

    def dispatch(self,force=False,nonblocking=False):
        if self.inflight:return
        for mid,q in sorted(self.queues.items(),key=lambda item:item[1][0].submitted_at if item[1] else float('inf')):
            if not q:continue
            cfg=self.models[mid][1];limit=cfg.get('batch_size',2)
            if limit<1:raise ValueError('batch_size must be positive')
            if not force and len(q)<limit and time.monotonic()-q[0].submitted_at<cfg.get('batch_wait_seconds',.02):continue
            jobs=[];pixels=0
            while q and len(jobs)<limit:
                nxt=q[0];n=nxt.observation.image.shape[0]*nxt.observation.image.shape[1]
                if n>cfg.get('batch_max_pixels',2_000_000):
                    q.popleft();self.counters['batch_pixel_drops']+=1
                    record=self.records.get(nxt.observation.object_id)
                    if record:
                        state=record['models'][mid];state['pending']=False;state['status']='failed'
                        now=time.monotonic();r=result_for(nxt.request,mid,status='skipped',error='batch pixel limit')
                        row=dict(object_id=nxt.observation.object_id,model_id=mid,observation_id=nxt.observation.observation_id,
                            frame_id=nxt.observation.frame_id,observed_at=nxt.observation.observed_at,requested_at=nxt.submitted_at,
                            started_at=None,completed_at=now,latency_ms=(now-nxt.submitted_at)*1000,raw=asdict(r),
                            accepted=True,status='failed',drop_reason='batch_pixel_limit')
                        state['results'].append(row);self.log('inspections',row)
                    self.pool.unpin(nxt.observation.observation_id);continue
                if jobs and pixels+n>cfg.get('batch_max_pixels',2_000_000):break
                jobs.append(q.popleft());pixels+=n
            if not jobs:continue
            future=Future();self.inflight=(future,jobs,mid);adapter=self.models[mid][0]
            for job in jobs:
                record=self.records.get(job.observation.object_id)
                if record:record['models'][mid]['status']='running'
            def work(adapter=adapter,jobs=jobs,future=future,mid=mid):
                future.set_running_or_notify_cancel();started=time.monotonic()
                try:
                    output=adapter.infer_many(jobs)
                    if len(output)!=len(jobs):raise ValueError('batch output count mismatch')
                    # Explicit request IDs permit remote/batch completion order reversal.
                    byid={r.request_id:r for r in output}
                    if len(byid)!=len(jobs) or set(byid)!={j.request.request_id for j in jobs}:raise ValueError('batch response identity mismatch')
                    output=[byid[j.request.request_id] for j in jobs]
                except Exception as exc:output=[result_for(j.request,mid,status='failed',error=str(exc)) for j in jobs]
                future.set_result((output,started,time.monotonic()))
            if self.config.get('execution','sequential')=='sequential' and not nonblocking:work()
            else:threading.Thread(target=work,daemon=True,name='crop-object-inspector').start()
            return

    def surface(self,job,candidate):
        obs=job.observation;box=candidate['bbox'];area=max((box[2]-box[0])*(box[3]-box[1]),1e-9)
        if intersection(box,obs.bbox)/area<.8:return False,'outside_target'
        if any(intersection(box,n)/area>.2 for n in obs.neighbors):return False,'neighbor_ambiguous'
        if obs.mask is None:return False,'bbox_only_unverified'
        x1,y1,x2,y2=box;ox,oy=obs.origin
        a,b=max(0,int(x1-ox)),max(0,int(y1-oy));c,d=min(obs.mask.shape[1],int(np.ceil(x2-ox))),min(obs.mask.shape[0],int(np.ceil(y2-oy)))
        if c<=a or d<=b or float(obs.mask[b:d,a:c].sum())/area<.8:return False,'outside_instance_mask'
        return True,'instance_mask'

    def poll(self):
        if not self.inflight or not self.inflight[0].done():return
        future,jobs,mid=self.inflight;outputs,started,finished=future.result();self.inflight=None
        self.counters['batches']+=1;self.counters['actual_input_images']+=len(jobs)
        self.log('batches',dict(model_id=mid,images=len(jobs),started_at=started,completed_at=finished,
            inference_ms=(finished-started)*1000,queue_ms=[(started-j.submitted_at)*1000 for j in jobs],adapter_counters=dict(getattr(self.models[mid][0],'counters',{}))))
        for job,result in zip(jobs,outputs):
            uid=job.observation.object_id;record=self.records.get(uid);cfg=self.models[mid][1]
            error=None
            if result.frame_key!=job.request.frame_key or result.track_id!=job.request.track_id or result.kind!=job.request.kind:
                error='response_identity_mismatch'
            if result.status=='ok' and result.model_id!=mid:error='model_identity_mismatch'
            if error:result=result_for(job.request,mid,status='failed',error=error)
            row=dict(object_id=uid,model_id=mid,observation_id=job.observation.observation_id,
                frame_id=job.observation.frame_id,observed_at=job.observation.observed_at,requested_at=job.submitted_at,
                started_at=started,completed_at=finished,queue_ms=(started-job.submitted_at)*1000,
                latency_ms=(finished-job.submitted_at)*1000,raw=asdict(result),
                quality=job.observation.quality,accepted=False,status='failed',surface_checks=[])
            if record is None:
                row['drop_reason']='object_finalized_or_old_session';self.counters['late_results']+=1
            else:
                state=record['models'][mid];state['pending']=False;state['actual_images']+=1
                if result.status!='ok':row['status']='failed'
                elif cfg.get('kind')=='ripeness':
                    attr=result.attributes.get('ripeness',{})
                    row['status']='valid' if attr.get('label') and attr.get('confidence',0)>=cfg.get('min_confidence',.6) and not result.attributes.get('uncertain',False) else 'uncertain'
                elif cfg.get('kind')=='disease':
                    if result.attributes.get('whole_crop_classification'):
                        attrs=result.attributes
                        row['status']='uncertain' if attrs.get('uncertain') else 'normal' if attrs.get('class_name')=='정상' else 'abnormal_candidate'
                        row['finding_scope']='whole selected RGB crop classification; no lesion location or complete surface guarantee'
                    else:
                        positives=[];uncertain=False;normal_candidates=[]
                        for c in result.candidates:
                            valid,reason=self.surface(job,c);row['surface_checks'].append(dict(bbox=c['bbox'],qualified=valid,reason=reason))
                            if c['decision'] in ('disease','suspect'):
                                if valid and c['decision']=='disease':positives.append(c)
                                else:uncertain=True
                            elif valid and c.get('resnet_class')=='정상' and c.get('v2_used'):
                                normal_candidates.append(c)
                        row['status']='abnormal_candidate' if positives else 'uncertain' if uncertain else 'normal' if normal_candidates else 'no_candidate' if not result.candidates else 'uncertain'
                        row['finding_scope']='visible_selected_crop_only; no_candidate is not healthy'
                else:row['status']='uncertain' if result.attributes.get('uncertain') else 'valid'
                if record['closing_at'] is not None and finished>record['closing_at']:
                    row['drop_reason']='finalization_deadline';self.counters['late_results']+=1
                else:
                    row['accepted']=True;state['results'].append(row);state['status']=row['status']
                    self.counters['inspection_failures']+=row['status']=='failed'
            self.log('inspections',row);self.pool.unpin(job.observation.observation_id)
        if self.closed and not self.inflight:
            for f in self.files.values():
                if not f.closed:f.close()

    @staticmethod
    def aggregate(cfg,rows):
        accepted=[r for r in rows if r['accepted']]
        if not accepted:return dict(status='uninspected')
        kind=cfg.get('kind')
        if kind=='ripeness':
            scores=Counter()
            for r in accepted:
                if r['status']=='valid':
                    v=r['raw']['attributes']['ripeness'];scores[v['label']]+=v['confidence']
            if not scores:return dict(status='failed' if all(r['status']=='failed' for r in accepted) else 'uncertain')
            label,score=scores.most_common(1)[0];consistency=score/sum(scores.values())
            return dict(status='valid' if consistency>=.7 else 'uncertain',label=label,consistency=consistency,
                aggregation='confidence-weighted observations; consistency is not model probability')
        if kind=='disease':
            # Credible surface-qualified positive evidence is never outvoted by negatives.
            if any(r['status']=='abnormal_candidate' for r in accepted):return dict(status='abnormal_candidate',alert=True)
            if any(r['status']=='uncertain' for r in accepted):return dict(status='uncertain',alert=False)
            if any(r['status']=='normal' for r in accepted):return dict(status='normal',scope='selected observation only; not whole fruit health',alert=False)
            if any(r['status']=='no_candidate' for r in accepted):return dict(status='no_candidate',scope='selected visible regions only',alert=False)
        usable=[r for r in accepted if r['status']=='valid']
        if usable:
            latest=max(usable,key=lambda r:(r['frame_id'],r['observed_at']))
            return dict(status='valid',attributes=latest['raw']['attributes'],aggregation='latest observation, not arrival order')
        return dict(status='failed' if all(r['status']=='failed' for r in accepted) else 'uncertain')

    def snapshot(self,record):
        models={}
        for mid,state in record['models'].items():
            aggregate=self.aggregate(self.models[mid][1],state['results'])
            last=max([r['frame_id'] for r in state['results']] or [-1])
            fresh=last>=0 and self.last_frame-last<=self.config.get('display_ttl_frames',30)
            models[mid]={**state,'aggregate':aggregate,'latest_observation_frame':last if last>=0 else None,
                'display_fresh':fresh,'display_status':aggregate['status'] if fresh or last<0 else 'historical_'+aggregate['status']}
        return {**{k:v for k,v in record.items() if k!='models'},'models':models}

    def finalize(self,record,reason):
        uid=record['object_id']
        # Cancel queued work, but an already running GPU batch cannot be cancelled.
        for mid,q in self.queues.items():
            remaining=deque()
            for job in q:
                if job.observation.object_id==uid:self.pool.unpin(job.observation.observation_id);self.counters['queued_cancelled']+=1
                else:remaining.append(job)
            self.queues[mid]=remaining
        row=self.snapshot(record);row['finalized_at']=time.monotonic();row['end_reason']=reason;row['inspection_ended']=True
        row['tracking']='ended'
        row['first_capture_to_final_ms']=max(0.,(row['finalized_at']-record['first_capture_monotonic'])*1000)
        row['closing_to_final_ms']=max(0.,(row['finalized_at']-(record['closing_at']-self.deadline))*1000) if record['closing_at'] is not None else 0.
        row['selected_observations']=[]
        for obs in self.pool.for_object(uid):
            meta=obs.metadata()
            if self.output:
                folder=self.output/'selected'/uid;folder.mkdir(parents=True,exist_ok=True)
                cv2.imwrite(str(folder/(obs.observation_id+'.png')),obs.image)
                if obs.mask is not None:cv2.imwrite(str(folder/(obs.observation_id+'_mask.png')),obs.mask.astype(np.uint8)*255)
            row['selected_observations'].append(meta)
        complete=True
        for mid,state in row['models'].items():
            was_pending=state['pending'];state['ended']=True;state['pending']=False
            if state['aggregate']['status']=='uninspected':
                state['aggregate']['status']='uninspectable' if not record['eligible_observations'] else 'uninspected'
            status=state['aggregate']['status'];kind=self.models[mid][1].get('kind')
            # Lack of a lesion candidate does not establish health of the fruit.
            state['outcome']=('uninspected' if status=='uninspected' else 'uninspectable' if status=='uninspectable'
                else 'failed' if status=='failed' else 'abnormal' if status=='abnormal_candidate'
                else 'insufficient' if status in ('uncertain','no_candidate') or kind=='disease' and status=='valid'
                else 'normal' if kind=='disease' and status=='normal' else 'inspected')
            accepted=[r for r in state['results'] if r.get('accepted') and r.get('raw',{}).get('status')=='ok']
            state['inspection_executed']=bool(accepted)
            state['completion_reason']=('inspection_result_available' if accepted else
                'no_quality_eligible_observation' if not record['eligible_observations'] else
                'deadline_with_pending_request' if was_pending else
                'attempt_failed_or_result_discarded' if state['attempts'] else
                'eligible_but_not_scheduled_or_retained')
            self.final_metrics[f'{mid}_eligible_tracks']+=bool(record['eligible_observations'])
            self.final_metrics[f'{mid}_inspected_eligible_tracks']+=bool(record['eligible_observations']) and bool(accepted)
            self.final_metrics[f'{mid}_outcome_{state["outcome"]}']+=1
            if self.models[mid][1].get('required',True) and state['aggregate']['status'] not in ('valid','normal','no_candidate','abnormal_candidate'):complete=False
            self.final_metrics['model_input_images']+=state['actual_images']
        row['execution_complete']=complete;row['surface_complete_verified']=False
        self.final_metrics['execution_complete']+=complete
        self.final_metrics['with_results']+=any(s['results'] for s in record['models'].values())
        self.final_metrics['uninspectable']+=not bool(record['eligible_observations'])
        self.final_count+=1;self.log('objects',row);self.recent_final.append(row)
        self.pool.discard_object(uid);self.records.pop(uid,None)
        if self.current.get(record['key'])==uid:self.current.pop(record['key'],None)

    def expire(self):
        now=time.monotonic()
        for record in list(self.records.values()):
            if record['closing_at'] is not None and now>=record['closing_at']:self.finalize(record,record['end_reason'] or 'deadline')

    def close(self):
        if self.closed:return
        now=time.monotonic()
        for record in self.records.values():
            record.update(tracking='ended',closing_at=min(record['closing_at'] or now+self.deadline,now+self.deadline),end_reason=record['end_reason'] or 'input_ended')
        # Deadline applies to result acceptance, independently of observation frame age.
        while self.records:
            self.poll();self.schedule();self.dispatch(force=True,nonblocking=True);self.poll()
            for record in list(self.records.values()):
                remaining=False
                for mid,state in record['models'].items():
                    if self.eligible_for_inspection(record,mid) is not None:remaining=True
                if not remaining and all(not s['pending'] for s in record['models'].values()):self.finalize(record,'input_ended')
            self.expire()
            if self.records:time.sleep(.002)
        self.closed=True
        for f in self.files.values():
            f.flush()
            if not self.inflight:f.close()

    def metrics(self):
        return dict(mode=self.mode,counters=dict(self.counters),final_objects=self.final_count,
            final_metrics=dict(self.final_metrics),observation_peak_bytes=self.pool.peak_bytes,
            observation_bytes=self.pool.bytes,observation_drops=self.pool.drops,
            pending_images=self.pending_images(),wall_seconds=time.monotonic()-self.started,
            models={mid:dict(getattr(model,'counters',{})) for mid,(model,_) in self.models.items()},
            input_counter_note='actual_input_images/model_input_images count adapter jobs, including reused detector attributes. GPU model calls/images are separate per-model counters; frame calls are shared, not one per fruit.',
            note='Execution coverage is Track-based, not physical-fruit or complete-surface accuracy')

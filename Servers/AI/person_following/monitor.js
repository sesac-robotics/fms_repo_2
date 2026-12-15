"use strict";
const $=id=>document.getElementById(id);
let token=document.querySelector('meta[name="token"]').content;
const board=$("frame");
let key=null, ws=null, snap=null, sampled=null, busy=false, seekEditing=false, sampledImage=null;
let frozen=false, painted=null, pendingTarget=null, lastDistance=-Infinity, lastStats=-Infinity, lastState="";
let sourceModes={};
let followState=null, followRequest=false, followPoll=false;

function message(value){$("message").textContent=value;}
function val(x,d=2){return x===null||x===undefined?"—":Number(x).toFixed(d);}
async function api(path,value){
 const options=value===undefined?{}:{method:"POST",headers:{"Content-Type":"application/json","X-Follow-Token":token},body:JSON.stringify(value)};
 let response=await fetch(path,options);
 if(response.status===403&&value!==undefined){
  const page=await fetch("/",{cache:"no-store"});
  if(page.ok){
   const html=new DOMParser().parseFromString(await page.text(),"text/html");
   const current=html.querySelector('meta[name="token"]')?.content;
   if(current&&current!==options.headers["X-Follow-Token"]){
    token=current;
    options.headers["X-Follow-Token"]=current;
    response=await fetch(path,options);
   }
  }
 }
 if(!response.ok){
  const err=await response.json().catch(()=>({}));
  const error=Error(typeof err.detail==="string"?err.detail:"요청을 처리하지 못했습니다.");
  error.status=response.status;
  throw error;
 }
 return response.json();
}
function command(action,index){
 if(!key)return;
 return api("/api/sessions/"+key+"/command",{action,frame_index:index??null});
}
function controls(){
 const active=!!key&&!busy, offline=snap?.source_mode==="offline";
 const fusion=snap?.source_mode==="mjpeg_lidar";
 $("targetTools").hidden=!fusion;
 $("followControls").hidden=!fusion;
 $("followStart").disabled=!active||followRequest||!followState?.connected||
  !followState?.robot?.ready||!!followState?.robot?.armed||
  (followState?.requested==="start"&&!followState?.acknowledged);
 $("followStop").disabled=!key;
 $("freeze").disabled=!active||!painted;
 $("chooseTarget").disabled=!active||frozen||!fusion||snap?.telemetry?.identity_state!=="UNSELECTED";
 $("lockTarget").disabled=!active||frozen||!pendingTarget||!snap?.initialization_available;
 $("resetTarget").disabled=!active||!fusion||!snap?.telemetry?.locked_track_id;
 $("pause").textContent=fusion?"추론 일시정지":"일시정지";
 $("open").disabled=busy;$("close").disabled=!active;
 $("play").disabled=!active||!!snap?.eof||!!snap?.playing;
 $("pause").disabled=!active||!snap?.playing;
 $("step").disabled=!active||!!snap?.eof;
 for(const id of ["seek","seekFrame","slider","prev"])$(id).disabled=!active||!offline||!snap?.source_frames;
}
function renderFusion(image,t){
 const context=board.getContext("2d");
 context.drawImage(image,0,0);
 const mode=$("projectionMode").value;
 const selecting=snap?.initialization_available&&!frozen;
 if(mode==="raw"&&!selecting)return;
 const colors=["#b3c1cd","#6edfff","#ff9466","#ffe05b"];
 const points=mode==="all"||mode==="target"?t.lidar_overlay||[]:[];
 const labels=[];
 context.font="12px system-ui";
 const label=(value,x,y,color)=>{
  x=Math.max(3,Math.min(x,board.width-context.measureText(value).width-3));
  y=Math.max(13,Math.min(y,board.height-3));
  context.strokeStyle="#101617";context.lineWidth=3;
  context.strokeText(value,x,y);
  context.fillStyle=color;context.fillText(value,x,y);
 };
 for(const [i,[,x,y,kind]] of points.entries()){
  const color=t.projection_debug_only&&kind===0?"#9d84e8":colors[kind];
  context.fillStyle=color;
  context.beginPath();context.arc(x,y,kind===3?4:2.5,0,2*Math.PI);context.fill();
  const range=t.lidar_raw_ranges_m?.[i];
  if(i%8===0&&range!=null&&!labels.some(([lx,ly])=>Math.abs(x-lx)<45&&Math.abs(y-ly)<16)){
   labels.push([x,y,range,color]);
  }
 }
 if(points.length&&$("showLidarRanges").checked){
  for(const [x,y,range,color] of labels)label(val(range)+" m",x+4,y-5,color);
  const info=t.association_debug;
  for(const cluster of info?.clusters||[]){
   const chosen=info.selected_clusters.includes(cluster.id);
   const [x,y]=cluster.center_px;
   label("#"+cluster.id+" · "+val(cluster.distance_m)+" m",x+6,y+20,chosen?colors[t.distance_valid?3:1]:colors[2]);
  }
 }
 const box=(bbox,color,label)=>{
  const [x,y,right,bottom]=bbox;
  context.strokeStyle=context.fillStyle=color;context.lineWidth=2;
  context.strokeRect(x,y,right-x,bottom-y);
  context.font="13px sans-serif";context.fillText(label,x,Math.max(y-4,13));
 };
 const trackByDetection=new Map(t.tracks.map(track=>[track.detection_index,track.track_id]));
 const options=$("boxMode").value;
 const threshold=t.detection_display_confidence??.35;
 for(const d of t.detections){
  const track=trackByDetection.get(d.index);
  const rejected=d.confidence<threshold;
  const visible=rejected?$("showRejected").checked:options==="all"||options==="tracked"&&track!=null;
  if(!(mode==="tracking"||mode==="target")||!visible)continue;
  const name=($("showTrack").checked&&track!=null?"T"+track:"")+
             ($("showConfidence").checked?" "+val(d.confidence):"");
  box(d.bbox,rejected?"#c891a1":"#80dd86",name);
 }
 if(selecting){
  for(const d of t.selection_candidates||[]){
   const highlight=pendingTarget?.frame===t.frame_index&&pendingTarget?.index===d.index;
   box(d.bbox,highlight?"#ffe05b":"#76d6e8","T"+d.track_id+" · "+val(d.confidence));
  }
 }
 if(mode==="target"||mode==="tracking"){
  if(t.bbox)box(t.bbox,"#ffe05b",$("showTrack").checked?"TARGET T"+t.track_id:"TARGET");
  if(t.vision_safety){
   const cross=(x,y,color)=>{
    context.strokeStyle=color;context.lineWidth=1;context.beginPath();
    context.moveTo(x-6,y);context.lineTo(x+6,y);
    context.moveTo(x,y-6);context.lineTo(x,y+6);context.stroke();
   };
   cross(board.width/2,board.height/2,"#ddd");
   if(t.bbox)cross((t.bbox[0]+t.bbox[2])/2,(t.bbox[1]+t.bbox[3])/2,"#ffe05b");
  }
  if(t.candidate)box(t.candidate.bbox,"#ffae61","CANDIDATE");
 }
}

function redraw(){
 if(sampledImage&&sampled&&snap?.source_mode==="mjpeg_lidar")renderFusion(sampledImage,sampled);
}
for(const id of ["projectionMode","boxMode","showConfidence","showTrack","showRejected","showLidarRanges"])$(id).onchange=redraw;

function update(data){
 snap=data;
 if(data.error)message(data.error);
 const t=data.telemetry;
 const safety=t?.vision_safety;
 $("connection").textContent=(frozen?"화면 고정 · 라이브 ":"")+
    (data.error?"입력 오류":safety?safety.following_intent+(safety.decision_reason?" · "+safety.decision_reason:""):
     t?.control_status==="STOP"?"STOP · "+(t.fusion_reason||t.control_stop_reason):
     data.playing?"재생 중":data.eof?"영상 끝":"정지");
 controls();
 if(frozen)renderVisionSafety(t?.vision_safety);else render(data);
}
function renderAssociation(t, frozenFrame){
 const info=t.association_debug;
 const selected=info?.selected_clusters||[];
 const debug=t.lidar_debug;
 const metres=value=>value==null?"—":val(value)+" m";
 $("rawLidarDistance").textContent=debug?.raw_projected_min_m==null?"—":
  val(debug.raw_projected_min_m)+"–"+val(debug.raw_projected_max_m)+" m";
 $("candidatePointCount").textContent=debug?.candidate_point_count??"—";
 $("clusterCounts").textContent=debug?.candidate_cluster_count??"—";
 $("clusterDistances").textContent=debug?.candidate_cluster_distances_m?.map(cluster=>
  "#"+cluster.id+" "+metres(cluster.distance_m)).join(" · ")||"—";
 $("selectedClusterDistance").textContent=metres(debug?.selected_cluster_distance_m);
 $("distanceValid").textContent=t.distance_valid?"유효":"무효";
 $("distanceInvalidReason").textContent=t.distance_valid?"—":t.distance_invalid_reason||t.fusion_reason||t.control_stop_reason||"—";
 const scanLabels={new:"신규",reused:"재사용"};
 const scanType=scanLabels[t.matched_scan_use]||"—";
 $("scanUse").textContent=scanType+" · "+val(t.observation_age_ms,1)+" ms"+(t.observation_expired?" · 만료":"");
 $("scanUse").title="LaserScan 원본 시각 (ns) "+(t.observation_scan_ns||t.scan_header_ns||"—");
 $("coverage").textContent=["5","30"].map(key=>{
  const row=t.distance_valid_coverage?.[key];
  return row?.total?val(100*row.ratio,1)+"% ("+row.valid+"/"+row.total+" · 스캔 "+row.distinct_valid_scans+")":"—";
 }).join(" / ");
 $("stopDuration").textContent=t.continuous_stop_s==null?"—":val(t.continuous_stop_s,1)+"초";
 const details=$("clusterDetails");
 if(t.fusion_reason==="ambiguous_lidar_clusters"&&!frozenFrame&&details.dataset.reason!==t.fusion_reason)details.open=true;
 details.dataset.reason=t.fusion_reason||"";
 $("clusterReason").textContent=(t.fusion_reason||(selected.length?"선택 완료":"군집 관측 대기"))+
  (info?" · 대상 상자 위 "+info.above_bbox+"점 / 아래 "+info.below_bbox+"점":"");
 $("clusterRows").replaceChildren(...(info?.clusters||[]).map(cluster=>{
  const tr=document.createElement("tr");
  const chosen=selected.includes(cluster.id);
  if(chosen)tr.className="selected";
  const score=chosen&&info.selected_score!=null?info.selected_score:cluster.score;
  const labels=["#"+cluster.id,cluster.points,val(cluster.distance_m),cluster.center_base_m.map(v=>val(v)).join(", "),
                cluster.center_px.map(v=>val(v,0)).join(", "),val(score),
                chosen?(t.distance_valid?"선택":t.fusion_reason||"검증 중"):cluster.reason||t.fusion_reason||"제외"];
  tr.replaceChildren(...labels.map(label=>{
   const td=document.createElement("td");td.textContent=label;return td;
  }));
  return tr;
 }));
}
function renderVisionSafety(s){
 const panel=$("visionSafety");
 panel.hidden=!s;
 if(!s)return;
 const angle=value=>value==null?"—":val(value,1)+"°";
 const age=(valid,value)=>(valid?"유효":"무효")+" · "+val(value,0)+" ms";
 $("safetyIntent").textContent=s.following_intent+" · 진단";
 $("safetyBearing").textContent=angle(s.target_bearing_deg);
 $("safetyClearance").textContent=s.front_clearance_m==null?"미측정":val(s.front_clearance_m)+" m";
 $("safetyPermission").textContent=(s.forward_allowed?"전진 후보":"전진 금지")+" / "+(s.obstacle_detected?"감지":"—");
 $("safetySensors").textContent=age(s.camera_valid,s.camera_observation_age_ms)+" / "+age(s.lidar_valid,s.lidar_observation_age_ms);
 $("safetyReason").textContent=[s.safety_reason,s.decision_reason].filter(Boolean).join(" · ")||"—";
 $("safetyLast").textContent=angle(s.last_seen_bearing_deg)+" / "+(s.lost_direction||"—");
 const board=$("safetyMap"), c=board.getContext("2d");
 c.clearRect(0,0,board.width,board.height);
 const scale=83,cx=board.width/2,cy=board.height-10;
 c.fillStyle="#dbe7e3";
 c.fillRect(cx-s.corridor_half_width_m*scale,cy-s.forward_resume_distance_m*scale,2*s.corridor_half_width_m*scale,s.forward_resume_distance_m*scale);
 c.fillStyle="#e87946";
 for(const [x,y] of s.forward_obstacle_points){
  c.beginPath();c.arc(cx-y*scale,cy-x*scale,2,0,Math.PI*2);c.fill();
 }
 c.fillStyle="#355b54";c.fillRect(cx-4,cy-4,8,8);
}
function render(data,force=false){
 const t=data.telemetry;
 const fusion=data.source_mode==="mjpeg_lidar";
 for(const id of ["fusionTools","sensorMetric","sensorRateMetric","associationMetrics"])$(id).hidden=!fusion;
 if(!t){
  renderVisionSafety(null);
  if(fusion)$("controlInput").textContent="STOP · 관측 대기";
  return;
 }
 $("distanceLabel").textContent=fusion?"검증된 대상 거리":"거리";
 const now=performance.now();
 const stateKey=[t.identity_state,t.target_state,t.control_state,t.fusion_reason,t.distance_valid,t.stale,t.vision_safety?.following_intent,t.vision_safety?.safety_reason].join("|");
 const stateChanged=stateKey!==lastState;
 const distanceDue=force||stateChanged||now-lastDistance>=250;
 const statsDue=force||now-lastStats>=1000;
 if(distanceDue)lastDistance=now;
 if(statsDue)lastStats=now;
 lastState=stateKey;
 $("state").textContent=t.identity_state||t.target_state;
 $("targetId").textContent=t.locked_track_id??t.track_id??"—";
 $("current").textContent=t.frame_index;
 if(distanceDue){
 renderVisionSafety(t.vision_safety);
 $("json").textContent=JSON.stringify(t,null,2);
 $("bearing").textContent=(t.bearing_deg===null?"—":val(t.bearing_deg)+"°")+" / "+val(t.normalized_center_error,3);
 const distanceSource=t.distance_method==="camera_lidar_fusion"?"LiDAR 융합 측정":
      t.distance_method?.startsWith("bbox_")?"영상 BBox 추정":t.distance_method;
 $("distance").textContent=t.distance_valid?val(t.distance_m)+" m · "+distanceSource:"미측정";
 $("bearing").textContent=(t.image_region||"—")+" · "+$("bearing").textContent;
 if(fusion){
  renderAssociation(t,force);
  $("bearing").textContent="로봇 "+val(t.bearing_deg)+"° / 카메라 "+val(t.camera_bearing_deg)+"°";
  $("sync").textContent=val(t.sync_difference_ms,1)+" ms · "+(t.fusion_reason||t.lidar_point_count+"점");
  const p=t.projection_counts;
  $("pointCounts").textContent=p?[p.raw,p.valid_range,p.camera_forward,p.in_image,p.candidates,p.selected,p.rejected].join(" → ")+
     (t.projection_debug_only?" · 디버깅 전용":"")+(t.projection_reason?" · "+t.projection_reason:""):"—";
  $("pointCounts").title="원본 → 유효 거리 → 카메라 전방 → 영상 내 → 후보 → 선택 → 제외";
  $("displayThreshold").textContent="표시 ≥ "+val(t.detection_display_confidence)+" · 선택 ≥ "+val(t.target_selection_confidence);
 }
 $("distanceError").textContent=t.distance_error_m==null?"—":val(t.distance_error_m)+" m";
 }
 $("controlInput").textContent=t.control_status?(t.control_input_valid?[t.control_state,t.control_status].filter(Boolean).join(" · "):"STOP · "+t.control_stop_reason):"—";
 $("initialBox").textContent=t.initial_bbox?.map(value=>val(value,0)).join(", ")||"—";
 const last=t.last_seen;
 $("lastSeen").textContent=last?"F"+last.frame_index+" · ("+val(last.center_x,0)+", "+val(last.center_y,0)+")"+
      (last.last_valid_distance?" · 마지막 유효 거리 "+val(last.last_valid_distance.distance_m)+" m":""):"—";
 $("distanceForm").hidden=t.desired_distance_m==null;
 if(document.activeElement!==$("desiredDistance"))$("desiredDistance").value=t.desired_distance_m??"";
 const losses=data.loss_review||[];
 $("lossReviewPanel").hidden=losses.length===0;
 const review=$("lossReview");
 const lossKey=JSON.stringify(losses);
 if(review.dataset.events!==lossKey){
  review.dataset.events=lossKey;
  review.replaceChildren(...losses.map(item=>{
   const button=document.createElement("button");
   button.type="button";
   button.textContent=item.phase+" · F"+item.frame_index+" · "+item.direction;
   button.onclick=()=>seek(item.frame_index);
   return button;
  }));
 }
 $("movement").textContent=t.movement_direction||"—";
 $("loss").textContent=t.target_visible?"—":t.lost_direction+" / "+t.loss_reason;
 const lastRobot=t.last_valid_robot_observation;
 if(lastRobot)$("lastSeen").textContent+=" · "+lastRobot.frame_id+" ("+val(lastRobot.target_x_m)+", "+
      val(lastRobot.target_y_m)+") m / "+val(lastRobot.bearing_deg)+"°";
 if(statsDue){
 const reid=t.reid;
 if(fusion){

  $("sensorRates").textContent=val(t.camera_input_fps,1)+" / "+val(t.lidar_frequency_hz,1);
  $("queueHealth").textContent="카메라 "+val(t.camera_receive_age_ms,1)+" ms · LiDAR "+val(t.scan_receive_age_ms,1)+
   " ms · 추론 대기 "+val(t.inference_queue_delay_ms,1)+" ms · 중복 "+(t.duplicate_frame_count??0)+
   " · 드롭 "+(t.dropped_frame_count??0)+" · Scan "+(t.scan_buffer_count??0)+"/"+(t.scan_buffer_capacity??0);
 }
 $("similarity").textContent=t.reid_similarity!==null?val(t.reid_similarity,3)+" · 현재 프레임 · "+t.similarity_scope:
   reid?.cached_similarity!=null?val(reid.cached_similarity,3)+" · 캐시 · "+val(reid.cached_similarity_age,2)+"초 전":"—";
 $("reidFrame").textContent=reid?.reid_executed?"실행":"건너뜀";
 $("reidTriggers").textContent=reid?.trigger_reasons?.join(", ")||"—";
 $("reidElapsed").textContent=reid?.time_since_last_reid!=null?val(reid.time_since_last_reid,2)+"초":"—";
 $("reidTotals").textContent=reid?reid.reid_calls_total+"회 / "+reid.reid_crops_total+"개":"—";
 $("reidReduction").textContent=reid?.reid_frame_reduction!=null?val(100*reid.reid_frame_reduction,1)+"%":"—";
 $("speed").textContent=val(data.display_fps,1)+" / "+val(t.processing_latency_ms)+" ms";
 }
 const events=data.event_log||[];
 const currentEvent=events.at(-1)?.at||"";
 if($("eventLog").dataset.at!==currentEvent){
  $("eventLog").dataset.at=currentEvent;
  $("eventLog").replaceChildren(...events.slice().reverse().map(event=>{
   const li=document.createElement("li");
   li.textContent=new Date(event.at).toLocaleTimeString()+" · "+(event.from||"—")+" → "+event.to+
    " · "+event.control_state+" · "+(event.reason||"—");
   return li;
  }));
 }
 if(data.source_frames){
  $("slider").max=$("seekFrame").max=data.source_frames-1;
  if(!seekEditing)$("slider").value=$("seekFrame").value=t.frame_index;
 }
 const canSelect=!frozen&&(fusion?data.initialization_available:!data.playing&&!t.stale&&t.target_state==="UNINITIALIZED");
 $("selectionHelp").textContent=fusion?(canSelect?"청록색 상자를 클릭한 뒤 대상 잠금을 누르세요.":"대상 선택으로 최신 프레임의 확인된 사람을 표시합니다."):"일시정지한 미지정 화면에서 작업자 상자를 클릭하세요.";
 $("choices").replaceChildren(...(canSelect?(fusion?t.selection_candidates||[]:t.detections):[]).map(d=>{
  const button=document.createElement("button");
  button.textContent=(fusion?"Track "+d.track_id:"Detection "+d.index)+" · "+val(d.confidence);
  button.onclick=()=>fusion?previewTarget(t,d):select(t.frame_index,d.index);
  return button;
 }));
 $("timeline").replaceChildren(...data.timeline.map(item=>{
  const b=document.createElement("button");b.className=item.state;
  b.textContent=item.frame_index+" "+item.state;
  b.disabled=data.source_mode!=="offline";
  b.onclick=()=>seek(item.frame_index);
  return b;
 }));
 if(data.preview_jpeg&&!force){
  const image=new Image(), sessionKey=key;
  image.onload=()=>{
   if(frozen||key!==sessionKey||painted&&data.revision<painted.revision)return;
   board.width=image.naturalWidth;board.height=image.naturalHeight;
   if(fusion)renderFusion(image,t);else board.getContext("2d").drawImage(image,0,0);
   sampledImage=image;
   sampled=t;painted=data;
   controls();
  };
  image.src="data:image/jpeg;base64,"+data.preview_jpeg;
 }
}
async function action(fn){
 try{await fn();}catch(error){message(error.message);}
}
function select(frame,index){
 if(!key||snap?.playing)return;
 action(async()=>{
  await api("/api/sessions/"+key+"/target",{frame_index:frame,detection_index:index});
  message("최초 대상을 지정했습니다.");
 });
}
function previewTarget(frame,det){
 if(!key||frozen||!snap?.initialization_available||frame.frame_index!==snap.telemetry?.frame_index)return;
 pendingTarget={frame:frame.frame_index,index:det.index};
 $("selectionPreview").textContent="Track "+det.track_id+" · "+val(det.confidence);
 controls();redraw();
}
$("chooseTarget").onclick=()=>action(async()=>{
 pendingTarget=null;$("selectionPreview").textContent="";
 await command("pause");
 await command("step");
});
$("lockTarget").onclick=()=>action(async()=>{
 if(!pendingTarget)return;
 const selected=pendingTarget;
 await api("/api/sessions/"+key+"/target",{frame_index:selected.frame,detection_index:selected.index});
 pendingTarget=null;$("selectionPreview").textContent="대상 잠금 완료";
 await command("start");
});
$("resetTarget").onclick=()=>action(async()=>{
 pendingTarget=null;$("selectionPreview").textContent="";
 await api("/api/sessions/"+key+"/target/reset",{});
});
$("freeze").onclick=()=>{
 if(!painted)return;
 frozen=!frozen;
 $("freeze").textContent=frozen?"라이브 화면":"화면 고정";
 if(frozen){render(painted,true);update(snap);}
 else{const latest=snap;painted=null;render(latest,true);update(latest);}
};
board.onclick=event=>{
 const t=sampled;
 if(frozen||!t||snap?.playing||t.target_state!=="UNINITIALIZED")return;
 if(snap.source_mode==="mjpeg_lidar"?!snap.initialization_available:t.stale)return;
 const rect=board.getBoundingClientRect();
 const x=(event.clientX-rect.left)*board.width/rect.width;
 const y=(event.clientY-rect.top)*board.height/rect.height;
 const choices=snap.source_mode==="mjpeg_lidar"?t.selection_candidates||[]:t.detections;
 const hits=choices.filter(d=>x>=d.bbox[0]&&x<=d.bbox[2]&&y>=d.bbox[1]&&y<=d.bbox[3]);
 const area=d=>(d.bbox[2]-d.bbox[0])*(d.bbox[3]-d.bbox[1]);
 hits.sort((a,b)=>area(a)-area(b));
 if(hits.length){
  if(snap.source_mode==="mjpeg_lidar")previewTarget(t,hits[0]);
  else select(t.frame_index,hits[0].index);
 }
};
function resetSession(){
 key=ws=snap=sampled=sampledImage=painted=pendingTarget=null;
 frozen=false;lastState="";lastDistance=lastStats=-Infinity;
 $("freeze").textContent="화면 고정";$("selectionPreview").textContent="";controls();
 $("connection").textContent="세션 대기";
}
async function close(){
 if(key){
  try{await command("stop");}
  catch(error){if(error.status!==404)throw error;}
 }
 const connection=ws;
 resetSession();
 if(connection)connection.close();
}
window.addEventListener("pagehide",()=>{
 if(!key)return;
 fetch("/api/sessions/"+key+"/command",{
  method:"POST",headers:{"Content-Type":"application/json","X-Follow-Token":token},
  body:JSON.stringify({action:"stop"}),keepalive:true
 }).catch(()=>{});
});
$("open").onclick=()=>action(async()=>{
 busy=true;controls();message("모델과 세션을 여는 중입니다.");
 try{
  await close();
  const registered=await api("/api/sessions",{source_id:$("source").value,robot_id:$("robot").value,reuse_seed:$("reuse").checked,managed_by_monitor:true});
  key=registered.session_id;
  showFollowStatus(null);
  const scheme=location.protocol==="https:"?"wss:":"ws:";
  const connection=new WebSocket(scheme+"//"+location.host+"/api/sessions/"+key+"/ws?preview=1&raw=1&monitor=1&token="+encodeURIComponent(token));
  ws=connection;
  connection.onmessage=event=>{if(ws===connection)update(JSON.parse(event.data));};
  connection.onerror=()=>{if(ws===connection)message("WebSocket 연결을 확인하세요.");};
  connection.onclose=()=>{
   if(ws!==connection)return;
   resetSession();
   $("connection").textContent="WebSocket 종료";
  };
  const live=sourceModes[$("source").value]==="mjpeg_lidar";
  await command(live?"start":"step");
  message(live?"작업자가 화면에 나타나면 대상 선택을 누르세요.":"첫 프레임을 준비했습니다.");
 }finally{busy=false;controls();}
});
$("close").onclick=()=>action(close);
for(const [id,value] of [["play","start"],["pause","pause"],["step","step"]])$(id).onclick=()=>action(()=>command(value));
function seek(index){action(async()=>{
 await command("seek",index);seekEditing=false;message("요청 프레임까지 순서대로 처리합니다.");
});}
$("prev").onclick=()=>seek(Math.max(0,(snap?.telemetry?.frame_index??0)-1));
$("seek").onclick=()=>seek(+$("seekFrame").value);
$("slider").oninput=()=>{seekEditing=true;$("seekFrame").value=$("slider").value;};
$("slider").onchange=()=>seek(+$("slider").value);
$("seekFrame").oninput=()=>{seekEditing=true;};
api("/api/catalog").then(sources=>{
 sourceModes=Object.fromEntries(sources.map(s=>[s.id,s.mode]));
 $("source").replaceChildren(...sources.map(s=>new Option(s.name,s.id)));
 $("source").onchange=()=>{
  const source=sources.find(s=>s.id===$("source").value);
  $("reuse").checked=!!source?.reviewed_seed;
  if(source?.robot_id)$("robot").value=source.robot_id;
 };

 $("source").onchange();
}).catch(error=>message(error.message));

async function comparisonPanel(){
 const clips=await api("/api/comparisons");
 if(!clips.length)return;
 const selector=$("comparisonSource");
 const video=$("comparisonVideo");
 const labels={crossing:"교차",reappearance:"재등장"};
 for(const clip of clips) selector.add(new Option(labels[clip.scenario]||clip.scenario,clip.scenario));
 const showFrame=()=>{
  const clip=clips.find(item=>item.scenario===selector.value);
  $("comparisonFrame").textContent="Every-frame / "+clip.policy+" · 프레임 "+Math.floor(video.currentTime*clip.fps+1e-4);
 };
 const load=()=>{video.src="/api/comparisons/"+encodeURIComponent(selector.value);showFrame();};
 selector.addEventListener("change",load);
 video.addEventListener("timeupdate",showFrame);
 video.addEventListener("seeked",showFrame);
 load();
 $("comparisonPanel").hidden=false;
}
comparisonPanel().catch(()=>{});

$("distanceForm").addEventListener("submit", event=>{
 event.preventDefault();
 if(!key)return;
 action(()=>api("/api/sessions/"+key+"/settings",{desired_distance_m:Number($("desiredDistance").value)}));
});

function showFollowStatus(state){
 followState=state;
 const robot=state?.robot;
 $("followStatus").textContent=!state?.connected?"로봇 제어 연결 안 됨 · 실제 정지 여부 미확인":
  robot.armed?(state.requested==="stop"?"중단 요청 전달 중":"추종 중"):
  !state.acknowledged?"요청 전달 중 · 아직 주행 확인 안 됨":
  robot.ready?"정지 · 시작 가능":"안전 정지 · "+(robot.reason||"조건 확인 필요");
 controls();
}
async function requestFollowing(action){
 if(!key||followRequest&&action==="start")return;
 const session=key;
 followRequest=true;controls();
 try{
  const state=await api("/api/sessions/"+session+"/following",{action,expected_sequence:action==="start"?followState?.sequence:null});
  if(key===session)showFollowStatus(state);
 }catch(error){
  message(error.message);
  if(action==="stop")$("followStatus").textContent="중단 전달 실패 · 물리 전원 차단 수단을 사용하세요.";
 }finally{followRequest=false;controls();}
}
$("followStart").onclick=()=>requestFollowing("start");
$("followStop").onclick=()=>requestFollowing("stop");
setInterval(async()=>{
 if(!key||snap?.source_mode!=="mjpeg_lidar"||followPoll)return;
 const session=key;followPoll=true;
 try{
  const state=await api("/api/sessions/"+session+"/following");
  if(key===session)showFollowStatus(state);
 }catch(_){if(key===session)showFollowStatus(null);}
 finally{followPoll=false;}
},300);

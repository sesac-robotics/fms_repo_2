"""Send camera frames over HTTP/MJPEG for TCP comparison tests."""
import os,cv2,time,threading,hashlib
from flask import Flask,Response,jsonify
w=int(os.getenv('CAM_WIDTH','640'));h=int(os.getenv('CAM_HEIGHT','480'));fps=int(os.getenv('CAM_FPS','15'));quality=int(os.getenv('JPEG_QUALITY','85'))
cap=cv2.VideoCapture(os.getenv('CAM_DEVICE', '/dev/video0'),cv2.CAP_V4L2)
if not cap.isOpened():raise RuntimeError('USB camera open failed')
cap.set(cv2.CAP_PROP_FRAME_WIDTH,w);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,h);cap.set(cv2.CAP_PROP_FPS,fps)
app=Flask(__name__);lock=threading.Lock();state={'jpeg':None,'n':0,'bytes':0,'start':time.monotonic(),'shape':None,'capture_reported_fps':cap.get(cv2.CAP_PROP_FPS),'captured':0,'unique_changes':0,'last_hash':None}
def capture():
 next_at=time.monotonic()
 while True:
  ok,frame=cap.read()
  if not ok:break
  now=time.monotonic(); digest=hashlib.blake2b(frame.tobytes(),digest_size=8).hexdigest()
  with lock:
   state['captured']+=1
   if digest!=state['last_hash']:state['unique_changes']+=1;state['last_hash']=digest
  if now<next_at:continue
  next_at=now+1.0/fps-0.002
  ok,jpg=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,quality])
  if ok:
   with lock:state.update(jpeg=jpg.tobytes(),n=state['n']+1,shape=list(frame.shape[:2]))
threading.Thread(target=capture,daemon=True).start()
@app.route('/stream')
def stream():
 def gen():
  seen=-1
  while True:
   with lock:jpg,n=state['jpeg'],state['n']
   if jpg is not None and n!=seen:
    seen=n;part=b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'+jpg+b'\r\n'
    with lock:state['bytes']+=len(part)
    yield part
   else:time.sleep(.002)
 return Response(gen(),mimetype='multipart/x-mixed-replace; boundary=frame')
@app.route('/stats')
def stats():
 with lock:return jsonify({k:v for k,v in state.items() if k!='jpeg'}|{'jpeg_quality':quality,'elapsed':time.monotonic()-state['start']})
app.run(host='0.0.0.0',port=5001,threaded=True)

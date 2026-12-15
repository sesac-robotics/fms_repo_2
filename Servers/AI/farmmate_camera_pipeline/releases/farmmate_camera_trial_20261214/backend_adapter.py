"""Experimental ORT CUDA disease adapter; same padding, normalization and output contract."""
import time,numpy as np,torch,onnxruntime as ort
from pathlib import Path
from cropai.object_models import whole_fruit_tensor
from cropai.contracts import result_for
class OrtDisease:
 def __init__(self,config):
  self.config=config;self.model_id=config['model_id'];self.counters={};self.classes=['정상','잿빛곰팡이병','흰가루병'];self.device='cuda'
  path=Path.cwd()/'experiments/T02_engine_optimization_20261213/resnet50_fp16.onnx';opts=ort.SessionOptions();opts.intra_op_num_threads=4;self.session=ort.InferenceSession(str(path),sess_options=opts,providers=[('CUDAExecutionProvider',{'user_compute_stream':str(torch.cuda.current_stream().cuda_stream)}),'CPUExecutionProvider']);assert self.session.get_providers()[0]=='CUDAExecutionProvider'
 def infer_many(self,jobs):
  start=time.perf_counter();arr=np.stack([whole_fruit_tensor(j.request.image) for j in jobs]);x=torch.from_numpy(np.ascontiguousarray(arr)).to('cuda');y=torch.empty((len(jobs),3),dtype=torch.float32,device='cuda');b=self.session.io_binding();b.bind_input('image','cuda',0,np.float32,tuple(x.shape),x.data_ptr());b.bind_output('logits','cuda',0,np.float32,tuple(y.shape),y.data_ptr());self.session.run_with_iobinding(b);p=torch.softmax(y,dim=1).cpu().numpy();out=[]
  self.counters['resnet_calls']=self.counters.get('resnet_calls',0)+1;self.counters['resnet_images']=self.counters.get('resnet_images',0)+len(jobs)
  for j,z in zip(jobs,p):
   i=int(z.argmax());c=float(z[i]);attrs={'whole_crop_classification':True,'class_name':self.classes[i],'confidence':c,'probabilities':{name:float(v) for name,v in zip(self.classes,z)},'uncertain':c<float(self.config.get('min_confidence',.6)),'scope':'selected RGB crop; not verified whole-fruit or lesion localization'};out.append(result_for(j.request,self.model_id,attributes=attrs,duration_ms=(time.perf_counter()-start)*1000/len(jobs)))
  return out
class TrtDisease:
 def __init__(self,config):
  import tensorrt as trt
  self.config=config;self.model_id=config['model_id'];self.counters={};self.classes=['정상','잿빛곰팡이병','흰가루병'];self.logger=trt.Logger(trt.Logger.ERROR);self.runtime=trt.Runtime(self.logger);self.engine=self.runtime.deserialize_cuda_engine((Path.cwd()/'experiments/T02_engine_optimization_20261213/resnet50_fp16.engine').read_bytes());assert self.engine;self.context=self.engine.create_execution_context()
 def infer_many(self,jobs):
  start=time.perf_counter();arr=np.stack([whole_fruit_tensor(j.request.image) for j in jobs]);x=torch.from_numpy(np.ascontiguousarray(arr)).to('cuda');y=torch.empty((len(jobs),3),dtype=torch.float32,device='cuda');self.context.set_input_shape('image',tuple(x.shape));self.context.set_tensor_address('image',x.data_ptr());self.context.set_tensor_address('logits',y.data_ptr());assert self.context.execute_async_v3(torch.cuda.current_stream().cuda_stream);p=torch.softmax(y,dim=1).cpu().numpy();out=[]
  self.counters['resnet_calls']=self.counters.get('resnet_calls',0)+1;self.counters['resnet_images']=self.counters.get('resnet_images',0)+len(jobs)
  for j,z in zip(jobs,p):
   i=int(z.argmax());c=float(z[i]);attrs={'whole_crop_classification':True,'class_name':self.classes[i],'confidence':c,'probabilities':{name:float(v) for name,v in zip(self.classes,z)},'uncertain':c<float(self.config.get('min_confidence',.6)),'scope':'selected RGB crop; not verified whole-fruit or lesion localization'};out.append(result_for(j.request,self.model_id,attributes=attrs,duration_ms=(time.perf_counter()-start)*1000/len(jobs)))
  return out

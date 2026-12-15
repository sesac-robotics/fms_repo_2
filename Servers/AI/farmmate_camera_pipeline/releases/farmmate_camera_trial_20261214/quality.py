"""Retain existing quality test; a clipped expansion margin alone isn't a clipped bbox."""
from cropai.observations import capture

def capture_edge(packet,track,detection,object_id,timestamp,neighbors,settings):
 w,h=packet.image_size;x1,y1,x2,y2=track.bbox
 actual_edge=x1<=1 or y1<=1 or x2>=w-1 or y2>=h-1
 cfg=dict(settings)
 if not actual_edge:cfg['reject_boundary']=False
 obs=capture(packet,track,detection,object_id,timestamp,neighbors,cfg)
 if obs is not None:
  obs.quality['bbox_touches_frame']=actual_edge
  obs.quality['margin_touches_frame']=obs.quality['boundary']
  obs.quality['edge_policy']='reject_bbox_touch; allow_margin_only'
 return obs

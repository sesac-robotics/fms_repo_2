import cv2,sys,time
from pathlib import Path
p=Path(sys.argv[1]);cv2.namedWindow('FarmMate Camera Trial',cv2.WINDOW_NORMAL)
while not (p/'monitor_stop').exists():
 img=cv2.imread(str(p/'monitor.jpg'))
 if img is not None:cv2.imshow('FarmMate Camera Trial',img)
 if cv2.waitKey(50)&255==ord('q'):(p/'stop_requested').touch();break
 time.sleep(.02)
cv2.destroyAllWindows()

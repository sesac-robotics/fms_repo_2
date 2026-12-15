"""Small ffmpeg writer: reuse H.264 encoding rather than OpenCV's mp4v default."""
from pathlib import Path
import shutil
import subprocess


class H264Writer:
    def __init__(self,path,fps,size):
        if not shutil.which('ffmpeg'):raise RuntimeError('ffmpeg is required for H.264 output; no automatic installation')
        if fps<=0:raise ValueError('video FPS must be positive')
        self.path=Path(path);self.size=tuple(size);self.closed=False
        self.log=self.path.with_suffix('.encoder.log').open('wb')
        w,h=self.size
        self.process=subprocess.Popen(['ffmpeg','-nostdin','-hide_banner','-loglevel','error','-n',
            '-f','rawvideo','-pix_fmt','bgr24','-s',f'{w}x{h}','-r',str(fps),'-i','-',
            '-an','-vf','pad=ceil(iw/2)*2:ceil(ih/2)*2','-c:v','libx264','-preset','veryfast',
            '-crf','20','-threads','2','-pix_fmt','yuv420p','-movflags','+faststart',str(self.path)],stdin=subprocess.PIPE,stderr=self.log)

    def write(self,image):
        if self.closed:raise RuntimeError('writer is closed')
        if image.shape[:2]!=(self.size[1],self.size[0]) or image.ndim!=3 or image.shape[2]!=3 or str(image.dtype)!='uint8':
            raise ValueError('writer requires fixed-size uint8 BGR frames')
        self.process.stdin.write(image.tobytes())

    def close(self):
        if self.closed:return
        self.closed=True
        try:
            self.process.stdin.close()
            try:code=self.process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                self.process.kill();self.process.wait();raise RuntimeError('H.264 encoder finalization timed out')
            if code:raise RuntimeError('H.264 encoding failed; see '+str(self.path.with_suffix('.encoder.log')))
        finally:self.log.close()

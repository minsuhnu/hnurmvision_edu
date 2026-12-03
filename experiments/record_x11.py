"""通过 GStreamer 录制指定 X11 窗口，输出 H.264 MP4。"""
import argparse,json,time
from pathlib import Path
import cv2,gi,numpy as np
gi.require_version('Gst','1.0')
from gi.repository import Gst

def main():
    p=argparse.ArgumentParser();p.add_argument('xid',type=int);p.add_argument('output');p.add_argument('stop_file');a=p.parse_args()
    Gst.init(None)
    pipe=Gst.parse_launch(f'ximagesrc xid={a.xid} use-damage=false show-pointer=false remote=true ! video/x-raw,framerate=20/1 ! videoconvert ! video/x-raw,format=BGR ! appsink name=sink max-buffers=2 drop=true sync=false')
    sink=pipe.get_by_name('sink');pipe.set_state(Gst.State.PLAYING);writer=None;frames=0;start=time.monotonic()
    try:
        while not Path(a.stop_file).exists():
            sample=sink.emit('try-pull-sample',2*Gst.SECOND)
            if sample is None:raise RuntimeError('window capture timed out')
            caps=sample.get_caps().get_structure(0);width=caps.get_value('width');height=caps.get_value('height')
            buf=sample.get_buffer();ok,info=buf.map(Gst.MapFlags.READ)
            if not ok:raise RuntimeError('cannot map screen pixels')
            try:
                frame=np.frombuffer(info.data,np.uint8).reshape(height,-1)[:,:width*3].reshape(height,width,3)
                if writer is None:
                    writer=cv2.VideoWriter(a.output,cv2.VideoWriter_fourcc(*'avc1'),20,(width,height))
                    if not writer.isOpened():raise RuntimeError('H264 MP4 encoder unavailable')
                writer.write(frame);frames+=1
            finally:buf.unmap(info)
    finally:
        pipe.set_state(Gst.State.NULL)
        if writer:writer.release()
    Path(a.output+'.recording.json').write_text(json.dumps({'method':'actual X11 window pixels via GStreamer ximagesrc, remote readback',
        'xid':a.xid,'frames':frames,'fps':20,'wall_duration_s':time.monotonic()-start,'width':width,'height':height},indent=2))
    print('Recorded',frames,'actual window frames',flush=True)
if __name__=='__main__':main()

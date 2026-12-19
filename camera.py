"""USB camera, video or still image. Display only, no ROS dependency."""
import argparse
import json
import time
from pathlib import Path
import cv2 as cv
import numpy as np
from vision import analyze


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('source', nargs='?',default='0',help='device index, image or video')
    parser.add_argument('--config',type=Path,help='calibration JSON, see sample/sim.json')
    parser.add_argument('--side',choices=('blue','red'),default='blue')
    parser.add_argument('--save',type=Path,help='save first annotated frame to PNG')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--limit',type=int,default=0)
    args = parser.parse_args()
    cfg = json.loads(args.config.read_text()) if args.config else None
    K = np.array(cfg['K'],float) if cfg else None
    dist = np.array(cfg['dist'],float) if cfg else None
    still = Path(args.source).suffix.lower() in ('.png','.jpg','.bmp','.jpeg')
    device = args.source.isdigit()
    cap = None if still else cv.VideoCapture(int(args.source) if device else args.source)
    if cap is not None and not cap.isOpened():
        parser.error('cannot open source: '+args.source)
    if device and cfg:
        cap.set(cv.CAP_PROP_FRAME_WIDTH,cfg['size'][0])
        cap.set(cv.CAP_PROP_FRAME_HEIGHT,cfg['size'][1])
    count = 0
    start = time.monotonic()
    try:
        while True:
            image = cv.imread(args.source) if still else cap.read()[1]
            if image is None:
                if count==0 or device:
                    parser.error('no frame received')
                break
            h,w = image.shape[:2]
            if cfg and [w,h] != cfg['size']:
                parser.error('calibration resolution mismatch')
            targets,hud = analyze(image,K,dist,args.side,
                                  cfg['span_m'] if cfg else .095,
                                  cfg['offset_right_forward_up_m'] if cfg else (0,0,0))
            count += 1
            if not still:
                rate = count/max(time.monotonic()-start,.001)
                cv.putText(hud,f'{w}x{h} | frame {count} | {rate:.1f} fps',
                           (12,26),0,.6,(60,180,80),2)
            if count==1:
                for obj in targets:
                    print(obj.state, obj.center, 'pose:',obj.pose)
                if args.save:
                    args.save.parent.mkdir(exist_ok=True,parents=True)
                    if not cv.imwrite(str(args.save),hud):
                        raise OSError(args.save)
            if not args.headless:
                cv.imshow('Robomini 2027 | camera',hud)
                if cv.waitKey(0 if still else 1)&255 in (27,ord('q')):
                    break
            if still or count==args.limit:
                break
        print('frames:',count)
    finally:
        if cap is not None:
            cap.release()
        cv.destroyAllWindows()


if __name__=='__main__':
    main()

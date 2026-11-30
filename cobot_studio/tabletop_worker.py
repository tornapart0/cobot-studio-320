"""Render the single simulated wrist camera and publish normal camera packets."""
import base64
import json
import math
from pathlib import Path
import sys
import threading
import time


def main():
    import cv2
    import mediapipe as mp
    from .tabletop import Tabletop, color_targets
    scene = None
    object_detector = None
    state = {'pose':[0]*6,'direction':'Right','detector':'Color targets'}
    lock = threading.Lock()
    def read_controls():
        for line in sys.stdin:
            try:
                update = json.loads(line)
                with lock:
                    state.update(update)
            except (ValueError,TypeError):
                continue
    threading.Thread(target=read_controls,daemon=True).start()
    try:
        scene = Tabletop()
        model = Path(sys.argv[1])/'efficientdet_lite0.tflite'
        if model.exists():
            options = mp.tasks.vision.ObjectDetectorOptions(
                base_options=mp.tasks.BaseOptions(model_asset_path=str(model)),
                running_mode=mp.tasks.vision.RunningMode.VIDEO,max_results=10,score_threshold=.55)
            object_detector = mp.tasks.vision.ObjectDetector.create_from_options(options)
        previous = -1
        while True:
            with lock:
                controls = dict(state)
            rgb = scene.render(controls['pose'])
            captured = time.monotonic()
            height,width = rgb.shape[:2]
            stamp = max(previous+1,int(captured*1000))
            previous = stamp
            if controls['detector']=='Object model' and object_detector is not None:
                result = object_detector.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB,data=rgb),stamp)
                detected = []
                for detection in result.detections:
                    box = detection.bounding_box
                    category = detection.categories[0]
                    x,y = max(0,box.origin_x),max(0,box.origin_y)
                    right,bottom = min(width,box.origin_x+box.width),min(height,box.origin_y+box.height)
                    if right>x and bottom>y:
                        detected.append({'label':category.category_name,'score':category.score,
                                         'box':[x/width,y/height,(right-x)/width,(bottom-y)/height]})
            elif controls['detector']=='Object model':
                raise ValueError('Install object recognition before using the object-model test.')
            else:
                detected = color_targets(rgb)
            # A clearly labeled scripted gesture exercises the same pointing decoder.
            direction = {'Right':(.18,0),'Left':(-.18,0),'Up':(0,-.18),'Down':(0,.18)}[controls['direction']]
            points = [[.5,.5,0] for _ in range(21)]
            points[8] = [.5+direction[0],.5+direction[1],0]
            packet = {'kind':'frame','captured_at':captured,'objects_at':captured,
                      'object_model':True,'objects':detected,'aspect_ratio':4/3,
                      'confidence':.99,'handedness':'Right','extensions':[0,1,0,0,0],
                      'landmarks':points,'features':None,'simulation':True,
                      'point_source':'scripted','detector':controls['detector']}
            # Pixel overlays are added after detection and never fed into inference.
            for item in detected:
                x,y,w,h = item['box']
                cv2.rectangle(rgb,(int(x*width),int(y*height)),(int((x+w)*width),int((y+h)*height)),(80,230,100),2)
                cv2.putText(rgb,item['label'],(int(x*width),max(15,int(y*height)-5)),cv2.FONT_HERSHEY_SIMPLEX,.5,(80,230,100),1)
            cv2.putText(rgb,'SIMULATED WRIST RGB / SCRIPTED POINT',(6,15),cv2.FONT_HERSHEY_SIMPLEX,.3,(80,230,100),1)
            small = cv2.resize(rgb,(320,240))
            packet['ppm'] = base64.b64encode(b'P6\n320 240\n255\n'+small.tobytes()).decode('ascii')
            print(json.dumps(packet),flush=True)
            time.sleep(.05)
    except Exception as exc:
        print(json.dumps({'kind':'error','message':str(exc)}),flush=True)
    finally:
        if scene is not None:
            scene.close()
        if object_detector is not None:
            object_detector.close()


if __name__=='__main__':
    main()

import sys
import os
import cv2
import numpy as np
import time

print("Starting test...", flush=True)
try:
    from trt_yolo import TensorRTYOLO
    print("Imported trt_yolo", flush=True)
    det = TensorRTYOLO('/home/orin/ros2_ws/yolov8n.engine')
    print("Initialized TensorRTYOLO", flush=True)
    
    # Generate random test image
    img = np.random.randint(0, 255, (360, 640, 3), dtype=np.uint8)
    for i in range(5):
        dets, ms = det.detect(img)
        print(f"Pass {i}: {ms:.2f} ms | {len(dets)} detections", flush=True)
    print("SUCCESS!", flush=True)
except Exception as e:
    import traceback
    traceback.print_exc()

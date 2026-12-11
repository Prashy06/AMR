import re

with open("dashboard.py", "r") as f:
    content = f.read()

new_run = """    def run(self):
        detector = TensorRTYOLO(self.engine_path, conf_thresh=0.35, nms_thresh=0.45)
        
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node('dashboard_camera_worker')
        cv_bridge = CvBridge()

        frame_holder = {'frame': None}
        frame_lock = threading.Lock()

        def _on_image(msg):
            try:
                f = cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            except Exception:
                return
            with frame_lock:
                frame_holder['frame'] = f

        node.create_subscription(RosImage, '/image_raw', _on_image, 5)
        print("[CameraYoloWorker] Subscribed to /image_raw (shared camera feed)", flush=True)

        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)

        frame_count = 0
        t_start = time.perf_counter()

        while self.running and rclpy.ok():
            executor.spin_once(timeout_sec=0.03)

            with frame_lock:
                frame = frame_holder['frame']
                frame_holder['frame'] = None  # consume so we don't reprocess the same frame

            if frame is None:
                continue
            frame = frame.copy()
            frame_count += 1
            if frame_count % 15 == 0:
                dt = time.perf_counter() - t_start
                if dt > 0:
                    self.fps = 15.0 / dt
                t_start = time.perf_counter()

            # 1. Run CUDA TensorRT Inference
            detections, infer_ms = detector.detect(frame)
            self.infer_ms = infer_ms

            with self._lock:
                front_pts = self.latest_front_3d_points
                objs_3d = self.latest_3d_objects

            # Draw HUD
            cv2.putText(
                frame, f"TRT: {infer_ms:.1f}ms | {self.fps:.1f} FPS",
                (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2
            )

            # Draw Detected Object Bounding Boxes
            for det in detections:
                x1, y1, x2, y2 = det['box']
                cname = det['class_name']
                score = det['score']
                
                z_tag = ""
                for obj in objs_3d:
                    bx = obj['box_2d']
                    if abs(bx[0] - x1) < 30:
                        z_tag = f" | {obj['z3d']:.2f}m"
                        break

                label = f"{cname.upper()} {int(score*100)}%{z_tag}"
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 120), 2)
                
                (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
                cv2.rectangle(frame, (x1, max(0, y1 - 20)), (x1 + tw + 6, max(0, y1)), (15, 20, 30), -1)
                cv2.putText(frame, label, (x1 + 3, max(0, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)

            # Convert to QPixmap directly in worker thread
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb.shape
            qimg = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888)
            pix = QPixmap.fromImage(qimg)

            with self._lock:
                self.latest_qpixmap = pix
                self.latest_detections = detections

        node.destroy_node()"""

content = re.sub(r'    def run\(self\):.*?        cap\.release\(\)', new_run, content, flags=re.DOTALL)

with open("dashboard.py", "w") as f:
    f.write(content)

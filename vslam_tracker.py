import math
import time
import cv2
import numpy as np

class VSLAMTracker:
    def __init__(self, fx=500.0, fy=500.0, cx=320.0, cy=180.0, max_map_points=800):
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
        self.max_map_points = max_map_points
        
        # Tracking states
        self.prev_gray = None
        self.prev_pts = None
        self.prev_colors = None
        
        # Pose integration
        self.cur_x = 0.0
        self.cur_y = 0.0
        self.cur_z = 0.0
        self.cur_yaw = 0.0 # radians
        
        # Trajectory history: list of (x, y, z, yaw)
        self.trajectory = [(0.0, 0.0, 0.0, 0.0)]
        self.keyframes = [(0.0, 0.0, 0.0, 0.0)]
        
        # Accumulated 3D Map Landmarks: list of dict(x, y, z, r, g, b)
        self.map_points = []
        self.landmark_id = 0
        self.is_tracking = False
        
        # Feature detector
        self.max_features = 120
        
    def reset(self):
        """Reset the VSLAM map and trajectory"""
        self.prev_gray = None
        self.prev_pts = None
        self.prev_colors = None
        self.cur_x = 0.0
        self.cur_y = 0.0
        self.cur_z = 0.0
        self.cur_yaw = 0.0
        self.trajectory = [(0.0, 0.0, 0.0, 0.0)]
        self.keyframes = [(0.0, 0.0, 0.0, 0.0)]
        self.map_points = []
        self.is_tracking = False

    def process_frame(self, frame_bgr, front_3d_points=None):
        """
        Processes camera frame:
        1. Tracks visual features via Lucas-Kanade optical flow
        2. Estimates visual ego-motion (delta yaw and forward translation)
        3. Back-projects features to 3D world space using front LiDAR depth
        4. Accumulates local 3D landmark map
        """
        t0 = time.perf_counter()
        h, w = frame_bgr.shape[:2]
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        
        active_2d_points = []
        d_yaw = 0.0
        d_z = 0.0
        d_x = 0.0

        if self.prev_gray is not None and self.prev_pts is not None and len(self.prev_pts) >= 8:
            # Track features with optical flow
            p1, status, err = cv2.calcOpticalFlowPyrLK(
                self.prev_gray, gray, self.prev_pts, None,
                winSize=(17, 17), maxLevel=2,
                criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 12, 0.03)
            )
            
            good_mask = (status.flatten() == 1)
            if np.sum(good_mask) >= 8:
                good_prev = self.prev_pts[good_mask].reshape(-1, 2)
                good_cur = p1[good_mask].reshape(-1, 2)
                
                # Compute optical flow vectors
                flow = good_cur - good_prev
                dx_flow = flow[:, 0]
                dy_flow = flow[:, 1]
                
                # Robust median flow for rotation
                median_dx = float(np.median(dx_flow))
                d_yaw = -float(median_dx / self.fx)
                
                # Radial expansion / forward ego-motion estimation
                u_rel = good_cur[:, 0] - self.cx
                v_rel = good_cur[:, 1] - self.cy
                radial_scale = np.mean(dx_flow * np.sign(u_rel + 1e-4) + dy_flow * np.sign(v_rel + 1e-4))
                if abs(radial_scale) > 0.3:
                    d_z = float(radial_scale * 0.02)

                self.cur_yaw += d_yaw
                # Update position in world coordinates
                self.cur_x += float(d_z * math.sin(self.cur_yaw) + d_x * math.cos(self.cur_yaw))
                self.cur_z += float(d_z * math.cos(self.cur_yaw) - d_x * math.sin(self.cur_yaw))
                
                # Append to trajectory
                last_pose = self.trajectory[-1]
                dist_from_last = math.hypot(self.cur_x - last_pose[0], self.cur_z - last_pose[1])
                yaw_diff = abs(self.cur_yaw - last_pose[3])
                
                if dist_from_last > 0.03 or yaw_diff > 0.03:
                    self.trajectory.append((self.cur_x, self.cur_y, self.cur_z, self.cur_yaw))
                    if len(self.trajectory) > 300:
                        self.trajectory.pop(0)

                # Record keyframe if moved significantly
                if dist_from_last > 0.25 or yaw_diff > 0.15:
                    self.keyframes.append((self.cur_x, self.cur_y, self.cur_z, self.cur_yaw))
                    if len(self.keyframes) > 20:
                        self.keyframes.pop(0)

                active_2d_points = good_cur
                self.is_tracking = True
                
                # Replenish feature points if count dropped
                if len(good_cur) < self.max_features * 0.6:
                    # Mask out existing points to find new ones
                    mask = np.ones_like(gray, dtype=np.uint8) * 255
                    for pt in good_cur:
                        cv2.circle(mask, (int(pt[0]), int(pt[1])), 10, 0, -1)
                    new_pts = cv2.goodFeaturesToTrack(
                        gray, maxCorners=int(self.max_features - len(good_cur)),
                        qualityLevel=0.015, minDistance=12, mask=mask
                    )
                    if new_pts is not None and len(new_pts) > 0:
                        good_cur = np.vstack([good_cur.reshape(-1, 2), new_pts.reshape(-1, 2)])
                
                self.prev_pts = good_cur.reshape(-1, 1, 2)
            else:
                self.reinit_features(gray)
        else:
            self.reinit_features(gray)
            
        self.prev_gray = gray
        
        # 2. 3D Map Point Back-Projection using LiDAR depth
        if self.prev_pts is not None and len(self.prev_pts) > 0:
            pts_2d = self.prev_pts.reshape(-1, 2)
            self.backproject_to_3d(pts_2d, rgb, front_3d_points)
            
        t_ms = (time.perf_counter() - t0) * 1000.0
        return {
            'tracking': self.is_tracking,
            'pose': (self.cur_x, self.cur_y, self.cur_z, self.cur_yaw),
            'trajectory': self.trajectory,
            'keyframes': self.keyframes,
            'map_points': self.map_points,
            'active_2d_points': active_2d_points,
            'process_ms': t_ms
        }

    def reinit_features(self, gray):
        pts = cv2.goodFeaturesToTrack(gray, maxCorners=self.max_features, qualityLevel=0.015, minDistance=10)
        if pts is not None:
            self.prev_pts = pts.reshape(-1, 1, 2)
            self.is_tracking = True
        else:
            self.prev_pts = None
            self.is_tracking = False

    def backproject_to_3d(self, pts_2d, rgb, front_3d_points):
        """Back-projects 2D features to 3D world space using front LiDAR ranges"""
        if front_3d_points is None or len(front_3d_points) == 0:
            return

        h, w = rgb.shape[:2]
        
        # Extract front lidar angles and ranges
        l_angles = np.array([pt['angle'] for pt in front_3d_points])
        l_ranges = np.array([pt['range'] for pt in front_3d_points])
        l_z = np.array([pt['z'] for pt in front_3d_points])

        new_3d_points = []
        cos_yaw = math.cos(self.cur_yaw)
        sin_yaw = math.sin(self.cur_yaw)

        # Sample a subset of features per frame to prevent clutter
        sample_step = max(1, len(pts_2d) // 35)
        for i in range(0, len(pts_2d), sample_step):
            u, v = pts_2d[i]
            if not (0 <= u < w and 0 <= v < h):
                continue
                
            # Angular offset of this pixel relative to camera optical axis
            ang = math.atan2(u - self.cx, self.fx)
            
            # Find nearest LiDAR measurement
            diff = np.abs(l_angles - ang)
            min_idx = np.argmin(diff)
            if diff[min_idx] < 0.10: # within ~5.7 degrees
                depth_z = float(l_z[min_idx])
                if 0.20 <= depth_z <= 5.0:
                    # 3D coordinates in Camera frame
                    X_c = float(((u - self.cx) / self.fx) * depth_z)
                    Y_c = float(((v - self.cy) / self.fy) * depth_z)
                    Z_c = depth_z
                    
                    # Transform Camera frame -> World frame
                    # Robot world rotation around Y axis
                    X_w = self.cur_x + (X_c * cos_yaw + Z_c * sin_yaw)
                    Y_w = self.cur_y + Y_c
                    Z_w = self.cur_z + (-X_c * sin_yaw + Z_c * cos_yaw)
                    
                    # Sample color from RGB frame
                    col = rgb[int(v), int(u)]
                    
                    new_3d_points.append({
                        'x': X_w, 'y': Y_w, 'z': Z_w,
                        'r': int(col[0]), 'g': int(col[1]), 'b': int(col[2]),
                        'id': self.landmark_id
                    })
                    self.landmark_id += 1

        # Append new points and maintain bounded point cloud size
        if new_3d_points:
            self.map_points.extend(new_3d_points)
            if len(self.map_points) > self.max_map_points:
                # Keep newest points
                self.map_points = self.map_points[-self.max_map_points:]

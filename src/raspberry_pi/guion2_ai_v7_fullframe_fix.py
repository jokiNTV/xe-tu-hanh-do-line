# -*- coding: utf-8 -*-
"""
LINE FOLLOWER CAR - v8 Optimized
Pi 5 | Cam0: Line Detection | Cam1: Traffic Light + Sign AI
"""

import tkinter as tk
from tkinter import ttk
import time
import cv2
from picamera2 import Picamera2
from PIL import Image, ImageTk
import serial
import serial.tools.list_ports
import threading
import numpy as np
import tflite_runtime.interpreter as tflite

# =============================================================================
# TUNING PARAMETERS - ADJUST HERE
# =============================================================================


USE_CYAN_LINE = True    
USE_YELLOW_LINE = False   # Yellow line
USE_BLACK_LINE = False    # Black line

HSV_CYAN = ((70, 50, 50), (110, 255, 255))  
HSV_YELLOW = ((10, 40, 40), (50, 255, 255))
HSV_BLACK = ((0, 0, 0), (180, 255, 50))

# --- SERIAL ---
SERIAL_BAUD = 115200
SERIAL_PORT = "/dev/ttyACM0"
SERIAL_HZ = 30           

# --- STEERING ---
STEER_SIGN = +1           # Flip to -1 if steering inverted
PAN_SIGN = +1             # Flip to -1 if pan inverted

# --- TRACK STATE THRESHOLDS ---
TRACK_STRAIGHT_TH = 0.15
TRACK_CURVE_TH = 0.45
TRACK_HYST = 0.03

# --- STABLE PID + FEEDFORWARD ALGORITHM ---
# Adaptive low-pass filter cho cua muot
STABLE_PID_ENABLE = True
STABLE_DEBUG = False
FEEDFORWARD_GAIN = 0.5       
LOWPASS_ALPHA_STRAIGHT = 0.15  # Tang tu 0.10 de phan hoi nhanh hon
LOWPASS_ALPHA_CURVE = 0.50     # Tang tu 0.40 cho cua muot hon
MAX_STEER_RATE_NORMAL = 10     # Tang tu 8 
MAX_STEER_RATE_CURVE = 25      

# --- ANTI-OSCILLATION PARAMETERS (NEW) ---
DERIVATIVE_FILTER_ALPHA = 0.25   # Loc nhieu derivative (0.1=smooth, 0.5=responsive)
STEERING_DEADBAND = 3            # Khong phan hoi khi |steer| < 3 (chong jitter)
MAX_STEER_ACCEL = 15             # Max rate khi lai them cung huong
MAX_STEER_DECEL = 8              # Max rate khi doi huong (chong overshoot)
CURVE_EXIT_DECAY = 0.85          # Decay factor khi ra cua (thay vi 0.5)

# --- ROI PROCESSING ---
ROI_SCALE = 0.4           # Giam tu 0.5 de tang FPS           

# --- SPEED CONTROL ---
MIN_SPEED_WITH_LINE = 2   
LINE_LOST_GRACE = 0.25    
CORNER_SLOWDOWN_K = 1.10  
MIN_SPEED_FACTOR = 0.15   

# --- STEERING PID ---
W_NEAR = 0.35             
W_FAR = 0.75              
BOOST_K = 0.6             
MAX_SLEW_STEER = 25             
MAX_SLEW_PAN = 20         

# --- CONTROL FEATURES ---
ADAPTIVE_PID_ENABLED = True      
TEMPORAL_FILTER_ENABLED = False  
SMART_STEERING_ENABLED = True   

# --- FAR ROI ---
FAR_GAP_RATIO = 0.25      
FAR_H_RATIO = 0.8         
FAR_SKIP_FRAMES = 4       

# --- DISPLAY ---
DISPLAY_SKIP = 4          
CAM1_UPDATE_HZ = 5        

# --- SIGN AI ---
SIGN_AI_HZ = 15           
BOOST_TARGET = 15         
BOOST_DURATION = 3.0
BOOST_RAMP_TIME = 1.0     # Thoi gian tang/giam dan (giay)        

# =============================================================================
# HELPER FUNCTIONS
# =============================================================================

def draw_text_bg(img, text, org, scale=0.9, fg=(0,255,0), bg=(0,0,0)):
    font = cv2.FONT_HERSHEY_SIMPLEX
    (tw, th), _ = cv2.getTextSize(text, font, scale, 2)
    x, y = org
    cv2.rectangle(img, (x-6, y-th-8), (x+tw+6, y+6), bg, -1)
    cv2.putText(img, text, (x, y), font, scale, fg, 2, cv2.LINE_AA)

def find_arduino_port(prefer=SERIAL_PORT):
    try:
        from pathlib import Path
        if Path(prefer).exists():
            return prefer
    except: pass
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if "ttyACM" in p.device: return p.device
    for p in ports:
        if "ttyUSB" in p.device: return p.device
    return prefer

def xrgb_to_bgr(frame):
    if frame is None: return None
    if frame.ndim == 3 and frame.shape[2] == 4:
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
    return frame

# =============================================================================
# TRAFFIC LIGHT AI
# =============================================================================

class TrafficLightAI:
    def __init__(self, model_path="/home/vinh/models/traffic_light/best_float16.tflite",
                 meta_path="/home/vinh/models/traffic_light/metadata.yaml",
                 cam_index=1, score_th=0.45, fps=10):  # FPS: 12->10
        self.model_path = model_path
        self.meta_path = meta_path
        self.cam_index = cam_index
        self.score_th = score_th
        self.fps = max(1, fps)
        self._stop = threading.Event()
        self._thread = None
        self._latest = None
        self._last_frame = None
        
        self.names = {0:"green-lights", 1:"red-lights", 5:"yellow-lights"}
        try:
            with open(meta_path, "r", encoding="utf-8", errors="ignore") as f:
                for line in f:
                    if ":" in line and line[0].isdigit():
                        k, v = line.split(":", 1)
                        self.names[int(k.strip())] = v.strip()
        except: pass
        
        self.it = tflite.Interpreter(model_path=model_path, num_threads=2)
        self.it.allocate_tensors()
        self.inp = self.it.get_input_details()[0]
        self.out = self.it.get_output_details()[0]

    def start(self):
        if self._thread and self._thread.is_alive(): return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread: self._thread.join(timeout=1.0)

    def get_state(self): return self._latest
    def get_frame(self): return self._last_frame

    def _is_light_on(self, roi, color):
        if roi is None or roi.size == 0: return False
        h, w = roi.shape[:2]
        if h < 8 or w < 8: return False
        
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        H, S, V = hsv[:,:,0], hsv[:,:,1], hsv[:,:,2]
        bright, sat = (V >= 150), (S >= 40)
        
        if color == "GREEN":
            hue = (H >= 25) & (H <= 110)
            min_ratio = 0.015
        elif color == "YELLOW":
            hue = (H >= 15) & (H <= 45)
            min_ratio = 0.025
        elif color == "RED":
            hue = (H <= 12) | (H >= 165)
            min_ratio = 0.025
        else:
            return False
        
        return (bright & sat & hue).sum() / hue.size >= min_ratio

    def _run(self):
        cam = None
        print("[TrafficLightAI] Thread starting...")
        try:
            cam = Picamera2(self.cam_index)
            print(f"[TrafficLightAI] Camera {self.cam_index} opened")
            us = int(1e6 / self.fps)
            cfg = cam.create_preview_configuration(
                main={"size": (640, 480), "format": "XRGB8888"},
                controls={"FrameDurationLimits": (us, us)}
            )
            cam.configure(cfg)
            cam.start()
            time.sleep(0.3)
            
            period = 1.0 / self.fps
            cam_w, cam_h = 640, 480
            
            while not self._stop.is_set():
                t0 = time.time()
                frame = cam.capture_array()
                bgr = xrgb_to_bgr(frame)
                if bgr is None: continue
                
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                img = cv2.resize(rgb, (320, 320)).astype(np.float32) / 255.0
                
                self.it.set_tensor(self.inp["index"], img[None, ...])
                self.it.invoke()
                det = self.it.get_tensor(self.out["index"])[0]
                
                best = None
                for x1, y1, x2, y2, conf, cls in det:
                    conf = float(conf)
                    if conf < self.score_th: continue
                    cls = int(cls)
                    if cls not in (0, 1, 5): continue
                    
                    if max(x2, y2) <= 1.5:
                        X1, Y1 = int(x1*cam_w), int(y1*cam_h)
                        X2, Y2 = int(x2*cam_w), int(y2*cam_h)
                    else:
                        X1, Y1 = int(x1/320*cam_w), int(y1/320*cam_h)
                        X2, Y2 = int(x2/320*cam_w), int(y2/320*cam_h)
                    
                    X1, X2 = max(0, min(cam_w-1, X1)), max(0, min(cam_w-1, X2))
                    Y1, Y2 = max(0, min(cam_h-1, Y1)), max(0, min(cam_h-1, Y2))
                    if X2 <= X1 or Y2 <= Y1: continue
                    
                    if best is None or conf > best[0]:
                        best = (conf, cls, X1, Y1, X2, Y2)
                
                color, conf = None, 0.0
                if best:
                    conf, cls, X1, Y1, X2, Y2 = best
                    color = {0: "GREEN", 1: "RED", 5: "YELLOW"}.get(cls)
                    if color and not self._is_light_on(bgr[Y1:Y2, X1:X2], color):
                        color, conf = None, 0.0
                
                self._latest = (color, conf, time.time())
                
                disp = bgr.copy()
                if best:
                    _, _, X1, Y1, X2, Y2 = best
                    cv2.rectangle(disp, (X1,Y1), (X2,Y2), (0,255,0), 2)
                txt = f"TL: {color} {conf:.2f}" if color else "TL: NONE"
                draw_text_bg(disp, txt, (10, 35))
                self._last_frame = disp
                
                dt = time.time() - t0
                if dt < period: time.sleep(period - dt)
                
        except Exception as e:
            self._latest = (None, 0.0, time.time())
            print(f"[WARN] TrafficLightAI: {e}")
        finally:
            if cam: cam.stop()

# =============================================================================
# SIGN AI (UP/SLOW)
# =============================================================================

class SignAI:
    NAMES = {0: "slow", 1: "up"}
    
    def __init__(self, model_path="/home/vinh/models_upslow_float32.tflite",
                 conf_th=0.70, stable_conf=0.75, hold_ms=1500):
        self.model_path = model_path
        self.conf_th = conf_th
        self.stable_conf = stable_conf
        self.hold_ms = hold_ms
        self.fast_accept_conf = 0.80
        
        self._it = None
        self._inp = None
        self._outs = None
        self._in_h, self._in_w = 0, 0
        self._load_ok = False
        
        self._last_cls = None
        self._streak = 0
        self._confirmed = None
        self._confirmed_until = 0.0
        self._last_run = 0.0
        self._run_period = 1.0 / SIGN_AI_HZ
        
        self._thread = None
        self._stop_event = threading.Event()
        self._result_lock = threading.Lock()
        self._latest_result = (None, None, 0)
        self._last_disp_frame = None
        self._debug_count = 0  # For limiting debug prints

    def load(self):
        try:
            print(f"[SignAI] Loading model: {self.model_path}")
            it = tflite.Interpreter(model_path=self.model_path, num_threads=2)
            it.allocate_tensors()
            inp = it.get_input_details()[0]
            self._in_h, self._in_w = inp["shape"][1], inp["shape"][2]
            self._it, self._inp = it, inp
            self._outs = it.get_output_details()
            self._load_ok = True
            print(f"[SignAI] Model loaded OK! Input: {self._in_w}x{self._in_h}")
        except Exception as e:
            print(f"[ERROR] SignAI load FAILED: {e}")
        return self._load_ok

    def start_thread(self, frame_provider):
        if self._thread and self._thread.is_alive(): return
        if not self._load_ok: self.load()
        self._frame_provider = frame_provider
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop_thread(self):
        self._stop_event.set()
        if self._thread: self._thread.join(timeout=1.0)

    def get_latest_result(self):
        with self._result_lock:
            return self._latest_result

    def get_display_frame(self):
        with self._result_lock:
            return self._last_disp_frame

    def _letterbox(self, im):
        h, w = im.shape[:2]
        r = min(self._in_h / h, self._in_w / w)
        new_w, new_h = int(w * r), int(h * r)
        dw, dh = (self._in_w - new_w) // 2, (self._in_h - new_h) // 2
        im = cv2.resize(im, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
        im = cv2.copyMakeBorder(im, dh, dh, dw, dw, cv2.BORDER_CONSTANT, value=(114,114,114))
        return im, r, (dw, dh)

    def _nms(self, dets, iou_th=0.45):
        if not dets: return []
        boxes = np.array([[d[2], d[3], d[4], d[5]] for d in dets])
        scores = np.array([d[1] for d in dets])
        idxs = scores.argsort()[::-1]
        keep = []
        while idxs.size > 0:
            i = idxs[0]
            keep.append(dets[i])
            if idxs.size == 1: break
            b = boxes[i]
            bb = boxes[idxs[1:]]
            xx1, yy1 = np.maximum(b[0], bb[:,0]), np.maximum(b[1], bb[:,1])
            xx2, yy2 = np.minimum(b[2], bb[:,2]), np.minimum(b[3], bb[:,3])
            inter = np.maximum(0, xx2-xx1) * np.maximum(0, yy2-yy1)
            area_i = (b[2]-b[0]) * (b[3]-b[1])
            area_j = (bb[:,2]-bb[:,0]) * (bb[:,3]-bb[:,1])
            iou = inter / (area_i + area_j - inter + 1e-6)
            idxs = idxs[1:][iou <= iou_th]
        return keep

    def _infer(self, bgr, now_t):
        if not self._load_ok: 
            print("[SignAI] Model not loaded!")
            return None, None, 0
        if now_t - self._last_run < self._run_period:
            if self._confirmed and now_t <= self._confirmed_until:
                cls, conf, x1, y1, x2, y2 = self._confirmed
                return (self.NAMES.get(cls), conf, (x1,y1,x2,y2)), None, self._streak
            return None, None, self._streak
        
        self._last_run = now_t
        H, W = bgr.shape[:2]
        lb, r, (padx, pady) = self._letterbox(bgr)
        rgb = cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        
        self._it.set_tensor(self._inp["index"], rgb[None, ...])
        self._it.invoke()
        
        pred = None
        for i, od in enumerate(self._outs):
            arr = self._it.get_tensor(od["index"])
            arr_sq = np.squeeze(arr)
            if arr_sq.ndim == 2 and arr_sq.shape[1] == 6:
                pred = arr_sq
                break
            if arr_sq.ndim == 2 and arr_sq.shape[0] == 6:
                pred = arr_sq.T
                break
        
        dets = []
        if pred is not None:
            for row in pred:
                x, y, w, h = row[:4]
                
                if w <= 0 or h <= 0:
                    continue
                
                score0, score1 = row[4], row[5]  
                cls = 0 if score0 > score1 else 1
                conf = float(max(score0, score1))
                
                if conf < self.conf_th:
                    continue
                x1, y1 = x - w/2, y - h/2
                x2, y2 = x + w/2, y + h/2
                
                dets.append((cls, conf, float(x1), float(y1), float(x2), float(y2)))
        
        self._debug_count += 1
        
        dets = self._nms(dets)
        
        best = None
        for cls, conf, x1, y1, x2, y2 in dets:

            if max(x2, y2) <= 1.5:
                x1, x2 = x1 * self._in_w, x2 * self._in_w
                y1, y2 = y1 * self._in_h, y2 * self._in_h
            
            x1, x2 = (x1 - padx) / r, (x2 - padx) / r
            y1, y2 = (y1 - pady) / r, (y2 - pady) / r
            x1, x2 = int(max(0, min(W-1, x1))), int(max(0, min(W-1, x2)))
            y1, y2 = int(max(0, min(H-1, y1))), int(max(0, min(H-1, y2)))
            
            if x2 <= x1 or y2 <= y1: continue
            
            if best is None or conf > best[1]:
                best = (cls, conf, x1, y1, x2, y2)
        
        if best and best[1] >= self.stable_conf:
            cls = best[0]
            if self._last_cls == cls:
                self._streak += 1
            else:
                self._last_cls = cls
                self._streak = 1
            if best[1] >= self.fast_accept_conf or self._streak >= 1:
                self._confirmed = best
                self._confirmed_until = now_t + self.hold_ms / 1000.0
        else:
            if self._confirmed and now_t > self._confirmed_until:
                self._confirmed = None
            self._last_cls = None
            self._streak = 0
        
        confirmed = None
        if self._confirmed:
            cls, conf, x1, y1, x2, y2 = self._confirmed
            confirmed = (self.NAMES.get(cls), conf, (x1, y1, x2, y2))
        
        debug_best = None
        if best:
            cls, conf, x1, y1, x2, y2 = best
            debug_best = (self.NAMES.get(cls), conf, (x1, y1, x2, y2))
        
        return confirmed, debug_best, self._streak

    def _loop(self):
        print("[SignAI] Thread started!")
        loop_count = 0
        while not self._stop_event.is_set():
            try:
                result = self._frame_provider()
                if result is None:
                    if loop_count % 100 == 0:
                        print("[SignAI] No frame from provider")
                    loop_count += 1
                    time.sleep(0.05)
                    continue
                
                bgr, ts = result
                if bgr is None:
                    time.sleep(0.05)
                    continue
                
                loop_count += 1
                confirmed, debug_best, streak = self._infer(bgr, ts)
                
                with self._result_lock:
                    self._latest_result = (confirmed, debug_best, streak)
                    disp = bgr.copy()
                    if debug_best:
                        nm, cf, (x1, y1, x2, y2) = debug_best
                        cv2.rectangle(disp, (x1, y1), (x2, y2), (255, 255, 0), 2)
                    if confirmed:
                        nm, conf, (x1, y1, x2, y2) = confirmed
                        cv2.rectangle(disp, (x1, y1), (x2, y2), (0, 255, 255), 3)
                        draw_text_bg(disp, f"SIGN: {nm}", (10, 75))
                    else:
                        draw_text_bg(disp, "SIGN: NONE", (10, 75))
                    self._last_disp_frame = disp
                
            except Exception as e:
                print(f"[WARN] SignAI: {e}")
                time.sleep(0.1)

# MAIN GUI
# =============================================================================

class LineFollowGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Line Follower v8")
        self.root.geometry("1100x650")
        
        # Camera
        self.picam2 = Picamera2()
        self.frame_width, self.frame_height = 800, 600  
        self.cam_started = False
        
        # State
        self.last_frame_time = time.time()
        self.current_fps = 0.0
        self.video_running = True
        self._frame_count = 0
        
        self.last_error = 0.0
        self.prev_error_px = 0.0
        self.has_line = False
        
        # Stable PID variables
        self.steer_filter = 0.0      
        self.last_steer_cmd = 0       
        self.abs_err = 0.0
        self.track_state = "UNKNOWN"
        
        # Anti-oscillation variables (NEW)
        self.filtered_derivative = 0.0  # Loc derivative de giam jitter
        self.prev_steer_direction = 0   # Theo doi huong lai truoc do
        
        # Adaptive PID variables
        self.adaptive_pid_enabled = ADAPTIVE_PID_ENABLED
        self.current_kp = 0.8
        self.current_kd = 0.2
        
        # Temporal filtering variables
        self.error_history = []
        self.error_history_size = 5
        self.filtered_error = 0.0
        
        # Smart corner prediction variables
        self.corner_history = []
        self.corner_history_size = 10
        self.predicted_steering = 0.0
        self.last_corner_type = "STRAIGHT"
        self.corner_confidence = 0.0
        self.smart_steering_enabled = SMART_STEERING_ENABLED
        
                
                
        self.auto_mode = False
        self.steer_cmd, self.pan_cmd, self.speed_cmd = 0, 0, 0
        self._pan_filt = 0.0
        self._steer_out, self._pan_out = 0, 0
        
        self._last_line_time = time.time()
        self._last_good_steer, self._last_good_pan = 0, 0
        
        # Serial
        self.serial_port = None
        self.serial_dev = find_arduino_port()
        self._last_serial_send = 0.0
        self._serial_enabled = True
        self._open_serial()
        
        # Traffic Light AI
        self.tl_ai = TrafficLightAI()
        self.tl_ai.start()
        self.tl_color, self.tl_conf, self.tl_ts = None, 0.0, 0.0
        self.show_cam1 = True  
        self._last_cam1_update = 0.0
        
        # Sign AI
        self.sign_ai_enabled = True
        self.sign_apply_to_speed = True
        self.sign_ai = SignAI()
        self.sign_ai.load()
        self.sign_ai.start_thread(self._get_cam1_frame)
        self._sign_last_confirm = None
        self._sign_up_req, self._sign_down_req = False, False
        
        # Boost state
        self._boost_active = False
        self._boost_start = 0.0
        self._boost_original_slider = 0
        self._boost_paused = False
        self._boost_pause_total = 0.0
        
        self._build_gui()
        self._open_camera()
        self._update_video()
        
        self.root.protocol("WM_DELETE_WINDOW", self.on_quit)

    def _get_cam1_frame(self):
        if not self.sign_ai_enabled: return None
        frame = self.tl_ai.get_frame()
        if frame is None: return None
        bgr = xrgb_to_bgr(frame)
        return (bgr, time.time()) if bgr is not None else None

    def _open_serial(self):
        try:
            self.serial_port = serial.Serial(self.serial_dev, SERIAL_BAUD, timeout=0.0)
            time.sleep(1.5)
            print(f"Serial: {self.serial_dev}")
        except Exception as e:
            self.serial_port = None
            print(f"[WARN] Serial: {e}")

    def _send_to_arduino(self, speed, steer, pan):
        now = time.time()
        if now - self._last_serial_send < 1.0 / SERIAL_HZ: return
        self._last_serial_send = now
        
        if self.serial_port is None:
            if int(now) % 3 == 0: self._open_serial()
            return
        
        speed = int(max(0, min(255, speed)))
        steer = int(max(-100, min(100, steer)))
        pan = int(max(-100, min(100, pan)))
        

        ds = max(-MAX_SLEW_STEER, min(MAX_SLEW_STEER, steer - self._steer_out))
        dp = max(-MAX_SLEW_PAN, min(MAX_SLEW_PAN, pan - self._pan_out))
        self._steer_out += ds
        self._pan_out += dp
        
        try:
            if self._serial_enabled:
                self.serial_port.write(f"{speed} {self._steer_out} {self._pan_out}\n".encode())
        except:
            self.serial_port = None

    def _build_gui(self):
        main = ttk.Frame(self.root, padding=5)
        main.pack(fill=tk.BOTH, expand=True)
        
        left = ttk.Frame(main)
        left.pack(side=tk.LEFT, fill=tk.BOTH)
        right = ttk.Frame(main)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
        
        # ESC & DRIVE
        grp = ttk.LabelFrame(left, text="DRIVE", padding=5)
        grp.pack(fill=tk.X, pady=5)
        
        ttk.Label(grp, text="Speed (0-80)").pack(anchor=tk.W)
        self.scale_speed = ttk.Scale(grp, from_=0, to=80, orient=tk.HORIZONTAL, length=250)
        self.scale_speed.pack(fill=tk.X)
        
        ttk.Label(grp, text="Speed scale").pack(anchor=tk.W)
        self.scale_speed_scale = ttk.Scale(grp, from_=0.0, to=1.0, orient=tk.HORIZONTAL, length=250)
        self.scale_speed_scale.set(1.0)
        self.scale_speed_scale.pack(fill=tk.X)
        
        btns = ttk.Frame(grp)
        btns.pack(fill=tk.X, pady=5)
        ttk.Button(btns, text="STOP", command=self.on_stop).pack(side=tk.LEFT, padx=2)
        ttk.Button(btns, text="E-STOP", command=self.on_emergency_stop).pack(side=tk.LEFT, padx=2)
        self.btn_auto = ttk.Button(btns, text="AUTO OFF", command=self.on_auto_toggle)
        self.btn_auto.pack(side=tk.LEFT, padx=2)
        ttk.Button(btns, text="CAM1", command=self.toggle_cam1).pack(side=tk.LEFT, padx=2)
        
        # CAMERA
        grp = ttk.LabelFrame(left, text="CAMERA", padding=5)
        grp.pack(fill=tk.X, pady=5)
        
        f = ttk.Frame(grp)
        f.pack(fill=tk.X)
        ttk.Label(f, text="Res:").pack(side=tk.LEFT)
        self.combo_res = ttk.Combobox(f, values=["640x480", "800x600"], width=10, state="readonly")
        self.combo_res.set("800x600")
        self.combo_res.pack(side=tk.LEFT, padx=5)
        self.combo_res.bind("<<ComboboxSelected>>", self.on_resolution_change)
        
        f = ttk.Frame(grp)
        f.pack(fill=tk.X)
        ttk.Label(f, text="FPS:").pack(side=tk.LEFT)
        self.combo_fps = ttk.Combobox(f, values=["15", "20", "30"], width=5, state="readonly")
        self.combo_fps.set("30")
        self.combo_fps.pack(side=tk.LEFT, padx=5)
        
        ttk.Label(grp, text="ROI top %").pack(anchor=tk.W)
        self.scale_roi_top = ttk.Scale(grp, from_=0, to=100, orient=tk.HORIZONTAL, length=250)
        self.scale_roi_top.set(25)  # ROI cao hon d? th?y cua s?m hon
        self.scale_roi_top.pack(fill=tk.X)
        
        ttk.Label(grp, text="ROI height %").pack(anchor=tk.W)
        self.scale_roi_height = ttk.Scale(grp, from_=0, to=100, orient=tk.HORIZONTAL, length=250)
        self.scale_roi_height.set(30)
        self.scale_roi_height.pack(fill=tk.X)
        
        self.show_roi_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(grp, text="Show ROI", variable=self.show_roi_var).pack(anchor=tk.W)
        
        # IMAGE
        grp = ttk.LabelFrame(left, text="IMAGE", padding=5)
        grp.pack(fill=tk.X, pady=5)
        
        f = ttk.Frame(grp)
        f.pack(fill=tk.X)
        ttk.Label(f, text="Blur:").pack(side=tk.LEFT)
        self.combo_blur = ttk.Combobox(f, values=["3", "5", "7"], width=5, state="readonly")
        self.combo_blur.set("5")
        self.combo_blur.pack(side=tk.LEFT, padx=5)
        
        f = ttk.Frame(grp)
        f.pack(fill=tk.X)
        ttk.Label(f, text="Threshold:").pack(side=tk.LEFT)
        self.combo_th_mode = ttk.Combobox(f, values=["Global", "Adaptive"], width=10, state="readonly")
        self.combo_th_mode.set("Global")
        self.combo_th_mode.pack(side=tk.LEFT, padx=5)
        
        ttk.Label(grp, text="Thresh value").pack(anchor=tk.W)
        self.scale_th_val = ttk.Scale(grp, from_=0, to=255, orient=tk.HORIZONTAL, length=250)
        self.scale_th_val.set(120)
        self.scale_th_val.pack(fill=tk.X)
        
        ttk.Label(grp, text="Morph (0-2)").pack(anchor=tk.W)
        self.scale_morph = ttk.Scale(grp, from_=0, to=2, orient=tk.HORIZONTAL, length=250)
        self.scale_morph.set(1)
        self.scale_morph.pack(fill=tk.X)
        
        f = ttk.Frame(grp)
        f.pack(fill=tk.X)
        ttk.Label(f, text="View:").pack(side=tk.LEFT)
        self.combo_view = ttk.Combobox(f, values=["Original", "Gray", "Binary", "Binary+Line"], width=12, state="readonly")
        self.combo_view.set("Original")
        self.combo_view.pack(side=tk.LEFT, padx=5)
        
        # STEERING
        grp = ttk.LabelFrame(left, text="STEERING", padding=5)
        grp.pack(fill=tk.X, pady=5)
        
        ttk.Label(grp, text="Kp").pack(anchor=tk.W)
        self.scale_kp = ttk.Scale(grp, from_=0.0, to=2.0, orient=tk.HORIZONTAL, length=250)
        self.scale_kp.set(0.8)  
        self.scale_kp.pack(fill=tk.X)
        
        ttk.Label(grp, text="Kd").pack(anchor=tk.W)
        self.scale_kd = ttk.Scale(grp, from_=0.0, to=1.0, orient=tk.HORIZONTAL, length=250)
        self.scale_kd.set(0.2)  
        self.scale_kd.pack(fill=tk.X)
        
        ttk.Label(grp, text="Max steer").pack(anchor=tk.W)
        self.scale_max_steer = ttk.Scale(grp, from_=0.2, to=1.0, orient=tk.HORIZONTAL, length=250)
        self.scale_max_steer.set(1.0)
        self.scale_max_steer.pack(fill=tk.X)
        
        ttk.Label(grp, text="Smooth").pack(anchor=tk.W)
        self.scale_steer_smooth = ttk.Scale(grp, from_=0.0, to=1.0, orient=tk.HORIZONTAL, length=250)
        self.scale_steer_smooth.set(0.3)
        self.scale_steer_smooth.pack(fill=tk.X)
        
        # PAN
        grp = ttk.LabelFrame(left, text="PAN", padding=5)
        grp.pack(fill=tk.X, pady=5)
        
        ttk.Label(grp, text="Gain").pack(anchor=tk.W)
        self.scale_pan_gain = ttk.Scale(grp, from_=0.0, to=1.5, orient=tk.HORIZONTAL, length=250)
        self.scale_pan_gain.set(1.0)
        self.scale_pan_gain.pack(fill=tk.X)
        
        ttk.Label(grp, text="Smooth").pack(anchor=tk.W)
        self.scale_pan_smooth = ttk.Scale(grp, from_=0.0, to=1.0, orient=tk.HORIZONTAL, length=250)
        self.scale_pan_smooth.set(0.2)
        self.scale_pan_smooth.pack(fill=tk.X)
        
        ttk.Label(grp, text="Deadband").pack(anchor=tk.W)
        self.scale_pan_dead = ttk.Scale(grp, from_=0, to=50, orient=tk.HORIZONTAL, length=250)
        self.scale_pan_dead.set(25)  
        self.scale_pan_dead.pack(fill=tk.X)
        
        # VIDEO
        vf = ttk.LabelFrame(right, text="VIDEO", padding=5)
        vf.pack(fill=tk.BOTH, expand=True)
        self.video_label = tk.Label(vf, bg="black")
        self.video_label.pack(fill=tk.BOTH, expand=True)
        
        # STATUS
        sf = ttk.Frame(right)
        sf.pack(fill=tk.X, pady=5)
        self.status_label = ttk.Label(sf, text="Status: ...")
        self.status_label.pack(side=tk.LEFT, padx=5)
        ttk.Button(sf, text="QUIT", command=self.on_quit).pack(side=tk.RIGHT, padx=5)

    def _open_camera(self):
        if self.cam_started:
            try: self.picam2.stop()
            except: pass
        try:
            config = self.picam2.create_preview_configuration(
                main={"size": (self.frame_width, self.frame_height), "format": "RGB888"}
            )
            self.picam2.configure(config)
            self.picam2.start()
            self.cam_started = True
        except:
            self.cam_started = False

    def on_resolution_change(self, e=None):
        self._open_camera()

    def toggle_cam1(self):
        self.show_cam1 = not self.show_cam1
        if self.show_cam1:
            print("[CAM1] Window ON")
        else:
            print("[CAM1] Window OFF")
            try: cv2.destroyWindow("CAM1_AI")
            except: pass

    def on_stop(self):
        self.auto_mode = False
        self.btn_auto.config(text="AUTO OFF")
        self.speed_cmd = self._apply_boost(0)
        self.speed_cmd = self._apply_tl(self.speed_cmd)
        self._send_to_arduino(self.speed_cmd, 0, 0)

    def on_emergency_stop(self):
        self.auto_mode = False
        self.btn_auto.config(text="AUTO OFF")
        self.scale_speed.set(0)
        self._send_to_arduino(0, 0, 0)

    def on_auto_toggle(self):
        self.auto_mode = not self.auto_mode
        self.btn_auto.config(text="AUTO ON" if self.auto_mode else "AUTO OFF")
        if not self.auto_mode:
            self.steer_cmd, self.pan_cmd = 0, 0

    def _get_color_mask(self, hsv):
        if USE_CYAN_LINE:
            return cv2.inRange(hsv, HSV_CYAN[0], HSV_CYAN[1])
        elif USE_YELLOW_LINE:
            return cv2.inRange(hsv, HSV_YELLOW[0], HSV_YELLOW[1])
        else:
            return cv2.inRange(hsv, HSV_BLACK[0], HSV_BLACK[1])
# đoạn này là xử lý ảnh
    def _process_roi(self, roi):
        h, w = roi.shape[:2]
        roi_small = cv2.resize(roi, None, fx=ROI_SCALE, fy=ROI_SCALE, interpolation=cv2.INTER_LINEAR)
        h_s, w_s = roi_small.shape[:2]
        k = max(3, int(self.combo_blur.get()))
        if k % 2 == 0: k += 1
        roi_blurred = cv2.GaussianBlur(roi_small, (k, k), 0)
        gray = cv2.cvtColor(roi_blurred, cv2.COLOR_RGB2GRAY)
        
        hsv = cv2.cvtColor(roi_blurred, cv2.COLOR_RGB2HSV)
        binary = self._get_color_mask(hsv)
        
        morph = int(self.scale_morph.get())
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
# đoạn này là xử lý ảnh nơi camera thực hiện việc "nhìn" và tính toán xem đường kẻ đang nằm ở đâu 
        if morph >= 1:
            binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)
        if morph >= 2:
            binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best_cnt, max_area = None, 0
        min_area = h_s * w_s * 0.005
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area > max_area and area >= min_area:
                max_area = area
                best_cnt = cnt
        
        cx, error = None, 0.0
        has_line = False
        if best_cnt is not None:
            M = cv2.moments(best_cnt)
            if M["m00"] != 0:
                cx_s = M["m10"] / M["m00"]
                cx = int(cx_s / ROI_SCALE)
                error = (cx_s - w_s / 2) / ROI_SCALE
                has_line = True
        
        return has_line, error, cx, gray, binary, best_cnt
# đoạn này là xử lý video
    def _update_video(self):
        if not self.video_running or not self.cam_started:
            return
        
        try:
            frame = self.picam2.capture_array()
        except:
            self.root.after(50, self._update_video)
            return
        
        h, w = frame.shape[:2]
        
        # ROI
        y_top = int(self.scale_roi_top.get() / 100.0 * h)
        roi_h = int(self.scale_roi_height.get() / 100.0 * h)
        y_bottom = min(h, max(y_top + 1, y_top + roi_h))
        
        roi = frame[y_top:y_bottom, :, :]
        roi_h, roi_w = roi.shape[:2]
        
        display = frame.copy()
        
        try:
            # Near ROI
            self.has_line, error_val, cx_line, gray, binary, main_cnt = self._process_roi(roi)
            
            # Apply temporal filtering to reduce noise
            if TEMPORAL_FILTER_ENABLED and self.has_line:
                filtered_error = self.apply_temporal_filter(error_val)
            else:
                filtered_error = error_val
            
            # Far ROI
            run_far = (self._frame_count % FAR_SKIP_FRAMES == 0)
            far_gap = int(roi_h * FAR_GAP_RATIO)
            far_h = int(roi_h * FAR_H_RATIO)
            far_bottom = max(0, y_top - far_gap)
            far_top = max(0, far_bottom - far_h)
            
            self.has_line_far, self.error_far_norm = False, 0.0
            cx_far = None
            
            if run_far and far_bottom > far_top:
                roi_far = frame[far_top:far_bottom, :, :]
                far_h_px, far_w_px = roi_far.shape[:2]
                if far_h_px > 0 and far_w_px > 0:
                    has_far, err_far, cx_far, _, _, _ = self._process_roi(roi_far)
                    if has_far:
                        self.has_line_far = True
                        self.error_far_norm = max(-1, min(1, err_far / (far_w_px / 2)))
                        if cx_far:
                            cv2.circle(display, (cx_far, (far_top + far_bottom) // 2), 6, (0, 0, 255), -1)
            
            # Track state
            if self.has_line and roi_w > 0:
                self.error_norm = max(-1, min(1, filtered_error / (roi_w / 2)))
                self.abs_err = abs(self.error_norm)
                self.track_state = self._classify_track()
            else:
                self.error_norm, self.abs_err = 0.0, 0.0
                self.track_state = "UNKNOWN"
            
            # Control
            self._compute_and_send(filtered_error, roi_w, self.has_line)
            
            # Display
            self._frame_count += 1
            if self._frame_count % DISPLAY_SKIP == 0:
                view = self.combo_view.get()
                if view == "Gray":
                    g_full = cv2.resize(gray, (roi_w, roi_h), interpolation=cv2.INTER_LINEAR)
                    display[y_top:y_bottom, :, :] = cv2.cvtColor(g_full, cv2.COLOR_GRAY2RGB)
                elif view in ("Binary", "Binary+Line"):
                    b_full = cv2.resize(binary, (roi_w, roi_h), interpolation=cv2.INTER_NEAREST)
                    b3 = cv2.cvtColor(b_full, cv2.COLOR_GRAY2RGB)
                    if view == "Binary+Line" and main_cnt is not None:
                        cnt_scaled = (main_cnt.astype(np.float32) / ROI_SCALE).astype(np.int32)
                        cv2.drawContours(b3, [cnt_scaled], -1, (255, 255, 0), 2)
                    if cx_line:
                        cv2.line(b3, (cx_line, 0), (cx_line, roi_h - 1), (255, 0, 0), 2)
                    cv2.line(b3, (roi_w//2, 0), (roi_w//2, roi_h - 1), (0, 255, 255), 2)
                    display[y_top:y_bottom, :, :] = b3
                
                if self.show_roi_var.get():
                    cv2.rectangle(display, (0, y_top), (w - 1, y_bottom - 1), (0, 255, 0), 2)
                    cv2.rectangle(display, (0, far_top), (w - 1, far_bottom - 1), (255, 0, 0), 2)
                
                img = ImageTk.PhotoImage(image=Image.fromarray(display))
                self.video_label.img_tk = img
                self.video_label.configure(image=img)
            
            # FPS
            now = time.time()
            dt = now - self.last_frame_time
            self.current_fps = 1.0 / dt if dt > 0 else 0
            self.last_frame_time = now
            
            self.status_label.config(text=
                f"FPS:{self.current_fps:.0f} Spd:{self.speed_cmd} Str:{self.steer_cmd} "
                f"Err:{self.abs_err:.2f} Far:{self.error_far_norm:.2f} {self.track_state} "
                f"Line:{self.has_line} Serial:{'OK' if self.serial_port else 'ERR'}"
            )
            
        except Exception as e:
            print(f"[ERR] {e}")
            self._compute_and_send(0, 1, False)
        
        try:
            delay = int(1000 / float(self.combo_fps.get()))
        except:
            delay = 33
        
        self.root.after(delay, self._update_video)
# đoạn này là thuật toán điều khiển 
    def _compute_and_send(self, error_px, roi_w, has_line):
        base = int(self.scale_speed.get() * self.scale_speed_scale.get())
        self._update_tl()
        self._update_cam1_window()        
        steer = 0
        if self.auto_mode and has_line and roi_w > 0:
            e_near = max(-1, min(1, error_px / (roi_w / 2)))  # Chu?n hóa sai s? d? dua vào b? di?u khi?n.
            e_far = self.error_far_norm if self.has_line_far else e_near      
            if self.smart_steering_enabled:
                smart_error, speed_factor, corner_type, confidence = self.compute_smart_steering(e_near, e_far, base)
                e_cmd = smart_error
                
     
                if corner_type == "HAIRPIN":
                    base = int(base * 0.6)  
                elif corner_type == "CURVE":
                    base = int(base * 0.8) 
# đoạn này dùng để chuyển hóa dữ liệu  chuyển đổi giá trị pixel sang tỉ lệ từ -1.0 đến 1.0.
                if STABLE_DEBUG:
                    print(f"[SMART] Corner: {corner_type} Conf: {confidence:.2f} SpeedAdj: {speed_factor:.2f}")
            else:
                e_mix = W_NEAR * e_near + W_FAR * e_far
                boost = max(1, min(1.8, 1 + BOOST_K * abs(e_far)))
                e_cmd = max(-1, min(1, e_mix * boost))
            
            if self.adaptive_pid_enabled:
                kp, kd = self.get_adaptive_pid(base) 
            else:
                kp, kd = self.scale_kp.get(), self.scale_kd.get() 
            
            de = (error_px - self.prev_error_px) / (roi_w / 2) if roi_w > 0 else 0
            
            # lọc đạo hàm để giảm nhiễu (MỚI)
            self.filtered_derivative = DERIVATIVE_FILTER_ALPHA * de + (1 - DERIVATIVE_FILTER_ALPHA) * self.filtered_derivative
      
            if STABLE_PID_ENABLE:
                if self.track_state in ("CURVE", "HAIRPIN"):
                    lowpass_alpha = LOWPASS_ALPHA_CURVE
                    max_steer_rate = MAX_STEER_RATE_CURVE
                else:
                    lowpass_alpha = LOWPASS_ALPHA_STRAIGHT
                    max_steer_rate = MAX_STEER_RATE_NORMAL
                
            
                u_pid = kp * e_cmd + kd * self.filtered_derivative
                u_ff = FEEDFORWARD_GAIN * e_cmd
                
                u_total = u_pid + u_ff
                max_s = self.scale_max_steer.get()
                u_total = max(-max_s, min(max_s, u_total))
                
                if hasattr(self, '_prev_track_state') and self._prev_track_state in ("CURVE", "HAIRPIN") \
                   and self.track_state == "STRAIGHT":
                    self.steer_filter *= CURVE_EXIT_DECAY
                self._prev_track_state = self.track_state
                
                self.steer_filter = lowpass_alpha * u_total + (1 - lowpass_alpha) * self.steer_filter
                
                steer_raw = int(self.steer_filter * 100) * STEER_SIGN
                
                steer_change = steer_raw - self.last_steer_cmd
                same_direction = (steer_change * self.last_steer_cmd >= 0)
                
                if same_direction:
                    rate_limit = MAX_STEER_ACCEL
                else:
                    rate_limit = MAX_STEER_DECEL
                
                if self.track_state in ("CURVE", "HAIRPIN"):
                    rate_limit = max_steer_rate
                
                if abs(steer_change) > rate_limit:
                    steer_raw = self.last_steer_cmd + (rate_limit if steer_change > 0 else -rate_limit)
                
                if abs(steer_raw) < STEERING_DEADBAND:
                    steer_raw = 0
                
                steer = steer_raw
                self.last_steer_cmd = steer_raw
                
                if STABLE_DEBUG:
                    print(f"[STABLE] State:{self.track_state} Alpha:{lowpass_alpha:.2f} Rate:{max_steer_rate} Steer:{steer}")
            else:
                u = kp * e_cmd + kd * de
                max_s = self.scale_max_steer.get()
                u = max(-max_s, min(max_s, u))
                steer = int(u * 100) * STEER_SIGN
            
            self.prev_error_px = error_px
        
        alpha = self.scale_steer_smooth.get()
        self.steer_cmd = int(alpha * steer + (1 - alpha) * self.steer_cmd)
        
        speed = base
        if self.auto_mode:
            if not has_line:
                now = time.time()
                if now - self._last_line_time < LINE_LOST_GRACE:
                    speed = max(5, int(base * 0.15))
                    self.steer_cmd = self._last_good_steer
                else:
                    speed = max(4, int(base * 0.18))
            else:
                factor = max(MIN_SPEED_FACTOR, 1 - CORNER_SLOWDOWN_K * self.abs_err)
                speed = int(base * factor)
                
                far_abs = int(abs(self.error_far_norm) * 100)
                if far_abs >= 65: speed = min(speed, int(base * 0.35))
                if far_abs >= 75: speed = min(speed, int(base * 0.25))
                
                if base > 0:
                    speed = max(MIN_SPEED_WITH_LINE, speed)
                    
                if not self.smart_steering_enabled and self.corner_boost_enabled:
                    corner_boost = self.calculate_corner_boost(speed, 
                        max(-1, min(1, error_px / (roi_w / 2))) if roi_w > 0 else 0.0, 
                        self.error_far_norm)
                    speed = min(speed + corner_boost, 80)  
        
        self.speed_cmd = max(0, min(255, speed))
        
        
        pan_gain = self.scale_pan_gain.get()
        pan_alpha = self.scale_pan_smooth.get()
        pan_dead = self.scale_pan_dead.get()
        
        pan_target = self.steer_cmd * pan_gain
        if abs(pan_target) < pan_dead: pan_target = 0
        
      
        if hasattr(self, '_last_pan_target'):
            if abs(pan_target - self._last_pan_target) < 8: 
                pan_target = self._last_pan_target
        self._last_pan_target = pan_target
        
        self._pan_filt = pan_alpha * pan_target + (1 - pan_alpha) * self._pan_filt
        self.pan_cmd = int(self._pan_filt) * PAN_SIGN
        
        if has_line and self.auto_mode:
            self._last_line_time = time.time()
            self._last_good_steer = self.steer_cmd
            self._last_good_pan = self.pan_cmd
        
        if not self.auto_mode:
            self.steer_cmd, self.pan_cmd = 0, 0
            self.speed_cmd = base
        
        self.speed_cmd = self._apply_boost(self.speed_cmd)
        self.speed_cmd = self._apply_tl(self.speed_cmd)
        self._send_to_arduino(self.speed_cmd, self.steer_cmd, self.pan_cmd)

    def get_adaptive_pid(self, speed_cmd):
   
        speed_factor = speed_cmd / 80.0
        
        if speed_factor <= 0.1:  
            kp, kd = 1.0, 0.2     
        elif speed_factor <= 0.3: 
            kp, kd = 0.8, 0.2    
        else: 
            kp, kd = 0.6, 0.25   
            
        return kp, kd

    def apply_temporal_filter(self, error_val):
        self.error_history.append(error_val)
    
        if len(self.error_history) > self.error_history_size:
            self.error_history.pop(0)

        if len(self.error_history) >= 3:
            filtered = np.median(self.error_history)
        else:
            filtered = error_val
            
        return filtered



# đoạn này dự đoán góc lái sớm 
    def predict_corner_approach(self, error_near, error_far, speed):
        self.corner_history.append({
            'error_near': error_near,
            'error_far': error_far,
            'speed': speed,
            'time': time.time()
        })


        if len(self.corner_history) > self.corner_history_size:
            self.corner_history.pop(0)
        
        if len(self.corner_history) < 3:
            return 0.0, "STRAIGHT", 0.0
        recent_errors = [h['error_far'] for h in self.corner_history[-3:]]
        error_trend = np.mean(np.diff(recent_errors)) if len(recent_errors) > 1 else 0.0
        abs_error_far = abs(error_far)


# đoạn này là dự đoán cua sớm 
        if abs_error_far > 0.7:  
            corner_type = "HAIRPIN"
            confidence = min(1.0, abs_error_far / 0.8)
        elif abs_error_far > 0.4:  
            corner_type = "CURVE"
            confidence = min(1.0, abs_error_far / 0.6)
        elif abs_error_far > 0.15:  
            corner_type = "LIGHT_CURVE"
            confidence = min(1.0, abs_error_far / 0.3)
        else:
            corner_type = "STRAIGHT"
            confidence = 0.0
        
        if corner_type == "HAIRPIN":
            predicted = np.sign(error_far) * min(0.8, abs_error_far * 1.2)
        elif corner_type == "CURVE":
            predicted = np.sign(error_far) * min(0.6, abs_error_far * 1.0 + error_trend * 0.3)
        elif corner_type == "LIGHT_CURVE":
            predicted = np.sign(error_far) * min(0.4, abs_error_far * 0.8 + error_trend * 0.2)
        else:
            predicted = np.sign(error_near) * min(0.2, abs(error_near) * 0.5)
        
        if confidence > 0.5:
            self.predicted_steering = predicted * confidence
        else:
            self.predicted_steering *= 0.9  
        
        self.last_corner_type = corner_type
        self.corner_confidence = confidence
        
        return self.predicted_steering, corner_type, confidence

    def compute_smart_steering(self, error_near, error_far, speed):
        pred_steering, corner_type, confidence = self.predict_corner_approach(error_near, error_far, speed)
        base_error = error_near
        if confidence > 0.7 and corner_type != "STRAIGHT":
            blended_error = 0.3 * base_error + 0.7 * pred_steering
        elif confidence > 0.4:
            blended_error = 0.6 * base_error + 0.4 * pred_steering
        else:
            blended_error = base_error
        
        if corner_type == "HAIRPIN":
            speed_factor = 0.6
            steering_gain = 1.3
        elif corner_type == "CURVE":
            speed_factor = 0.8
            steering_gain = 1.1
        else:
            speed_factor = 1.0
            steering_gain = 1.0
        return blended_error * steering_gain, speed_factor, corner_type, confidence
# kết thúc phần dự đoán cua sớm 

    def _classify_track(self):
        prev = self.track_state
        ae = self.abs_err
        if prev == "STRAIGHT" and ae > TRACK_STRAIGHT_TH + TRACK_HYST:
            return "CURVE"
        if prev == "CURVE":
            if ae < TRACK_STRAIGHT_TH - TRACK_HYST: return "STRAIGHT"
            if ae > TRACK_CURVE_TH + TRACK_HYST: return "HAIRPIN"
        if prev == "HAIRPIN" and ae < TRACK_CURVE_TH - TRACK_HYST:
            return "CURVE"
        if ae < TRACK_STRAIGHT_TH: return "STRAIGHT"
        if ae < TRACK_CURVE_TH: return "CURVE"
        return "HAIRPIN"
    
    
    def _update_tl(self):
        state = self.tl_ai.get_state()
        if state:
            self.tl_color, self.tl_conf, self.tl_ts = state

    def _tl_active(self):
        now = time.time()
        if not self.tl_color or self.tl_conf < 0.55 or now - self.tl_ts > 0.8:
            return False
        return self.tl_color in ("RED", "YELLOW")

    def _apply_boost(self, speed):
        now = time.time()
        
        if self._sign_down_req:
            self._sign_down_req = False
            print(f"[BOOST] SLOW triggered - canceling boost")
            if self._boost_active:
                self._boost_active = False
                self.scale_speed.set(self._boost_original_slider)
            return int(self.scale_speed.get())
        
        if self._sign_up_req:
            self._sign_up_req = False
            current = int(self.scale_speed.get())
            print(f"[BOOST] UP triggered! current={current}, target={BOOST_TARGET}")
            if current <= 0:
                print(f"[BOOST] SKIPPED - slider is 0, set speed first!")
                return current
            if current >= BOOST_TARGET:
                print(f"[BOOST] SKIPPED - already at max")
                return current
            self._boost_original_slider = current
            self._boost_active = True
            self._boost_start = now
            self._boost_paused = False
            self._boost_pause_total = 0
            self._boost_phase = "RAMP_UP"  
            print(f"[BOOST] ACTIVATED! {current} -> {BOOST_TARGET} (ramp {BOOST_RAMP_TIME}s, hold {BOOST_DURATION}s)")
            return current  
        
        if self._boost_active:
            if self._tl_active():
                if not self._boost_paused:
                    self._boost_paused = True
                    self._boost_pause_start = now
                return int(self.scale_speed.get())
            
            if self._boost_paused:
                self._boost_paused = False
                self._boost_pause_total += now - self._boost_pause_start
            
            elapsed = now - self._boost_start - self._boost_pause_total
            
        
            if self._boost_phase == "RAMP_UP":
                if elapsed < BOOST_RAMP_TIME:
                
                    progress = elapsed / BOOST_RAMP_TIME
                    current_speed = self._boost_original_slider + (BOOST_TARGET - self._boost_original_slider) * progress
                    self.scale_speed.set(int(current_speed))
                    return int(current_speed)
                else:
                
                    self._boost_phase = "HOLD"
                    self._boost_hold_start = now
                    self.scale_speed.set(BOOST_TARGET)
                    print(f"[BOOST] Reached target {BOOST_TARGET}, holding...")
                    return BOOST_TARGET
            
    
            elif self._boost_phase == "HOLD":
                hold_elapsed = now - self._boost_hold_start - self._boost_pause_total
                if hold_elapsed < BOOST_DURATION:
                    return BOOST_TARGET
                else:
                
                    self._boost_phase = "RAMP_DOWN"
                    self._boost_rampdown_start = now
                    print(f"[BOOST] Hold ended, ramping down...")
                    return BOOST_TARGET
            
     
            elif self._boost_phase == "RAMP_DOWN":
                rampdown_elapsed = now - self._boost_rampdown_start
                if rampdown_elapsed < BOOST_RAMP_TIME:
          
                    progress = rampdown_elapsed / BOOST_RAMP_TIME
                    current_speed = BOOST_TARGET - (BOOST_TARGET - self._boost_original_slider) * progress
                    self.scale_speed.set(int(current_speed))
                    return int(current_speed)
                else:
                   
                    self._boost_active = False
                    self.scale_speed.set(self._boost_original_slider)
                    self._sign_last_confirm = None  
                    print(f"[BOOST] ENDED - back to {self._boost_original_slider}")
                    return self._boost_original_slider
        
        return int(self.scale_speed.get())

    def _apply_tl(self, speed):
        now = time.time()
        if not self.tl_color or now - self.tl_ts > 0.8 or self.tl_conf < 0.55:
            return speed
        if self.tl_color == "RED": return 0
        if self.tl_color == "YELLOW": return max(0, speed - 2)
        return speed

    def _update_cam1_window(self):
        if self.sign_ai_enabled:
            confirmed, _, _ = self.sign_ai.get_latest_result()
            if confirmed and self.sign_apply_to_speed:
                nm, conf, bbox = confirmed
                if self._sign_last_confirm != nm:
                    if nm == "up":
                        self._sign_up_req = True
                        print(f"[SIGN] >>> UP TRIGGERED! conf={conf:.2f}")
                    elif nm == "slow":
                        self._sign_down_req = True
                        print(f"[SIGN] >>> SLOW TRIGGERED! conf={conf:.2f}")
                    self._sign_last_confirm = nm
        
        if not self.show_cam1: return
        
        now = time.time()
        if now - self._last_cam1_update < 1.0 / CAM1_UPDATE_HZ:
            return
        self._last_cam1_update = now
        
        try:
            frame = self.tl_ai.get_frame()
            if frame is None: return
            
            if self.sign_ai_enabled:
                disp = self.sign_ai.get_display_frame()
                if disp is None:
                    disp = xrgb_to_bgr(frame)
                    if disp is None: disp = frame
            else:
                disp = xrgb_to_bgr(frame)
                if disp is None: disp = frame
            
            cv2.imshow("CAM1_AI", disp)
            k = cv2.waitKey(1) & 0xFF
            if k in (ord('a'), ord('A')):
                self.sign_ai_enabled = not self.sign_ai_enabled
                print(f"[AI] Sign: {'ON' if self.sign_ai_enabled else 'OFF'}")
            elif k in (ord('t'), ord('T')):
                self.sign_apply_to_speed = not self.sign_apply_to_speed
                print(f"[AI] Apply speed: {'ON' if self.sign_apply_to_speed else 'OFF'}")
            elif k in (ord('p'), ord('P')):
                self._serial_enabled = not self._serial_enabled
                print(f"[Serial] {'ON' if self._serial_enabled else 'OFF'}")
            elif k in (ord('q'), ord('Q')):
                self.show_cam1 = False
                cv2.destroyWindow("CAM1_AI")
        except: pass

    def on_quit(self):
        self.video_running = False
        try:
            if self.cam_started: self.picam2.stop()
        except: pass
        try:
            if self.serial_port:
                self._send_to_arduino(0, 0, 0)
                time.sleep(0.05)
                self.serial_port.close()
        except: pass
        try: self.tl_ai.stop()
        except: pass
        try: self.sign_ai.stop_thread()
        except: pass
        try: cv2.destroyWindow('CAM1_AI')
        except: pass
        self.root.destroy()

if __name__ == "__main__":
    root = tk.Tk()
    app = LineFollowGUI(root)
    root.mainloop()

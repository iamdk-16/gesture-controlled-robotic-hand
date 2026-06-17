# udp_realtime_servos.py
# MediaPipe -> map 5 fingertips -> smoothing -> send UDP "a,b,c,d,e" packets at high rate
# pip install mediapipe opencv-python

import cv2, time, threading, socket
import mediapipe as mp
from math import hypot

ESP32_IP = "192.168.4.1"
ESP32_PORT = 4210
CAM_INDEX = 0

SEND_HZ = 25            # high send rate with UDP
SMOOTH_ALPHA = 0.82     # lower = more responsive, higher = smoother
MAX_STEP = 8            # max degrees change applied per send
MIN_ANGLE = 8
MAX_ANGLE = 172

mp_hands = mp.solutions.hands
mp_draw = mp.solutions.drawing_utils
hands = mp_hands.Hands(min_detection_confidence=0.6, min_tracking_confidence=0.6)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
addr = (ESP32_IP, ESP32_PORT)

cap = cv2.VideoCapture(CAM_INDEX)
if not cap.isOpened():
    raise RuntimeError("Cannot open camera")

TIP_IDS = [4,8,12,16,20]
_filtered = [90.0]*5
_lock = threading.Lock()
_running = True

def hand_size(landmarks, w, h):
    x0,y0 = landmarks[0].x*w, landmarks[0].y*h
    x9,y9 = landmarks[9].x*w, landmarks[9].y*h
    return hypot(x9-x0, y9-y0) + 1e-6

def fingertip_extension(landmarks, tip_id, w, h, hsize):
    xt, yt = landmarks[tip_id].x*w, landmarks[tip_id].y*h
    xw, yw = landmarks[0].x*w, landmarks[0].y*h
    d = hypot(xt-xw, yt-yw)
    ratio = d / hsize
    r = (ratio - 0.25) / (1.6 - 0.25)
    return max(0.0, min(1.0, r))

def ext_to_angle(ext):
    return MIN_ANGLE + ext * (MAX_ANGLE - MIN_ANGLE)

def sender_thread():
    delay = 1.0 / max(1, SEND_HZ)
    while _running:
        time.sleep(delay)
        with _lock:
            tosend = [int(round(x)) for x in _filtered]
        msg = ",".join(str(v) for v in tosend).encode('ascii')
        try:
            sock.sendto(msg, addr)
            # optional: print for debug
            # print("SEND", msg)
        except Exception as e:
            print("UDP send error", e)

t = threading.Thread(target=sender_thread, daemon=True)
t.start()

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            break
        h,w,_ = frame.shape
        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = hands.process(frame_rgb)

        if results.multi_hand_landmarks:
            hand = results.multi_hand_landmarks[0]
            mp_draw.draw_landmarks(frame, hand, mp_hands.HAND_CONNECTIONS)
            hs = hand_size(hand.landmark, w, h)

            new_angles = []
            for tid in TIP_IDS:
                ext = fingertip_extension(hand.landmark, tid, w, h, hs)
                new_angles.append(ext_to_angle(ext))

            # smoothing + max step limiting
            with _lock:
                for i in range(5):
                    prev = _filtered[i]
                    target = new_angles[i]
                    ema = SMOOTH_ALPHA * prev + (1.0 - SMOOTH_ALPHA) * target
                    d = ema - prev
                    if d > MAX_STEP: d = MAX_STEP
                    if d < -MAX_STEP: d = -MAX_STEP
                    _filtered[i] = prev + d

            # overlay
            with _lock:
                for i in range(5):
                    cv2.putText(frame, f"{i}:{int(round(_filtered[i]))}", (8, 24+22*i),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,200), 2)

        cv2.imshow("UDP Hand -> Servos", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

finally:
    _running = False
    t.join(timeout=1.0)
    cap.release()
    cv2.destroyAllWindows()
    hands.close()
    sock.close()

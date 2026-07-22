"""
YOLO Vision Node pentru S&R — CrazySim
Optimizat pentru RTF maxim in Gazebo SITL.

Problema originala: YOLO rula inferenta pe FIECARE cadru → CPU 100% → RTF Gazebo < 0.3.
Solutie: limiteaza activ la TARGET_FPS; inferenta pe fiecare cadru procesat.

Comunicare cu fly_mission.py: scriere fisier FLAG_FILE cand victima e suficient
de aproape (inaltimea bounding box > BBOX_H_TRIGGER pixeli pe rezolutia originala).
"""

import cv2
import numpy as np
import torch
import time
import os
import sys
sys.stderr = open(os.devnull, 'w')
from ultralytics import YOLO
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image

# ── Configurare ───────────────────────────────────────────────────────────────
FLAG_FILE        = "VICTIMA_GASITA.txt"   # semnal IPC catre fly_mission.py
INFERENCE_EVERY  = 5                      # pastrat pentru compatibilitate
INFER_W          = 320                    # latime resize pre-inferenta
INFER_H          = 240                    # inaltime resize pre-inferenta
IMGSZ            = 160                    # rezolutie interna YOLO (multiplu de 32)
CONF_THRESHOLD   = 0.55                   # era 0.45, reducem fals pozitive
BBOX_H_TRIGGER   = 80                     # px — threshold minim pentru a declansa apropierea (din orbita de 6-10m)
TARGET_FPS       = 30                     # FPS tinta — limitam activ la 30 FPS
MODEL_PATH       = "yolov8n.pt"

# ── Buffer imagine de la Gazebo ───────────────────────────────────────────────
_current_img  = None
_img_lock     = __import__('threading').Lock()


def _camera_cb(msg):
    """Callback Gazebo Transport: converteste proto Image in numpy BGR."""
    global _current_img
    try:
        data = np.frombuffer(msg.data, dtype=np.uint8)
        img  = data.reshape((msg.height, msg.width, 3))
        with _img_lock:
            _current_img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    except Exception:
        pass


def main():
    # Curata flag rezidual de la o sesiune anterioara
    if os.path.exists(FLAG_FILE):
        os.remove(FLAG_FILE)

    # Selectare dispozitiv
    is_cuda = torch.cuda.is_available()
    device  = 0 if is_cuda else 'cpu'
    print(f"[YOLO] Initializare model pe {'GPU (CUDA)' if is_cuda else 'CPU'}...")

    model = YOLO(MODEL_PATH)
    # Warm-up: prima inferenta e intotdeauna mai lenta (compilare CUDA kernels)
    model(np.zeros((INFER_H, INFER_W, 3), dtype=np.uint8),
          verbose=False, device=device, imgsz=IMGSZ)
    print(f"[YOLO] Model incalzit. Inferenta @ {INFER_W}x{INFER_H}, imgsz={IMGSZ}, "
          f"target={TARGET_FPS}FPS.")

    # Abonare la camera Gazebo
    node = Node()
    node.subscribe(Image, "camera", _camera_cb)

    print("[YOLO] Astept flux video de la Gazebo...")
    while _current_img is None:
        time.sleep(0.05)
    print("[YOLO] Flux video primit. Pornesc bucla de detectie.")

    last_boxes    = []          # (x1, y1, x2, y2, conf) pe rezolutia originala
    flag_written  = False       # evita scrieri repetate pentru acelasi eveniment

    frame_interval    = 1.0 / TARGET_FPS
    last_process_time = 0.0

    while True:
        # Limitare activa la TARGET_FPS
        now = time.time()
        if now - last_process_time < frame_interval:
            time.sleep(0.005)
            continue
        last_process_time = now

        with _img_lock:
            if _current_img is None:
                time.sleep(0.01)
                continue
            frame = _current_img.copy()

        # ── INFERENTA: pe fiecare cadru procesat (deja la 5 FPS) ─────────────
        small  = cv2.resize(frame, (INFER_W, INFER_H))
        sx     = frame.shape[1] / INFER_W
        sy     = frame.shape[0] / INFER_H

        results = model(
            small,
            stream=True,
            device=device,
            verbose=False,
            conf=CONF_THRESHOLD,
            classes=[0],        # clasa 0 = persoana
            imgsz=IMGSZ,
            half=is_cuda,       # FP16 pe GPU pentru viteza maxima
        )

        new_boxes = []
        for r in results:
            for box in r.boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                x1, x2 = int(x1 * sx), int(x2 * sx)
                y1, y2 = int(y1 * sy), int(y2 * sy)
                new_boxes.append((x1, y1, x2, y2, float(box.conf[0])))
        last_boxes = new_boxes

        # Actualizeaza bbox curent daca exista detectie
        if last_boxes:
            max_h = max(y2 - y1 for x1, y1, x2, y2, conf in last_boxes)
            try:
                with open("YOLO_BBOX.txt", "w") as fb:
                    fb.write(str(max_h))
            except:
                pass

        # Verifica proximitate: victima suficient de mare in cadru
        if not flag_written:
            for x1, y1, x2, y2, conf in last_boxes:
                bbox_h = y2 - y1
                if bbox_h >= BBOX_H_TRIGGER:
                    ts       = int(time.time())
                    img_path = f"victima_detectata_{ts}.jpg"
                    cv2.imwrite(img_path, frame)
                    with open(FLAG_FILE, "w") as f:
                        f.write(f"ts={ts},conf={conf:.3f},h={bbox_h}")
                    # Scrie si dimensiunea bbox pentru apropierea ghidata
                    with open("YOLO_BBOX.txt", "w") as fb:
                        fb.write(str(bbox_h))
                    flag_written = True
                    print(f"\n[YOLO] !!! VICTIMA DETECTATA !!!")
                    print(f"[YOLO] conf={conf:.2f}, H_bbox={bbox_h}px, poza={img_path}")
                    break
        else:
            # Reseteaza flag_written cand fly_mission.py a consumat fisierul
            if not os.path.exists(FLAG_FILE):
                flag_written = False

        # ── DISPLAY: doar la fiecare al 3-lea cadru procesat pentru RTF mai bun
        display_count = getattr(main, '_display_count', 0) + 1
        main._display_count = display_count

        if display_count % 3 == 0:
            display = frame.copy()
            for x1, y1, x2, y2, conf in last_boxes:
                bbox_h = y2 - y1
                color = (0, 255, 0) if bbox_h < BBOX_H_TRIGGER else (0, 0, 255)
                cv2.rectangle(display, (x1, y1), (x2, y2), color, 2)
                label = f"VICTIMA {conf:.2f} | H:{bbox_h}px"
                cv2.putText(display, label, (x1, max(y1-8, 12)),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
            flag_state = "ACTIV" if os.path.exists(FLAG_FILE) else "astept"
            hud = f"FPS:{TARGET_FPS}  flag:{flag_state}"
            cv2.putText(display, hud, (8, 22),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
            cv2.imshow("YOLO S&R Node", display)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    cv2.destroyAllWindows()


def check_victim_detected():
    """Verifica daca YOLO a detectat o victima. Consuma flag-ul dupa citire."""
    if os.path.exists(FLAG_FILE):
        try:
            content = open(FLAG_FILE).read()
            os.remove(FLAG_FILE)
            return True, content
        except:
            return False, ""
    return False, ""

def reset_detection():
    """Reseteaza flag-ul de detectie pentru urmatoarea victima."""
    if os.path.exists(FLAG_FILE):
        os.remove(FLAG_FILE)


if __name__ == "__main__":
    main()

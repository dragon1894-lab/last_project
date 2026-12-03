# cam_find.py — 연결된 카메라를 전부 열어서 화면에 번호를 띄움 (상단 / 왼쪽 / 오른쪽 측면이 몇 번인지 찾기)
# 실행: py cam_find.py            (MSMF = yolo_bridge 기본, 11-25 저녁: 상단 1 · 측면 2·3 — USB 다시 꽂으면 바뀔 수 있음)
#       py cam_find.py dshow      (팀 수집 프로그램 방식 — 번호가 다를 수 있음)
# 끝내기: 아무 카메라 창 클릭 후 q
import sys
import time

import cv2

import cam_setup

backend = sys.argv[1] if len(sys.argv) > 1 else "msmf"
caps = {}
for i in range(6):                                   # 0 ~ 5번까지 확인
    cap = cam_setup.open_camera(i, f"cam{i}", backend)
    if cap is not None and any(cap.read()[0] for _ in range(10)):
        caps[i] = cap
        print(f"카메라 {i}번: 있음")
        time.sleep(0.4)
    elif cap is not None:
        cap.release()
print(f"[{backend}] 찾은 카메라:", list(caps) or "없음", " — 창마다 번호가 크게 써 있어요 (q = 끝)")

while caps:
    for i, cap in caps.items():
        ok, frame = cap.read()
        if not ok:
            continue
        cv2.putText(frame, f"CAM {i}", (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 2.5, (0, 255, 255), 5)
        cv2.imshow(f"camera {i}", frame)
    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

for cap in caps.values():
    cap.release()
cv2.destroyAllWindows()

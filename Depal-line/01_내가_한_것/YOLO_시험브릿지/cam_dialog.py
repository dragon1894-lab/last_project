# cam_dialog.py — 카메라 한 대를 열고 Windows 설정창을 띄움 (낮은 빛 보상 끄기 · 자동 체크 확인용)
# 실행: py cam_dialog.py 1      (1 = 카메라 번호, 상단 1 / 오른쪽 2 / 왼쪽 3)
# 설정창에서 바꾸고 "확인" → 화면 창 클릭 후 q 로 끝내기. 카메라가 값을 기억함
import sys

import cv2

idx = int(sys.argv[1]) if len(sys.argv) > 1 else 1
cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
if not cap.isOpened():
    raise SystemExit(f"{idx}번 카메라가 안 열려요 → 브리지·cam_find 가 켜져 있으면 끄고 다시")
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
for _ in range(5):
    cap.read()
print(f"{idx}번 카메라 설정창 여는 중... (안 뜨면 화면 창 클릭 후 d)")
cap.set(cv2.CAP_PROP_SETTINGS, 1)
while True:
    ok, f = cap.read()
    if ok:
        cv2.putText(f, f"CAM {idx}  (d = settings, q = quit)", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.imshow(f"camera {idx}", f)
    k = cv2.waitKey(1) & 0xFF
    if k == ord("q"):
        break
    if k == ord("d"):
        cap.set(cv2.CAP_PROP_SETTINGS, 1)
cap.release()
cv2.destroyAllWindows()

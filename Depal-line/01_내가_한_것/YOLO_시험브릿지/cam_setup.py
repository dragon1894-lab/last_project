# cam_setup.py — 카메라 열기 + 학습 때와 같은 설정 넣기 (yolo_bridge.py · cam_find.py 가 같이 씀)
#
# v2 (11-25): 팀 sc200_fixed_settings.py 의 설정값(PRESETS top/left/right) 그대로
#   이 PC 는 DSHOW 로 3대를 동시에 열면 첫 대만 화면이 나옴 → MSMF 로 화면을 받는데, MSMF 는 설정을 못 넣음
#   → 시작할 때 한 대씩 DSHOW 로 열어 설정 넣고 닫음 (카메라가 값을 기억함, 11-25 테스트로 확인) → 그다음 MSMF 로 화면
#   ※ "낮은 빛 보상(끔)"·PowerLine 은 코드로 못 바꿈 → 처음 한 번 설정창에서 직접
import time

import cv2

FRAME_W, FRAME_H = 640, 480

_COMMON = {
    "brightness": 0, "contrast": 32, "hue": 0, "saturation": 50,
    "sharpness": 10, "gamma": 110, "backlight": 0, "exposure": -7,
}
PRESETS = {
    "top":   _COMMON | {"wb_temperature": 6500, "gain": 40, "focus": 278},   # 상단
    "left":  _COMMON | {"wb_temperature": 4000, "gain": 50, "focus": 450},   # 왼쪽 측면
    "right": _COMMON | {"wb_temperature": 4000, "gain": 50, "focus": 465},   # 오른쪽 측면
}
PROP_IDS = {
    "brightness": cv2.CAP_PROP_BRIGHTNESS, "contrast": cv2.CAP_PROP_CONTRAST, "hue": cv2.CAP_PROP_HUE,
    "saturation": cv2.CAP_PROP_SATURATION, "sharpness": cv2.CAP_PROP_SHARPNESS, "gamma": cv2.CAP_PROP_GAMMA,
    "wb_temperature": cv2.CAP_PROP_WB_TEMPERATURE, "backlight": cv2.CAP_PROP_BACKLIGHT,
    "gain": cv2.CAP_PROP_GAIN, "focus": cv2.CAP_PROP_FOCUS, "exposure": cv2.CAP_PROP_EXPOSURE,
}
LABELS_KO = {
    "brightness": "밝기", "contrast": "대비", "hue": "색상", "saturation": "채도", "sharpness": "선명도",
    "gamma": "감마", "wb_temperature": "화이트밸런스", "backlight": "후광보정", "gain": "게인",
    "focus": "포커스", "exposure": "노출",
}


def _setup_cap(cap):
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # 먼저 MJPG (USB 대역 절약 → 여러 대 동시에)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
    cap.set(cv2.CAP_PROP_FPS, 30)
    for _ in range(3):
        cap.read()


def open_camera(index, name, backend="msmf"):
    api = cv2.CAP_DSHOW if backend == "dshow" else cv2.CAP_MSMF
    cap = cv2.VideoCapture(index, api)
    if not cap.isOpened():
        print(f"[경고] {name} ({index}번) {backend} 로 안 열림 → 다른 방식으로 다시")
        cap = cv2.VideoCapture(index, cv2.CAP_MSMF if backend == "dshow" else cv2.CAP_DSHOW)
    if not cap.isOpened():
        return None
    _setup_cap(cap)
    return cap


def apply_preset(cap, preset):
    """자동 끄기 → 값 넣기 → 읽어서 틀린 항목 목록 반환"""
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
    cap.set(cv2.CAP_PROP_AUTO_WB, 0)
    for k, v in preset.items():
        cap.set(PROP_IDS[k], float(v))
    for _ in range(5):
        cap.read()
    time.sleep(0.2)
    return [f"{LABELS_KO[k]} {preset[k]:g}→{cap.get(PROP_IDS[k]):g}"
            for k in preset if abs(cap.get(PROP_IDS[k]) - float(preset[k])) >= 1.0]


def preapply(index, name, role):
    """DSHOW 로 혼자 열어 설정 넣고 닫기 (카메라가 값을 기억 → MSMF 로 열어도 그대로)"""
    cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        print(f"[설정] {name} ({index}번): DSHOW 로 안 열려서 설정 못 넣음 (화면은 MSMF 로 계속)")
        return
    _setup_cap(cap)
    p = PRESETS[role]
    wrong = apply_preset(cap, p)
    cap.release()
    time.sleep(0.3)
    if wrong:
        print(f"[설정] {name} ({index}번) {role}: ⚠ 안 들어간 값 → " + ", ".join(wrong))
    else:
        print(f"[설정] {name} ({index}번) {role}: 적용 OK (게인 {p['gain']}, 노출 {p['exposure']}, "
              f"화이트밸런스 {p['wb_temperature']}, 포커스 {p['focus']})")


def open_settings_dialog(cap, name):
    """드라이버 설정창 (낮은 빛 보상 등). MSMF 로 연 카메라는 안 뜰 수 있음"""
    print(f"[{name}] 설정창 열기 → 낮은 빛 보상 체크 해제, 자동 체크 꺼졌는지 확인")
    cap.set(cv2.CAP_PROP_SETTINGS, 1)


def normalize(frame):
    """848x480 같은 다른 비율도 가운데 기준 4:3(640x480)으로 (수집 프로그램과 같게)"""
    if frame is None:
        return None
    h, w = frame.shape[:2]
    if (w, h) == (FRAME_W, FRAME_H):
        return frame
    target = FRAME_W / FRAME_H
    cur = w / max(h, 1)
    if cur > target + 0.02:
        nw = int(h * target); x0 = (w - nw) // 2; frame = frame[:, x0:x0 + nw]
    elif cur < target - 0.02:
        nh = int(w / target); y0 = (h - nh) // 2; frame = frame[y0:y0 + nh, :]
    return cv2.resize(frame, (FRAME_W, FRAME_H), interpolation=cv2.INTER_AREA)


def open_all(roles, backend="msmf"):
    """roles = [(이름, 번호, 'top'|'left'|'right', 좌우반전?), ...] → [(이름, 번호, cap, role, flip)]
    1) 한 대씩 DSHOW 로 설정 넣기  2) 화면은 backend(기본 MSMF)로 열기"""
    for name, idx, role, _ in roles:
        preapply(idx, name, role)
    out = []
    for name, idx, role, flip in roles:
        cap = open_camera(idx, name, backend)
        if cap is None:
            raise SystemExit(f"[오류] {name} 카메라 {idx}번을 못 열었어요 → cam_find.py 로 번호 확인")
        out.append((name, idx, cap, role, flip))
        time.sleep(0.4)                                # 수집 프로그램처럼 한 대씩 쉬면서
    return out


def read(cap, flip):
    ok, f = cap.read()
    if not ok:
        return None
    f = normalize(f)
    return cv2.flip(f, 1) if flip else f

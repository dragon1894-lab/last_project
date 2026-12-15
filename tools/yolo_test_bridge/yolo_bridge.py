# yolo_bridge.py v5 — 상단 + 측면 2대 YOLO → Mega(측정 스테이션) 로 yok / yng / yre 보내기
#   ※ 하드웨어 시험용. 정식 라인은 Depal-line\yolo\yolo_vision.py (서버·MQTT 경유)
#
# v6 : 팀 카메라 설정값(top/left/right) 적용 — 시작할 때 한 대씩 DSHOW 로 넣고 MSMF 로 화면 / 상단 1번, 측면 L 3번, R 2번
# v5 : 카메라 3대가 "각자" 건전지를 처음 볼 때부터 판단 → 자기 화면에서 빠져나가면 그 카메라 판단 끝
#      → 3대 다 끝나면 종합해서 한 번 보냄 (그 전에는 Mega 속도도 안 바뀜)
#      측면에서 흠이 한 장이라도 보이면 외관불량 / 흠 없고 상단이 거꾸로면 재분류 / 나머지 정상
# v3 : 학습 때와 같은 카메라 설정(cam_setup.py), 왼쪽 측면 좌우 반전, t/l/k 설정창
#
# 모델 2개
#   상단 top_best.pt : 0 minus_up (−극이 위 = 정상 방향)   1 plus_up (+극이 위 = 거꾸로)
#   측면 best.pt     : 0 object(건전지)  1 scratch  2 damage  3 corrosion
#
# 실행 (PowerShell, python 대신 py):
#   py yolo_bridge.py                     ← 상단 3번, 왼쪽 1번, 오른쪽 2번, COM7
#   py yolo_bridge.py --def-conf 0.3      ← 흠 기준 확신도 낮추기
#   py yolo_bridge.py --no-serial         ← Mega 없이 카메라·판정만 시험
#   카메라 창에서: q 종료 / t·l·k 상단·왼쪽·오른쪽 설정창 (dshow 일 때만)
#   이 창에 글자 치고 Enter → 그대로 Mega 로 (p, x, i, a ...)

import argparse
import os
import sys
import threading
import time

import cv2
import serial
from ultralytics import YOLO

import cam_setup

# 12-02: 줄마다 시각 붙이기 (YOLO 판정 → 측정헤드 도착 시간 재기)
import builtins
import datetime
_print = builtins.print
def print(*a, **k):
    _print(datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3], *a, **k)

verdict_at = None                              # 마지막으로 yok/yng/yre 보낸 시각

HERE = os.path.dirname(os.path.abspath(__file__))
SIDE_IGNORE = {"object"}                       # 측면 모델의 건전지 몸통 클래스 (흠 아님)

ap = argparse.ArgumentParser()
ap.add_argument("--top-model", default=os.path.join(HERE, "top_best.pt"))
ap.add_argument("--side-model", default=os.path.join(HERE, "best.pt"))
ap.add_argument("--top-cam", type=int, default=1, help="상단 카메라 번호 (-1 = 안 씀)  11-25 저녁 사진으로 확인: 1번 (번호는 USB 다시 꽂으면 바뀔 수 있음 → cam_find.py)")
ap.add_argument("--side-l", type=int, default=3, help="왼쪽(L) 측면 카메라 번호 (-1 = 안 씀, 화면 좌우 반전)")
ap.add_argument("--side-r", type=int, default=2, help="오른쪽(R) 측면 카메라 번호 (-1 = 안 씀)")
ap.add_argument("--backend", choices=["dshow", "msmf"], default="msmf",
                help="카메라 여는 방식 (설정창 t·l·k 는 dshow 일 때만 뜸)")
ap.add_argument("--port", default="COM7")
ap.add_argument("--baud", type=int, default=115200)
ap.add_argument("--conf", type=float, default=0.5, help="건전지·극 방향으로 볼 최소 확신도")
ap.add_argument("--def-conf", type=float, default=0.5, help="흠으로 볼 최소 확신도")
ap.add_argument("--def-frames", type=int, default=1, help="측면에서 흠이 이만큼(장) 보이면 외관불량 (1 = 한 장이라도)")
ap.add_argument("--arrive", type=int, default=2, help="그 카메라에서 건전지가 이만큼 연속 보이면 그 카메라 판단 시작")
ap.add_argument("--leave", type=int, default=5, help="그 카메라에서 건전지가 이만큼 연속 안 보이면 그 카메라 판단 끝")
ap.add_argument("--cam-max", type=int, default=60, help="한 카메라가 한 퍽을 최대 이만큼(장) 보면 판단 끝")
ap.add_argument("--timeout", type=float, default=8.0, help="첫 카메라가 본 뒤 이 초가 지나면 끝난 카메라만으로 종합")
ap.add_argument("--plus-ratio", type=float, default=0.5, help="상단에서 극이 보인 장 중 plus_up 비율이 이 이상이면 거꾸로")
ap.add_argument("--show-conf", type=float, default=0.15, help="이 확신도 이상이면 화면에 박스 표시 (진단용)")
ap.add_argument("--no-serial", action="store_true", help="Mega 없이 카메라·판정만 시험")
args = ap.parse_args()

# ───────── Mega 시리얼 ─────────
ser = None
if not args.no_serial:
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.1)
    except serial.SerialException as e:
        sys.exit(f"[오류] {args.port} 를 못 열었어요 → Arduino IDE 시리얼 모니터를 닫았는지, 포트 번호가 맞는지 확인: {e}")
    print(f"[연결] {args.port} — Mega 가 리셋돼서 2초 기다림")
    time.sleep(2.5)

def send(cmd):
    global verdict_at
    if cmd in ("yok", "yng", "yre"):
        verdict_at = time.time()
    print(f"[PC → Mega] {cmd}")
    if ser:
        ser.write((cmd + "\n").encode())

def mega_reader():
    global verdict_at
    buf = b""
    while ser:
        try:
            data = ser.read(256)
        except serial.SerialException:
            print("[오류] 시리얼 끊김"); return
        if not data:
            continue
        buf += data
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = line.decode("utf-8", "replace").rstrip()
            print("[Mega] " + text)
            if verdict_at and text.startswith("--- 퍽 #") and ("도착" in text or "통과" in text):
                print(f"[시간] YOLO 판정 → 측정헤드 {time.time() - verdict_at:.2f}초")
                verdict_at = None

def keyboard():
    for line in sys.stdin:
        line = line.strip()
        if line in ("P", "X", "I"):          # Caps Lock 으로 대문자가 들어가도 됨 (L·LL 진단 명령은 대문자 그대로)
            line = line.lower()
        if line:
            send(line)

if ser:
    threading.Thread(target=mega_reader, daemon=True).start()
threading.Thread(target=keyboard, daemon=True).start()

# ───────── 카메라 + 모델 ─────────
roles = []
if args.top_cam >= 0:
    roles.append(("top", args.top_cam, "top", False))
if args.side_l >= 0:
    roles.append(("sideL", args.side_l, "left", True))     # 수집 프로그램이 L 을 좌우 반전해서 학습함
if args.side_r >= 0:
    roles.append(("sideR", args.side_r, "right", False))
if not roles:
    sys.exit("[오류] 카메라가 하나도 없어요")

top_model = YOLO(args.top_model) if args.top_cam >= 0 else None
side_model = YOLO(args.side_model) if (args.side_l >= 0 or args.side_r >= 0) else None
if top_model:
    print("[모델] 상단:", top_model.names)
if side_model:
    print("[모델] 측면:", side_model.names)

opened = cam_setup.open_all(roles, args.backend)
cams = [(name, idx, cap, top_model if role == "top" else side_model, flip) for name, idx, cap, role, flip in opened]
dialog_keys = {ord("t"): "top", ord("l"): "sideL", ord("k"): "sideR"}
print(f"[카메라] " + ", ".join(f"{n}={i}번" for n, i, _, _, _ in cams)
      + "  — 퍽 기다리는 중 (q 종료 / t·l·k 설정창)")


def look(name, frame, model):
    """한 장 검사 → dict(seen 건전지 보임, defect 흠, plus/minus 극, dconf 최고 흠 확신도), 그린 화면"""
    r = model(frame, conf=args.show_conf, verbose=False)[0]
    out = {"seen": False, "defect": False, "plus": False, "minus": False, "dconf": 0.0, "dname": ""}
    for cls, conf in zip(r.boxes.cls.tolist(), r.boxes.conf.tolist()):
        n = model.names[int(cls)]
        if name == "top":
            if conf >= args.conf and n in ("minus_up", "plus_up"):
                out["seen"] = True
                out["plus" if n == "plus_up" else "minus"] = True
        else:
            if n in SIDE_IGNORE:
                if conf >= args.conf:
                    out["seen"] = True
            else:
                if conf > out["dconf"]:
                    out["dconf"], out["dname"] = conf, n
                if conf >= args.def_conf:
                    out["seen"] = out["defect"] = True
    return out, r.plot()


def new_cam_state():
    # phase: wait(아직 못 봄) → look(보는 중) → done(판단 끝)
    return {"phase": "wait", "run": 0, "miss": 0, "n": 0, "seen": 0,
            "defect": 0, "dmax": 0.0, "dname": "", "plus": 0, "minus": 0}

puck = 0
puck_t0 = None                                   # 첫 카메라가 판단을 시작한 시각
cs = {name: new_cam_state() for name, *_ in cams}
waiting_clear = False                            # 판정 보낸 뒤, 모든 카메라에서 건전지가 빠질 때까지

def cam_summary(name, s):
    if s["phase"] == "wait":
        return f"{name}: 못 봄"
    if name == "top":
        pol = "거꾸로" if (s["plus"] + s["minus"]) and s["plus"] >= (s["plus"] + s["minus"]) * args.plus_ratio else \
              ("정상 방향" if s["minus"] else "극 모름")
        return f"{name}: {pol} (+{s['plus']} / −{s['minus']}, {s['n']}장)"
    d = f"흠 {s['defect']}장" + (f" 최고 {s['dmax']:.2f} {s['dname']}" if s["dmax"] else "")
    return f"{name}: {d} ({s['n']}장)"

def finalize(reason):
    global puck_t0, waiting_clear
    side_names = [n for n in cs if n != "top"]
    side_defect = any(cs[n]["defect"] >= args.def_frames for n in side_names)
    top = cs.get("top")
    top_rev = bool(top and (top["plus"] + top["minus"]) and top["plus"] >= (top["plus"] + top["minus"]) * args.plus_ratio)
    side_seen = any(cs[n]["phase"] != "wait" for n in side_names) if side_names else True
    if top is not None and top["phase"] == "wait":
        # 12-01: 상단이 한 번도 못 본 건 진짜 퍽이 아님 (측정 끝나고 지나가는 퍽·로봇팔 등을 측면 하나만 봄)
        #   → 판정 안 보냄 (전에는 yok 를 보내서 로봇팔2 쪽으로 가던 퍽까지 갑자기 빨라졌음)
        print(f"[YOLO] 퍽 #{puck}: 상단이 못 봄 → 진짜 퍽 아님, 판정 안 보냄   [{reason}]")
        for n in cs:
            print("        " + cam_summary(n, cs[n]))
        puck_t0 = None
        waiting_clear = True
        return
    if side_defect:
        verdict, cmd = "외관불량 (측면 흠)", "yng"
    elif top_rev:
        verdict, cmd = "재분류 (거꾸로 — 상단 plus_up)", "yre"
    elif not side_seen:
        verdict, cmd = "재분류 (측면에서 건전지를 못 봄)", "yre"
    else:
        verdict, cmd = "정상", "yok"
    print(f"[YOLO] 퍽 #{puck}: {verdict}   [{reason}]")
    for n in cs:
        print("        " + cam_summary(n, cs[n]))
    send(cmd)
    puck_t0 = None
    waiting_clear = True


while True:
    frame_res = {}
    for name, idx, cap, model, flip in cams:
        frame = cam_setup.read(cap, flip)
        if frame is None:
            continue
        res, img = look(name, frame, model)
        frame_res[name] = res
        s = cs[name]
        cv2.putText(img, f"{name} [{s['phase']}]", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        cv2.imshow(f"YOLO {name} (cam {idx})", img)

    if waiting_clear:
        # 판정 보낸 퍽이 모든 카메라에서 빠질 때까지 기다림 (같은 퍽 두 번 판정 방지)
        for name, res in frame_res.items():
            s = cs[name]
            s["miss"] = s["miss"] + 1 if not res["seen"] else 0
        if all(cs[n]["miss"] >= args.leave for n in cs):
            cs = {name: new_cam_state() for name, *_ in cams}
            waiting_clear = False
            print("[YOLO] 퍽 지나감 → 다음 퍽 기다리는 중")
    else:
        for name, res in frame_res.items():
            s = cs[name]
            if s["phase"] == "wait":
                s["run"] = s["run"] + 1 if res["seen"] else 0
                if s["run"] >= args.arrive:
                    s["phase"] = "look"
                    if puck_t0 is None:
                        puck += 1
                        puck_t0 = time.time()
                        print(f"[YOLO] 퍽 #{puck} 들어옴 ({name} 이 먼저 봄)")
                    print(f"[YOLO]   {name} 판단 시작")
            if s["phase"] == "look":
                s["n"] += 1
                s["seen"] += res["seen"]
                if res["defect"]:
                    if s["defect"] == 0:
                        print(f"[YOLO]   {name} 흠 발견 ({res['dname']} {res['dconf']:.2f}, {s['n']}번째 장)")
                    s["defect"] += 1
                if res["dconf"] > s["dmax"]:
                    s["dmax"], s["dname"] = res["dconf"], res["dname"]
                if name == "top":
                    s["plus"] += res["plus"] and not res["minus"]
                    s["minus"] += res["minus"] and not res["plus"]
                s["miss"] = s["miss"] + 1 if not res["seen"] else 0
                if s["miss"] >= args.leave or s["n"] >= args.cam_max:
                    s["phase"] = "done"
                    print(f"[YOLO]   {name} 판단 끝 — " + cam_summary(name, s))

        if puck_t0 is not None:
            # 측면에서 흠이 이미 기준만큼 보였으면 기다릴 필요 없이 바로 외관불량
            side_hit = any(cs[n]["defect"] >= args.def_frames for n in cs if n != "top")
            all_done = all(cs[n]["phase"] == "done" for n in cs)
            timed_out = time.time() - puck_t0 > args.timeout
            if side_hit:
                finalize("측면 흠 발견 → 바로 판정")
            elif all_done:
                finalize("카메라 3대 판단 끝")
            elif timed_out:
                finalize(f"{args.timeout:.0f}초 지남 → 끝난 카메라만으로")

    key = cv2.waitKey(1) & 0xFF
    if key == ord("q"):
        break
    if key in dialog_keys:
        for name, idx, cap, _, _ in cams:
            if name == dialog_keys[key]:
                cam_setup.open_settings_dialog(cap, name)

for _, _, cap, _, _ in cams:
    cap.release()
cv2.destroyAllWindows()
if ser:
    ser.close()

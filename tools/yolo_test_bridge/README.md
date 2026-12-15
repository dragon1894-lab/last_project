# 📷 YOLO 시험 연결 프로그램 (Python)

서버 없이 **카메라 3대 → YOLO 판정 → Mega**로 라인을 돌려 보는 하드웨어 시험용 프로그램입니다.
정식 라인에서는 팀원이 만든 서버의 YOLO 프로그램이 MQTT로 판정을 보내고, Mega는 누가 보내든 `yok` / `yng` / `yre`만 받으면 됩니다.

| 파일 | 하는 일 |
|------|---------|
| `yolo_bridge.py` | 상단 1대 + 측면 2대 판정을 모아 Mega에 `yok`(정상) / `yng`(외관불량) / `yre`(재분류) 전송, 판정 → 측정 자리 도착 시간 표시 |
| `cam_setup.py` | 카메라마다 팀 학습 때와 같은 설정값(밝기·노출·화이트밸런스·초점) 넣기 |
| `cam_dialog.py` | 카메라 한 대의 Windows 설정창 열기 (코드로 못 바꾸는 값 확인용) |
| `cam_find.py` | 연결된 카메라를 모두 열어 번호 확인 (USB를 다시 꽂으면 번호가 바뀜) |

```powershell
pip install ultralytics opencv-python pyserial
py yolo_bridge.py --def-conf 0.45 --def-frames 2 --top-cam 0 --side-l 3 --side-r 2 --timeout 15
```

> YOLO 모델 파일(`top_best.pt`, `best.pt`)과 카메라 설정값은 **팀원이 만든 것**이라 이 저장소에 넣지 않았습니다.

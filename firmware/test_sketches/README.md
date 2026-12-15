# 🧪 시험 스케치

장치를 하나씩 따로 확인할 때 쓴 Arduino 스케치입니다. 라인에서 쓰는 최종 프로그램은 [`../station_conveyor_v2_21`](../station_conveyor_v2_21/station_conveyor_v2_21.ino)입니다.

| 폴더 | 확인하는 것 |
|------|------------|
| `i2c_check/` | I2C 장치 찾기 — ADS1115(0x48), INA219(0x40)가 보이는지 |
| `ads_check/` | ADS1115만 따로, 전압을 제대로 읽는지 (건전지를 대면 A0−A1이 1.5 V 근처) |
| `전압측정_테스트/` | 전압 측정 회로 단독 시험 (AA 홀더 + ADS1115 + IRLZ44N + 3.3 Ω 부하, 초기 시험대) |
| `gate_servo/` | 재분류 게이트 서보(D7)만 각도 조절 |
| `belt_light_test/` | 컨베이어(TB6600) + LED 조명만, 속도·밝기 조절 |
| `servo_center90/` | 로봇팔 2 서보 4개 + 전자석 + 도착 적외선 센서 단독 시험 (통합 전) |
| `arm2_conveyor_v8_hagyun/` | `arm2_conveyor_v8` 통합 스케치에 실측 핀 · 값을 넣은 시험본 (v2.16 통합 전) |

모두 시리얼 115200 bps입니다.

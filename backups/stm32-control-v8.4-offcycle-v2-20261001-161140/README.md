# IMU 기반 액티브 서스펜션 유모차

차체와 좌석의 진동을 각각 측정하고, STM32 기반 실시간 제어와 Arduino 기반 무선 텔레메트리를 결합해 승차 진동 저감과 자세 안정화를 검증하는 캡스톤 프로젝트입니다.

> 문서 기준일: 2026-10-01  
> 현재 저장된 소스와 KiCad 파일을 최우선 기준으로 작성했습니다. 측정하지 않은 진동 저감 성능은 기재하지 않습니다.

![KiCad 전체 계층 회로도](docs/images/kicad/png/Capstone_Schematic.png)

## 시스템 구성

```mermaid
flowchart LR
    CH["차체 GY-521 / MPU6050"] --> STM["STM32F405RGT6\n실시간 제어"]
    ENC["AB 엔코더 ×4"] --> STM
    STM --> DRV["BTS7960 ×4"]
    DRV --> MOT["24 V DC 기어모터 ×4"]
    SEAT["좌석 GY-521 / MPU6050"] --> UNO["Arduino UNO R4 WiFi\n계측·통신 게이트웨이"]
    STM <-->|"UART 115200 bps + CRC16"| UNO
    UNO <-->|"Wi-Fi WebSocket"| PC["FastAPI + SQLite + Web UI"]
```

| 구분 | 현재 구현 |
|---|---|
| 메인 제어기 | STM32F405RGT6 Black Board |
| 통신·좌석 계측 | Arduino UNO R4 WiFi |
| IMU | 차체·좌석 GY-521/MPU6050, ±4 g·±500 dps, 100 Hz 목표. 좌석 패킷 최근 실측 약 5 Hz |
| 액추에이터 | CHP-42GP-775ABHL 24 V DC 기어모터, 감속비 67:1, 4개 |
| 엔코더 | AB Hall ×4, x4 복호화. i67 확정, 15/17 PPR 확인 중. raw count/cps 우선 사용 |
| 모터 드라이버 | BTS7960 4개, RPWM/LPWM 20 kHz, 채널별 EN |
| MCU 통신 | 양방향 UART 115200 bps, 고정 길이 프레임, CRC16-CCITT |
| 모니터링 | FastAPI, SQLite, WebSocket, React 기반 로컬 대시보드 |

## 현재 펌웨어 상태

현재 소스는 **v8.4 차체 PD + OFFCYCLE v2 반복 벤치 모드**입니다. `COMMISSIONING_MODE=1`, `IMU_PD_SHADOW_MODE=1`, `BODY_WEB_PD_MODE=1`, `BODY_AUTO_START=0`, `MOTOR_OFF_CYCLE_MODE=1`이며 TTL 구동 시험은 기본 비활성입니다. 부팅 후 차체 IMU를 5초 정지 보정하고, 기본 heartbeat만으로는 출력하지 않습니다. **이제 명시적 웹 OFF는 모터 왕복 반복을 시작합니다. 웹의 `정지 / OFF`도 같은 명령이므로 정지 버튼으로 쓸 수 없습니다.** ACTIVE ON은 반복을 중단하고 기존 차체 PD로 넘어갑니다. 차체 PD와 좌석 보고/heave OFF/엔코더 위치·속도 제어 미사용은 유지합니다.

OFF 반복은 **FL→FR→RL→RR 순서**, 각 모터 **반시계 +40%·200 ms → 전 출력 OFF 5초 → 시계 −40%·200 ms → 전 출력 OFF 5초**이며 RR 다음은 다시 FL입니다. 최초 선택 후에도 5초 대기합니다. 반시계/시계 부호는 기존 양(+) 출력 네 모터가 반시계였다는 사용자 관찰과 현 PWM sign을 기준으로 합니다. 각 출력은 별도 IRQ deadline을 가지며 한 번에 **1개**만 구동합니다. 5초는 명령/구동 시작 시각이 아니라 실제 출력 종료 뒤부터 셉니다. **같은 시간 왕복해도 원위치 복귀·끝단 여유를 보장하지 않습니다.** 무부하·사람이 구동 범위 밖인 조건에서 계속 감시하며 시험합니다.

OFFCYCLE v2는 **UART 명령 나이가 500 ms를 넘으면 PWM을 끄고 일시 대기**합니다. 명시적 OFF가 1초 이상 연속 신선하고 실제 출력 종료 뒤 5초가 지났을 때만 이어갑니다. 중단된 방향은 200 ms 전체가 아니라 **남은 요청 시간만** 구동합니다. 차체 IMU/foreground 지연, blocking fault, 보정 epoch/각도/rate 보호, 명령 override 소실·구형 metadata·Arduino reboot 및 TTL `diag stop`은 여전히 종료를 유지하며 자동 복구하지 않습니다. 현 Arduino는 웹 연결 단절 때도 OFF 값을 계속 보내므로 **웹 연결 끊김/브라우저 종료는 정지 수단이 아닙니다**. 실제 종료는 **배터리 분리 또는 TTL `diag stop`**으로 합니다. STM32 단독 reset 후 남아 있는 명시적 OFF의 자동 재기동을 막기 위해 부팅 뒤 `override=0` 기본 프레임을 먼저 보고 이후 명시적 OFF를 받아야 합니다. 사용자가 확인한 단일 배터리 전원을 끊어 두 MCU를 함께 재시작한 뒤 웹 OFF를 선택합니다. 별도 STOP 명령/UI는 추가하지 않았습니다.

현재 운용 소스 **v8.4**는 Kp=3.0/Kd=0.15, gyro 필터 80 ms, 요구 상한 8°/s입니다. 롤·피치 중 어느 축이든 오차 **0.4° 이상이 250 ms 지속**되거나 원시/필터 각속도 모두 8°/s 이상이 50 ms 지속될 때 시작 조건을 충족하고, 두 축 모두 **0.15°/2°/s** 이내면 정지합니다. 필요한 경우 대각선 한 페어 최대 2개에 **±40%·150~180 ms**를 요청하고 실제 종료 후 최소 **1,500 ms** 쉽니다. quiet/OFF/방향 변경/고장에는 조기 종료하며 요청 시간은 강제 ON/회전량 보증이 아닙니다. 반복 요청은 deadline을 늘리지 않습니다. **10초 최대 2회·예약 ON 360 ms**이며 OFF/ON·quiet로 예산을 초기화하거나 조기 종료분을 환급하지 않습니다. `BODY_ERROR_GROWING`은 구동 전보다 각도 오차 norm이 0.5° 초과 증가한 상태가 250 ms 연속일 때 정지하며 확인 중에는 추가 출력이 없습니다. 각속도는 이 악화 판정에서 제외하지만 PD의 D항과 두 펄스 무응답 지표에는 유지합니다. 무응답/사건 횟수 보호와 차체/foreground 30 ms, 명령 500 ms, 8°/60°/s, IWDG는 그대로입니다. **최종 운용 소스 작성은 전류·끝단·위치·승차 안전 인증이나 실기 튜닝 완료를 의미하지 않습니다.**

업로드 절차는 [STM32 제어 절차](docs/STM32_COMMISSIONING.md)에 정리했습니다. OFFCYCLE 추가는 STM32 소스·검사·문서만 변경했으며 **Arduino·Backend·frontend·UART/JSON schema는 변경하지 않았습니다**. STM32는 사용자가 배터리 분리 상태에서 CubeIDE Refresh → 빌드/업로드합니다. 전원 연결 후 **중립 자세에서 5초 정지 보정 → 웹 `정지 / OFF` 선택**으로 반복하며 ON은 누르지 않습니다. 기존 PD를 사용할 경우 OFF 다음 5초 대기 중 ON을 선택할 수 있습니다. PD 활성은 `state=3,mode=2`, OFF 벤치는 `state=3,mode=0`으로 구분하며 대기 중 실제 PWM은 0입니다. 물리 비상정지·끝단·실제 전압/전류 감시는 없고 reset 중 EN 외부 풀다운/전원 보호도 별도 확인이 필요합니다. OFFCYCLE의 실제 구동/원위치/전원 안정성은 미검증입니다.

2026-10-01 v4의 40%·100 ms 36펄스와 v5의 롤/피치 목표 +0.5° PD 두 시험에서 종료 OFF를 확인했습니다. v5 오차 norm은 각각 0.501→0.346° 및 0.694→0.566°였습니다. v7 과보정/전원 불안정은 사용자 보고이며 전원 계측으로 원인을 확정하지 않았습니다. **v8 구동/전원 안정성·강한 외란·승차/진동 저감 성능은 실기 미검증**입니다. 기존 `control.c` 전륜 데모 게인은 변경하지 않았습니다.

이번 v8 TTL 관찰에서는 차체 500개 표본 보정과 웹 ACTIVE 진입을 확인했고, 정지 구간의 구동 횟수는 0이었습니다. 사용자가 RL/RR 방향을 번갈아 기울인 20초 기록은 최대 롤 오차 1.20°·피치 1.34°로 기존 2° 기준에 못 미쳐 구동하지 않았습니다. v8.1은 이 수동 시험 범위에 맞춘 **임시 시작 조건**이며 게인이나 응답 계수를 새로 식별한 결과가 아닙니다. 순간적인 들어올림이 순수 수직 이동이라면 현재 heave OFF 제어의 대상이 아닙니다.

이후 v8.1 실기에서는 −40%·20 ms 요청 3회와 `DRIVE_BUDGET` 정지를 기록했지만 사용자가 실제 모터 움직임이 전혀 없었다고 확인했습니다. 요청/소프트웨어 출력 기록은 물리 구동 성공이 아닙니다. **진단 추가판 `web_pulse_diag=1`**은 제어값을 그대로 두고 START/END의 요청 시간·소프트웨어 경과 시간·종료 이유, timer CCR/ARR 및 EN/출력 gate 레지스터 상태를 기록합니다. IRQ는 RAM에만 기록하고 전 출력 OFF 때 UART로 전달합니다. 실제 PWM 파형·24V/전류 계측은 아니며 추가 STM32 업로드가 필요합니다. Arduino/Backend/frontend/통신 schema는 변경하지 않았습니다.

타임아웃 복구 추가판은 부팅의 `timeout_recovery=1`로 구분합니다. 웹 제어 경로에서 통신이 회복돼도 남아 있던 `COMMAND_TIMEOUT(0x2000)`은 **유효하고 500 ms 이내인 명시적 OFF를 수신하고 전 출력이 OFF일 때만** 해제합니다. 새 ON이 필요하며 held ON·기본 AUTO·오래된/무효 OFF로 자동 재시작하지 않습니다. 다른 고장·보정 기준·구동 예산은 유지합니다. 정지 후 `#WEBPD,command_timeout`에 실패 당시 수신 나이와 active/override/valid 플래그를 기록하고, 해제 시 `#WEBPD,timeout_recovered`를 한 번 기록합니다. 500 ms 보호·게인·출력은 변경하지 않았으며 최초 단절 원인은 아직 확정하지 않았습니다. STM32 재업로드만 필요합니다.

과거 v8.1 진단에서 FL+RR −40% 요청 3회는 소프트웨어 tick 기준 20 ms를 채웠지만 사용자는 움직임을 느끼지 못했습니다. 이후 v8.2(60~80 ms)에서 실제 모터가 돌지만 굉장히 미세하다고 보고했습니다. 차체 한쪽을 들어올린 뒤 TTL의 1회 구동/`BODY_ERROR_GROWING` 정지를 확인했으며 정확한 펄스 종료 시간과 오차 증가 원인은 확정하지 못했습니다. 과거 v8.3은 100~120 ms 요청/0.8° 시작/지속 각도 악화 판정을 반영했습니다. 이후 확보한 ON run=2 약 43초의 857개 A 표본은 롤 최대 0.500°·피치 최대 0.329°로 요청/적용 출력 0이었습니다. 누른 동작의 시점을 별도 동기화한 시험은 아닙니다.

사용자 지시로 v8.4는 **두 축 시작 0.4°·정지 0.15°**, 150~180 ms 요청/1,500 ms 휴지로 변경했습니다. 부팅 `firmware=2026-10-01-v8.4`, 상태 `revision=4`, config `start_mdeg=400,stop_mdeg=150,min_pulse_ms=150,max_pulse_ms=180`으로 구분합니다. P 항에서 제외하는 정지 범위도 같은 0.15°이며 방향 문턱 0.005는 유지합니다. 차체 IMU 외부 피드백과 시간 기반 내부 구동이며 엔코더 회전량/변위 폐루프는 없습니다. 작은 정지 범위는 정지 중 자세 변화에도 더 민감하므로 기동 전 중립 보정이 필요합니다. 외부 들어올림과 잘못된 모터 보정은 IMU 기록만으로 자동 식별하지 않습니다. 실제 v8.4 응답·게인/전원 안정성은 미검증입니다.

자동 보정은 새 차체 sample만 집계하고 RAM에 유지합니다. `calibrated_mask=1`은 차체만 보정됨을 뜻하며 좌석 누락/비정상 값은 차체 보정을 막지 않습니다. 가상 상대 PD `P`는 수동 dual 보정(mask=3)에서만 유효합니다. 자세/실제 duty는 `R`, 운영은 `A`, raw는 `D/E/C/S`이며 이전 TTL `B`/v6 `W` 분석도 유지합니다. v8은 `guarded_body_pd_runs`, v7은 `continuous_body_pd_runs`로 분리하고 제어 게인을 자동 확정하지 않습니다. 짧은 pulse를 20 Hz trace로 정확히 계측했다고 주장하지 않습니다.

IMU 장착축은 차체가 오른쪽·뒤쪽·아래, 좌석이 왼쪽·뒤쪽·위로 확정되었습니다. 제어 공통축(앞·오른쪽·아래)으로는 차체 `(-Y,+X,+Z)`, 좌석 `(-Y,-X,-Z)`를 가속도와 자이로 모두에 적용합니다. 진단 로그와 웹 텔레메트리는 raw 장착축을 유지하며, 축 확정은 실제 센서 수신·제어 성능 검증을 대신하지 않습니다.

소스에 남아 있는 다음 ACTIVE PD 설정은 아직 기구 검증용 전륜 벨크랭크 데모이며, 진단 모드에서 실행되지 않습니다.

- 출력 제한: ±30%
- ACTIVE 진입 후 센서 기준 자세 학습: 1초
- 구동 채널: `FL + FR`만 활성화 (`ACTIVE_DEMO_FRONT_ONLY=1`)
- 추정 각도 제한: ±30° (`ACTIVE_DEMO_ANGLE_LIMIT_ENABLED=1`)
- 전체 4코너 명령은 계산하지만, 대각선 페어 교대 구동은 데모 플래그를 해제한 뒤 사용
- 모터 방향 부호와 실제 기구 한계는 아직 벤치에서 확정되지 않았으며 위치 제한은 비활성화 상태

상세한 현재 상태와 확인된 불일치는 [프로젝트 인벤토리](docs/PROJECT_INVENTORY.md)에 정리했습니다.

## 프로젝트 구성

```text
.
├─ 2026_Capstone/          STM32CubeIDE 프로젝트와 STM32F405 펌웨어
├─ arduino/                UNO R4 WiFi 텔레메트리 및 센서 진단 스케치
├─ Capstone_Schematic/     KiCad 10 회로도·PCB·커스텀 심볼
├─ web/                    FastAPI/SQLite 백엔드와 웹 대시보드
├─ docs/                   프로젝트 인벤토리와 README용 이미지
├─ backups/                기존 백업 자료 — 현재 정리 작업에서 수정하지 않음
├─ WEB_DASHBOARD_SPEC.md   웹 텔레메트리 요구사항
└─ 전자부_개발완료보고서_통합정리.md
```

주요 진입점:

- STM32: [`2026_Capstone/Src/app_main.c`](2026_Capstone/Src/app_main.c), [`2026_Capstone/Inc/app_config.h`](2026_Capstone/Inc/app_config.h)
- Arduino: [`arduino/RideLabTelemetry/RideLabTelemetry.ino`](arduino/RideLabTelemetry/RideLabTelemetry.ino), [`arduino/README.md`](arduino/README.md)
- Web: [`web/README.md`](web/README.md), [`web/backend/app/main.py`](web/backend/app/main.py)
- KiCad 원본: [`Capstone_Schematic/Capstone_Schematic.kicad_pro`](Capstone_Schematic/Capstone_Schematic.kicad_pro)

## KiCad 회로도

README의 이미지는 KiCad 원본을 흑백 SVG로 내보낸 뒤 흰 배경 PNG로 렌더링한 문서용 캡처입니다. 설계의 기준은 항상 `Capstone_Schematic/`의 원본 파일입니다.

| 전원 입력·보호 | 전원 레일 |
|---|---|
| [![전원 입력 회로](docs/images/kicad/png/Capstone_Schematic-01_POWER_INPUT.png)](docs/images/kicad/png/Capstone_Schematic-01_POWER_INPUT.png) | [![전원 레일 회로](docs/images/kicad/png/Capstone_Schematic-02_POWER_RAILS.png)](docs/images/kicad/png/Capstone_Schematic-02_POWER_RAILS.png) |

| 모터 드라이버 | STM32·엔코더·차체 IMU |
|---|---|
| [![모터 드라이버 회로](docs/images/kicad/png/Capstone_Schematic-03_MOTOR_DRIVERS.png)](docs/images/kicad/png/Capstone_Schematic-03_MOTOR_DRIVERS.png) | [![STM32와 엔코더 회로](docs/images/kicad/png/Capstone_Schematic-04_STM32.png)](docs/images/kicad/png/Capstone_Schematic-04_STM32.png) |

좌석 IMU와 Arduino 회로: [전체 크기로 보기](docs/images/kicad/png/Capstone_Schematic-05_SEAT_IMU_WIFI.png)

## 안전 원칙

- 웹은 ACTIVE ON/OFF만 전달하며 raw duty·위치 target을 직접 전송하지 않습니다.
- 명시적 ACTIVE OFF, 필수 센서 오류/주요 fault/stop에서 PWM 0·EN LOW로 코스트합니다. 정상 동작 중 센서 오류가 회복되어도 AUTO가 임의로 재시작하지 않습니다.
- v8은 부팅 시 출력 OFF이며 웹 OFF→ON으로만 기동합니다. Wi-Fi/WebSocket/명령 heartbeat 단절 시 OFF를 래치합니다. 웹 정지는 물리 비상정지를 대체하지 않습니다.
- 운영 출력은 대각선 한 페어 최대 2개/40%·150~180 ms 요청 뒤 최소 1,500 ms 휴지, 10초 최대 2회/예약 ON 360 ms입니다. 조기 종료가 가능하고 TTL 구동 시험은 기본 비활성입니다. count 기반 위치/끝단 보호나 실측 전류·24V 감시는 없습니다.
- 실제 승차 성능 수치는 동일 조건의 ACTIVE OFF/ON 반복 시험 후에만 보고합니다.
- Wi-Fi 암호와 운영용 장치 토큰은 저장소에 커밋하지 않습니다.

## 문서 기준

정보가 서로 다를 때는 다음 순서로 판단합니다.

1. 현재 펌웨어·웹 소스와 KiCad 원본
2. 실제 빌드·장치 시험 결과
3. 통합 정리 문서와 발표자료
4. 과거 대화 및 초기 구상

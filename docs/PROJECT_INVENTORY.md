# 프로젝트 인벤토리

> 조사 기준일: 2026-08-22  
> 조사 범위: 현재 로컬 프로젝트의 KiCad, STM32, Arduino, Web, 보고서 및 구매 자료. 기존 파일의 이동·삭제·대량 이름 변경은 수행하지 않았다.
> 현재 STM32 업로드용 설정은 2026-10-02 **final-pd-v8.4 차체 PD**다. 마지막 Kp=3.0/Kd=0.15, roll/pitch 시작 0.4°·정지 0.15°, 40%·150~180ms/휴지 1500ms를 채택했다. 배터리 연결은 보정/출력 OFF이며 웹 OFF→ON으로 제어한다. 웹 OFF는 정지이고 standalone/OFF 왕복은 별도 opt-in 시험 설정이다. 실기 최종 제어 성능/전원/승차 안정성은 미검증이며 그 외 영역은 위 조사 시점 기록이다.

## 1. 조사 결과 요약

**현재 기본 — FINAL CHASSIS PD:** `MOTOR_STANDALONE_CYCLE_MODE=0`, `MOTOR_OFF_CYCLE_MODE=0`, `BODY_WEB_PD_MODE=1`. 부팅 차체 5초 정지 보정 → 명시적 웹 OFF→ON이며 OFF는 모든 모터 정지다. 보호 pulse/rolling 예산·IRQ deadline·IWDG·held ON 재시작 차단을 유지한다. 원본 제어/문서/검사 80파일은 [제어 snapshot](../backups/stm32-control-v8.4-offcycle-v2-20261001-161140/CONTROL_BACKUP.md)에 보존한다. 현재 절차는 [최종 제어](STM32_FINAL_CONTROL.md)를 따른다. Arduino·Web·핀맵·PWM sign·생성 ELF는 수정하지 않았다. 기존 [모터 자동 반복](STM32_MOTOR_CYCLE.md)은 선택적 시험 빌드다.

**2026-10-01 보관 — OFFCYCLE v2 (`MOTOR_STANDALONE_CYCLE_MODE=0` 전용):** STM32-only `MOTOR_OFF_CYCLE_MODE=1`를 추가했다. 이제 명시적 웹 OFF/기존 `정지 / OFF`는 **반복 구동 선택**이며 웹 STOP이 아니다. 부팅 뒤 기본 override=0 프레임과 5초 정지 보정 이후 OFF를 선택하면 최초 5초 대기 → FL 반시계 +40%·200 ms → 전 출력 OFF 5초 → FL 시계 −40%·200 ms → OFF 5초 → FR/RL/RR 순으로 계속 반복한다. 한 번에 1개, 독립 IRQ deadline이며 same-time 왕복은 위치 복귀를 보장하지 않는다. UART 명령 나이 500 ms 초과는 PWM OFF 대기로 구분해 1초 연속 신선한 명시적 OFF와 실제 출력 종료 뒤 5초를 확인한 후 남은 시간만 재개한다. ON PD 설정은 기존 v8.4 그대로다. 종료는 배터리 분리 또는 TTL `diag stop`; IMU/foreground stale·blocking fault·보정 epoch/각도/rate 보호·명령 authority 소실/reboot 및 TTL 정지는 재시작 전까지 반복을 금지한다. STM32 단독 reset에 남은 명시적 OFF로 재기동하지 않는다. 현 Arduino의 웹 단절 fallback은 정상 OFF와 같은 UART 값이므로 브라우저 종료/웹 연결 단절로 멈추지 않을 수 있다. Arduino/Backend/frontend·wire schema는 변경하지 않았고 STM32만 사용자가 빌드/업로드한다. 실제 반복 구동/끝단/전원 안정성은 미검증이다. 아래 보호 pulse 수치와 OFF→ON 기동 설명은 ON PD 경로 기준이다.

| 영역 | 확인된 산출물 | 현재 판단 |
|---|---|---|
| STM32 | STM32CubeIDE 프로젝트, `Inc/`, `Src/`, CubeMX `.ioc`, Debug 빌드 산출물 | 최신 제어 구현의 기준 |
| Arduino | UNO R4 WiFi 메인 스케치, MPU6050·UART·JSON·WebSocket 모듈, 진단 스케치 | 좌석 IMU와 무선 게이트웨이 구현 |
| KiCad | KiCad 10 프로젝트, 계층 회로 6페이지, PCB, 커스텀 심볼 | README용 캡처 생성 완료 |
| Web | FastAPI 백엔드, SQLite DB, simulator/tests, 웹 프런트엔드, 공유 스키마 | 실시간 표시·기록·분석 구현 |
| 문서 | 통합 개발보고서, 웹 사양서, PDF/PPTX, 참가신청서 | 일부 내용이 최신 코드보다 이전 상태 |
| 구매 | 구매물품 메모, 구매요청서 2개 | BOM 정리의 입력 자료 |
| 백업 | `backups/` | 기존 백업 보존, 제어 코드 v8.4/OFFCYCLE v2 snapshot 80파일 추가 |

루트의 `.git`은 현재 Git 클라이언트에서 정상 저장소 메타데이터로 인식되지 않는다. OneDrive 재분석 지점 상태이므로, Git 이력과 변경 상태를 확인하기 전까지 기존 폴더를 새 구조로 이동하지 않는다.

## 2. 현재 구현 기준

### STM32F405

- 현재 업로드용 `MOTOR_STANDALONE_CYCLE_MODE=0`, `MOTOR_OFF_CYCLE_MODE=0`: 차체 추정기·전용 웹 PD owner를 실행하며 OFF는 EN LOW/PWM 0이다. 부팅 자동 왕복/기존 OFF-cycle는 실행하지 않는다.
- 차체 단독 5초 정지 보정 후 새 명시적 OFF→ON. 차체 roll/pitch PD만 사용하며 좌석 IMU·엔코더는 보고용이다. Kp=3.0/Kd=0.15, 0.4° 시작/0.15° 정지, 40%·150~180ms/휴지 1500ms, 10초 2회/예약 ON 360ms, 최대 대각선 2개다. 최종 값 확정은 새로운 물리 성능 검증이 아니다.

### 제어 소스와 별도 과거 OFF-cycle 시험

- OFFCYCLE v2: `commissioning.c`의 전용 phase 14 / `g_off_cycle` / `#OFFCYCLE` 상태 머신, `motor.c`의 별도 owner·단일 최대 200 ms PWM·실제 OFF부터 5초 휴지·통신 age 대기/1초 복구 자격/잔여 시간만 재개, `uno_uart.c`의 CRC-valid ON/override 소실/reboot IRQ 취소. 명시적 정지/고장으로 취소한 owner는 복구하지 않는다. 기본/구형/부팅-held OFF로 자동 시작하지 않는다. OFF 전용 START/END의 EN/CCR/gate 관측을 출력 OFF 중 UART로 전달한다. TTL response/generic shadow lock/ON PD rolling 예산은 유지한다. 관련 모의 순서·지연/잔여 시간·정지·기동 검사 및 ARM 9소스×4설정/Python 62개 통과; 실제 link/flash/구동은 미수행
- `app_main.c`: 초기화, 협력형 스케줄링, ACTIVE 안전 조건과 fault 처리
- `commissioning.c`: 자동 차체 보정/명시적 OFF→ON 기동, 지속 각도 악화·무응답·사건 횟수 보호, raw ring/운영 A/새 pulse 시작 이벤트. 악화 확인 중 추가 출력 없음. `web_pulse_diag=1`은 출력 OFF 때 START/END·소프트웨어 경과/종료 사유·timer CCR/ARR·EN/gate 레지스터 진단을 출력한다. `response_stop`은 run·각도·rate·확인 시간/기준과 원인 미식별을 기록한다. 보호 사유는 별도 reason이며 0x0400 alias 없음. 실제 핀 파형/24V/모터 움직임의 계측은 아님
- `timeout_recovery=1` 추가판: 정상 명시적 OFF 수신(500 ms 이내)/전 출력 OFF에서만 `COMMAND_TIMEOUT(0x2000)`을 선택 해제하고 새 ON을 기다림. 다른 fault·보정·휴지·rolling 구동 예산 유지. 타임아웃 snapshot의 수신 나이/플래그/원인 로그 추가. 500 ms 보호와 출력·게인 불변. 최초 단절 원인과 실기 복구는 미확인. 이번 추가판은 STM32 재업로드만 필요하며 Arduino/Backend/frontend는 수정하지 않음
- `body_pd.c`: 차체 롤·피치 P+D, Kp 3.0/Kd 0.15·80 ms gyro 필터·두 축 모두 시작 0.4°/250 ms·정지 0.15°/2°/s·빠른 각속도 8°/s/50 ms, 페어 선택 히스테리시스. 설정은 `app_config.h`를 따른다. 고정 40%/150~180 ms pulse 요구만 계산. P 항과 quiet 모두 같은 0.15° 정지 범위를 사용. 짧은 단일 gyro 신호로는 시작하지 않음. 방향 문턱 0.005는 작은 요구를 보존하며 PWM 세기와는 별개다. heave OFF/좌석 보고용. 차체 IMU 외부 피드백이며 모터 회전량/위치 내부 폐루프는 없음
- `imu_shadow.c`: 차체 단독 5초 자동 gyro bias/기준 자세 보정(mask=1), 수동 dual 보정(mask=3), 새 샘플 quaternion 자세·중력 분리. 상대 가상 PD는 mask=3에서만 유효
- `control.c`: 이중 IMU 상대 heave·roll·pitch PD, 필터, 출력 제한, 페어 선택
- `motor.c`: BTS7960 PWM/EN, 최대 두 모터, 일반 API shadow 잠금; 웹 pulse owner의 IRQ deadline/1,500 ms 휴지/10초 2회·예약 ON 360 ms 보호. 한계는 `app_config.h` 기반. 반복 요청/OFF→ON/quiet로 deadline·예산 우회 불가. 별도 TTL 유한 owner 유지
- `main.c` / `app_watchdog.h`: 초기화 뒤 IWDG 시작, 완료된 foreground에서만 refresh. nominal 250 ms이며 실제 LSI 편차 존재. reset 원인 기록, 모든 부팅은 출력 OFF/명시적 OFF→ON 필요
- `encoder.c`: TIM2/3/4/5 기반 AB 엔코더 계측
- `uno_uart.c`: 프레임 길이/CRC16/version 유지, reserved 바이트에 AUTO/명시적 override 전달. CRC-valid 웹 OFF/reboot IRQ에서 owner 즉시 취소, 구형 OFF는 fail-closed
- 차체 IMU: GY-521/MPU6050, PA5/PA7 소프트웨어 I²C
- IMU 장착축: 차체 raw 오른쪽·뒤쪽·아래, 좌석 raw 왼쪽·뒤쪽·위. 공통 앞·오른쪽·아래 변환은 차체 `(-Y,+X,+Z)`, 좌석 `(-Y,-X,-Z)`이며 accel/gyro에 동일하게 적용한다. 모터가 기울이는 대상은 차체로 사용자 확인됐다. v4 36펄스/v5 두 PD 시험은 과거 이력이고, v8 정지/기준 미만 기울임에서는 구동 횟수 0을 확인했다. v8.2에서 사용자는 실제 모터의 미세한 움직임을 보고했지만 한쪽을 들어올린 뒤 악화 정지의 원인과 정확한 펄스 종료 시간은 미확정이다. v8.3 ON run=2에서 확보된 약 43초/857개 A 표본은 최대 롤 0.500°·피치 0.329°/요청 0회였으며 누름 동작의 정확한 시점은 미동기화다. v8.4 실제 응답·강한 외란·최종 성능은 미검증이다.

기본값은 `COMMISSIONING_MODE=1`, `IMU_PD_SHADOW_MODE=1`, `BODY_WEB_PD_MODE=1`, `BODY_AUTO_START=0`, `MOTOR_RESPONSE_TEST_MODE=0`, `BODY_PD_TEST_MODE=0`이다. 부팅 후 차체 자동 보정 5초 → 출력 OFF/READY → 웹 명시적 OFF→ON으로 보호 pulse 제어를 시작한다. `state=3,mode=2`로 활성을 확인한다. 보호 정지 후 자동 복귀하지 않는다. 엔코더 DELTA `0x0800`은 보고용이고 끝단/절대 위치/실제 전압·전류 보호는 없다. v8.4는 STM32 설정/버전·관련 검사/분석기/문서만 변경했으며 MCU는 STM32만 빌드/업로드한다. Arduino/Backend/frontend·wire schema는 이번 변경에서 수정하지 않았다. 절차는 [STM32 제어 절차](STM32_COMMISSIONING.md)를 따른다. 아래 기존 ACTIVE 데모와 운영 PD 게인은 별개다.

현재 `app_config.h`의 중요 설정:

| 설정 | 값 |
|---|---:|
| 모터·엔코더 갱신 목표 | 2 ms |
| 진단 메모리 기록 목표 | 10 ms, 256 record |
| 현재 출력 모드 | 부팅은 보정만/출력 OFF. 명시적 웹 OFF도 전 모터 정지, ON은 마지막 v8.4 보호 pulse PD. standalone/OFF 왕복/TTL 구동 시험은 기본 비활성 |
| IMU 정지 보정 | 자동 5초, 차체 200 sample 이상, 움직임·stale 검사. 좌석은 자동 보정의 필수 조건 아님 |
| 가상 PD live trace | 100 ms, 새 좌석 패킷에서만 PD 갱신 |
| 기존 진단 펄스 제한 (현재 차단) | ±30%, 최대 250 ms, 최대 2개 동시 구동 |
| response 펄스 제한 | ±40%, 20~250 ms, 네 단독/FL+RR/FR+RL 최대 2개, 사전 250 ms/사후 750 ms 기록. 시작 IMU/보정 확인, 구동 중 자세/stale 조기 종료 제거. 시간/치명 fault/stop 종료 유지 |
| v4 반복 수집 | `tools/run_motor_response_batch.ps1`: ±40%·100 ms, 6세트×양방향×3회=36펄스, 각각 raw ring/live 자세 저장. `-Execute`로 실행, 오류/중단 뒤 다음 펄스 없음 |
| v5 차체 P/PD | Kp 4.0/Kd 0.20, 두 대각선 페어 중 하나, ±40%·20~100 ms, 활성 창 최대 1초/2펄스/200 ms 요청 ON; `tools/run_body_pd_trial.ps1` 단일 시험 |
| v8.4 보호 웹 차체 PD | Kp 3.0/Kd 0.15, gyro 필터 80 ms, 요구 8°/s; 40%·150~180 ms 요청/휴지 1,500 ms/10초 2회·예약 ON 360 ms. 조기 종료 가능. 두 축 모두 시작 0.4°/250 ms·정지 0.15°, 0.5° 초과 각도 악화/250 ms 확인·무응답·사건 횟수·freshness 보호. 소프트웨어 모의 검사는 통과했으나 실기 응답/최종 튜닝은 미검증 |
| 응답 분석 | `tools/analyze_commissioning.py`: raw IMU/자세, 반복 편차, signed duty·time 대비 각도 변화, 페어와 단독 합 비교. Kp/Kd 자동 적용 없음 |
| ACTIVE 제어 | 10 ms |
| STM32 텔레메트리 | 50 ms, 20 Hz |
| 기존 비실행 ACTIVE 데모 최대 duty | 0.30 (v8 pulse는 0.40) |
| Heave Kp / Kd | 0.012 / 0.0015 |
| Roll Kp / Kd | 1.50 / 0.12 |
| Pitch Kp / Kd | 1.50 / 0.12 |
| ACTIVE 기준 자세 학습 | 1,000 ms |
| 데모 구동 채널 | FL + FR |
| 데모 추정 각도 제한 | ±30° |

### Arduino UNO R4 WiFi

- 좌석 MPU6050: A4/SDA, A5/SCL, 100 Hz
- STM32 UART: `Serial1`, D0/RX·D1/TX, 115200 bps
- STM32 제어 프레임: 20 ms, 50 Hz
- Backend JSON: 20 ms, 50 Hz
- STM32 timeout: 500 ms
- 웹 명령 heartbeat timeout: 1,000 ms
- 부팅은 AUTO, 명시적 웹 OFF/link-loss는 ON 또는 MCU 재부팅 전까지 유지. UART reserved `[override_flags,0xA7]` 사용

`AppConfig.h`의 backend IP와 개발 token은 로컬 시험값이다. 외부 공개나 운영 환경에서는 환경별 설정과 실제 비밀값 분리가 필요하다.

v7 관련 Backend 명령 JSON에 `override`를 추가했다. 연결 초기/default heartbeat는 false, 사용자가 누른 ON/OFF는 true이며 재연결 기본값은 AUTO다. Arduino의 기존 OFF 래치는 default AUTO로 풀리지 않는다. Dashboard 버튼은 MCU의 실제 자동 활성도 표시/정지할 수 있다. API 경로와 포트 8000/3001은 유지한다.

### Web

- Backend: FastAPI, Pydantic, SQLite WAL, WebSocket
- Frontend: React/TypeScript 기반 실시간 대시보드
- 기록: 명시적으로 시작한 세션만 SQLite에 저장하고 CSV로 내보냄
- 안전 명령: ACTIVE ON/OFF만 제공하고 raw duty·position 명령은 제공하지 않음

## 3. 확인된 불일치와 주의사항

| 우선순위 | 항목 | 근거 | 처리 방향 |
|---|---|---|---|
| 높음 | 좌석 Arduino의 D1/TX→STM32 RX 회로가 KiCad 시트에서 연결되지 않음 | 펌웨어는 양방향 UART RX를 사용하지만 `06_SEAT_IMU_WIFI.kicad_sch`의 D1/TX와 `UNO_UART_RX`가 분리되어 있음 | 실제 배선을 확인한 뒤 KiCad 수정 |
| 높음 | v8.4 보호 웹 PD의 실제 응답/전원/끝단/승차 성능 미검증 | `BODY_AUTO_START=0`, 150~180 ms 요청/1,500 ms 휴지/10초 2회·예약 ON 360 ms; 지속 외부 들어올림도 각도 악화 판정을 일으킬 수 있으며 모터 회전량 폐루프 없음. 기존 전륜 데모는 비실행 | 현재 보호 제어와 과거 v6/전륜 데모를 구분하고 실사용 성능으로 주장하지 않음 |
| 높음 | 모터 방향과 기구 위치 한계 미확정 | 모든 sign이 `+1`, 위치 제한 비활성화 | 모터별 저듀티 벤치 캘리브레이션 필요 |
| 높음 | 엔코더 15/17 PPR 자료가 상충함 | i67 확정, 코드 잠정 15 PPR, 첨부 사양은 17 PPR | raw count/cps를 수집하고 실제 변위로 환산값 검증; RPM/회전수 validity 비활성화 |
| 중간 | 통합 보고서의 제어 게인이 최신 코드와 다름 | 보고서는 roll/pitch Kp 0.20, Kd 0.060; 현재 코드는 Kp 1.50, Kd 0.12 | 보고서·PPT를 코드 기준으로 갱신 |
| 중간 | Arduino README의 UART 속도가 코드와 달랐음 | 문서 460800, 코드 115200 | 115200으로 수정 완료 |
| 중간 | Web README가 ACTIVE ON/OFF 경로를 설명하지 않았음 | Backend/Arduino에 ACTIVE command 경로 존재 | raw duty와 ACTIVE 명령을 구분하도록 수정 완료 |
| 중간 | `05_CHASSIS_IMU.kicad_sch`가 현재 계층도에 포함되지 않음 | 루트는 `04_STM32_ENCODERS` 안의 MPU6050을 사용 | 독립 파일을 legacy로 표시하거나 제거 여부 결정 |
| 낮음 | `web/frontend/README.md`가 vinext starter 설명 그대로임 | 현재 프로젝트 설명과 불일치 | 프런트엔드 실행·구조 문서로 교체 |

## 4. README용 회로 캡처

KiCad 10.0.3의 계층 회로를 흑백 SVG로 내보내고, GitHub README에서 안정적으로 보이도록 흰 배경 2,400 px PNG도 생성했다.

- 전체 계층: `docs/images/kicad/png/Capstone_Schematic.png`
- 전원 입력: `docs/images/kicad/png/Capstone_Schematic-01_POWER_INPUT.png`
- 전원 레일: `docs/images/kicad/png/Capstone_Schematic-02_POWER_RAILS.png`
- 모터 드라이버: `docs/images/kicad/png/Capstone_Schematic-03_MOTOR_DRIVERS.png`
- STM32·엔코더·차체 IMU: `docs/images/kicad/png/Capstone_Schematic-04_STM32.png`
- Arduino·좌석 IMU: `docs/images/kicad/png/Capstone_Schematic-05_SEAT_IMU_WIFI.png`

같은 위치의 상위 폴더에는 확대에 유리한 원본 SVG도 보존한다.

## 5. 제안하는 최종 저장소 구조

현재는 Git 메타데이터와 참조 경로를 먼저 복구·확인해야 하므로 아래 이동은 아직 수행하지 않았다.

```text
active-suspension-stroller/
├─ README.md
├─ hardware/
│  ├─ kicad/
│  ├─ bom/
│  └─ images/
├─ firmware/
│  ├─ stm32f405/
│  └─ arduino_r4_wifi/
├─ software/
│  └─ dashboard/
├─ tests/
│  ├─ data/
│  └─ scripts/
├─ docs/
│  ├─ architecture/
│  ├─ decisions/
│  ├─ troubleshooting/
│  └─ reports/
└─ archive/
```

## 6. 다음 작업 순서

1. 실제 실장 배선과 KiCad UART 양방향 연결을 대조한다.
2. FL·FR·RL·RR의 PWM/엔코더 부호, 기구 영점과 안전 한계를 저듀티로 확정한다.
3. 전륜 데모 모드와 4코너 시험 모드를 명시적으로 분리한다.
4. STM32·Arduino·Web의 현재 빌드와 테스트를 다시 실행해 기준 결과를 남긴다.
5. 실제 대시보드 화면과 기구·배선 사진을 README에 추가한다.
6. Git 저장소 메타데이터를 확인한 뒤 폴더 이동 계획을 적용한다.
7. 최종 코드와 실험 결과를 기준으로 통합 보고서·PPT·Notion을 갱신한다.

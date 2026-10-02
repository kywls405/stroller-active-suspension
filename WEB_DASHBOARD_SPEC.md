# 유모차 능동 서스펜션 웹 대시보드 구현 명세

## 1. 문서 목적

이 문서는 현재 STM32 펌웨어와 향후 Arduino UNO R4 WiFi 펌웨어를 바탕으로 PC에서 실행할 웹 대시보드의 백엔드와 프론트엔드를 구현하기 위한 기준 문서다.

현재 확정된 데이터 흐름은 다음과 같다.

```text
차체 MPU6050 ─┐
모터 엔코더 ×4 ├─> STM32F405 <── USART2 full duplex ──> Arduino UNO R4 WiFi
모터 제어 상태 ┘                                          │
                                                    ├─ 좌석 MPU6050 측정
                                                    ├─ 데이터 통합
                                                    └─ Wi-Fi ──> UDP 자동 탐색 + PC 백엔드 ──> 웹 브라우저
```

역할 분리는 다음과 같다.

- STM32: 실시간 모터 제어, 차체 IMU/엔코더 측정, 하단부 텔레메트리 송신, SD 로그
- Arduino: 좌석 MPU6050 측정, STM32 텔레메트리 수신, 두 데이터의 통합, Wi-Fi 송신
- PC 백엔드: UDP 자동 탐색 응답, 수신, 검증, 연결 상태 판단, 저장, 분석, 브라우저 중계, 액티브 ON/OFF 명령
- 웹 프론트엔드: 실시간 시각화, fault 표시, 액티브 ON/OFF, 기록 제어, 과거 세션 재생

웹은 액티브 서스펜션의 ON/OFF만 명령한다. 수동 duty나 위치 target은 노출하지 않으며, OFF·통신 단절·센서 timeout에서는 PWM=0과 EN=LOW(COAST)를 강제한다.

현재 STM32는 4모터 결선 확인을 위한 `MOTOR_SEQUENCE_TEST_MODE=1` 상태다. 유효한 차체 IMU 샘플을 확인하고 5초 대기한 뒤 `FL → FR → RL → RR → FL+RR → FR+RL`을 한 번만 실행한다. 개별 단계는 `+30%`, 대각선 복귀 단계는 `-30%`, 각 출력은 250 ms이고 단계 사이에는 1초 동안 전체 OFF를 유지한다. 동시에 구동하는 모터는 최대 2개이며, 시험 모드에서는 웹 ACTIVE 명령 대신 이 일회성 시퀀스가 우선한다. 프론트엔드는 시험 중에도 STM32가 보고한 실제 `applied_command`를 그대로 표시한다.

시험 완료 후 `MOTOR_SEQUENCE_TEST_MODE=0`으로 전환한 일반 ACTIVE 경로에서는 현재 `ACTIVE_DEMO_FRONT_ONLY=1`에 따라 FL/FR만 구동하고 RL/RR은 COAST로 유지한다. 전륜 제한까지 해제하는 최종 경로에서는 `FL+RR`과 `FR+RL` 대각선 페어를 20 ms씩 교대하며 동시에 PWM을 출력하는 모터를 최대 2개로 제한한다. 좌석 IMU 장착 축/부호가 확정되기 전에는 일반 ACTIVE 빌드가 허용되지 않는다.

---

## 2. 현재 STM32 펌웨어와의 계약

### 2.1 UART 물리 및 전송 설정

```text
STM32 PA2 / USART2_TX / UNO_UART_TX
        ↓
Arduino hardware UART RX
```

- Baud rate: 115200
- Data format: 8-N-1
- 방향: STM32 ↔ Arduino 양방향 full duplex
- STM32 텔레메트리 주기: 20 ms, 목표 50 Hz
- Arduino 제어 프레임 주기: 20 ms, 목표 50 Hz
- 송신 방식: STM32 텔레메트리는 UART TX DMA, 양쪽 수신은 프레임 parser와 CRC16 검증 사용
- Byte order: little-endian

STM32 PA3 / USART2_RX는 Arduino의 ACTIVE 요청과 좌석 IMU 프레임을 수신한다. STM32는 수신 sequence·CRC·timeout과 두 IMU의 유효성을 다시 검사하므로 웹/Arduino 연결만으로 모터가 활성화되지는 않는다. 모터 시퀀스 시험 모드에서는 이 ACTIVE 제어 경로를 실행하지 않는다.

### 2.2 STM32 바이너리 프레임

전체 프레임 크기는 148 bytes다.

| Offset | 크기 | 형식 | 내용 |
|---:|---:|---|---|
| 0 | 1 | `u8` | SOF 1 = `0xA5` |
| 1 | 1 | `u8` | SOF 2 = `0x5A` |
| 2 | 1 | `u8` | Protocol version = `0x01` |
| 3 | 1 | `u8` | Message type = `0x10` |
| 4 | 2 | `u16 LE` | Payload length = 140 |
| 6 | 140 | binary | Payload |
| 146 | 2 | `u16 LE` | CRC16-CCITT |

CRC는 version 필드(offset 2)부터 payload 마지막 byte(offset 145)까지 계산한다.

CRC 설정:

```text
Polynomial: 0x1021
Initial value: 0xFFFF
Reflect input/output: false
Final XOR: 0x0000
```

### 2.3 STM32 payload

| 순서 | 필드 | 형식 | 단위/설명 |
|---:|---|---|---|
| 1 | `sequence` | `u32` | STM32 송신 sequence |
| 2 | `timestamp_us` | `u32` | STM32 시간, 현재 실제 해상도는 1 ms |
| 3 | `app_state` | `u8` | 애플리케이션 상태 |
| 4 | `control_mode` | `u8` | 제어 모드 |
| 5 | `fault_code` | `u16` | fault bitmask의 하위 16 bit |
| 6 | `chassis_accel[3]` | `f32[3]` | m/s², 센서 raw X/Y/Z |
| 7 | `chassis_gyro[3]` | `f32[3]` | rad/s, 센서 raw X/Y/Z |
| 8 | `chassis_rpy[3]` | `f32[3]` | 현재는 모두 0, 향후 자세 추정기용 |
| 9 | `motor_duty[4]` | `f32[4]` | `MotorState.applied_command`, 실제 적용된 부호 포함 정규화 duty, FL/FR/RL/RR |
| 10 | `encoder_count[4]` | `i32[4]` | 상대 엔코더 count |
| 11 | `encoder_speed_cps[4]` | `f32[4]` | counts/s |
| 12 | `motor_target[4]` | `i32[4]` | 목표 상대 count |
| 13 | `position_error[4]` | `i32[4]` | target - current count |
| 14 | `motor_enabled[4]` | `u8[4]` | 0 또는 1 |
| 15 | `limit_active[4]` | `u8[4]` | 0 또는 1 |
| 16 | `control_loop_us` | `u16` | 현재 설정된 제어 주기 2000 us |
| 17 | `telemetry_drop_count` | `u16` | STM32 UART 송신 drop 누적값 |

배열의 모터 순서는 항상 다음과 같다.

```text
0 = FL
1 = FR
2 = RL
3 = RR
```

현재 확인된 차체 MPU6050의 센서 raw 좌표는 `+X=차체 우측(FR/RR 방향)`, `+Y=차체 후방`, `+Z=아래쪽`이며 정지 시 raw `az≈-9.8 m/s²`다. STM32 ACTIVE 제어 내부 표준 좌표 `+X=전방`, `+Y=우측`, `+Z=아래`로 사용할 때는 `control X=-raw Y`, `control Y=raw X`, `control Z=raw Z`로 매핑한다. UART 텔레메트리의 `chassis_accel`과 `chassis_gyro`는 현재 센서 raw 축 값을 보내므로, 프론트엔드는 임의로 재배열하거나 부호를 바꾸지 않는다.

### 2.4 상태와 모드 enum

`app_state`:

| 값 | 이름 |
|---:|---|
| 0 | BOOT |
| 1 | INIT |
| 2 | DISARMED |
| 3 | ARMED |
| 4 | FAULT |

`control_mode`:

| 값 | 이름 |
|---:|---|
| 0 | MANUAL |
| 1 | POSITION |
| 2 | IMU_DAMPING |

### 2.5 하위 16-bit fault 정의

| Bit | 이름 | 치명 여부 |
|---:|---|---|
| 0 | IMU_INIT_FAILED | 치명 |
| 1 | IMU_SPI_ERROR | 치명 |
| 2 | UART2_ERROR | 비치명 |
| 3 | CONTROL_OVERRUN | 치명 |
| 4 | INVALID_MOTOR_COMMAND | 치명 |
| 5 | ENCODER_INVALID | 치명 |
| 6 | MOTOR_INIT_FAILED | 치명 |
| 7 | ENCODER_INIT_FAILED | 치명 |
| 8 | SCHEDULER_INIT_FAILED | 치명 |
| 9 | INVALID_CONTROL_DT | 치명 |
| 10 | INVALID_CONTROL_OUTPUT | 치명 |
| 11 | ENCODER_DELTA_EXCEEDED | 치명 |
| 12 | POSITION_LIMIT | 치명 |
| 13 | COMMAND_TIMEOUT | 치명 |
| 14 | EMERGENCY_STOP | 치명 |
| 15 | INTERNAL_STATE | 치명 |

STM32 내부의 SD, Debug UART 등 일부 경고는 bit 16 이상이므로 현재 `u16 fault_code`에는 포함되지 않는다. 웹은 SD 상태를 STM32 fault 필드에서 추정하면 안 된다.

### 2.6 현재 값 해석 시 주의사항

- `timestamp_us`는 `HAL_GetTick() * 1000`이므로 해상도는 1 ms이고 약 71.6분마다 32-bit wrap이 발생한다.
- 백엔드는 timestamp가 작아지는 상황을 재부팅 또는 wrap으로 구분해야 한다.
- `control_loop_us`는 실제 코드 실행시간 측정값이 아니라 설정된 제어 주기다.
- `chassis_rpy`는 현재 자세 추정기가 없어 0이다. 프론트엔드는 0도를 실제 측정 자세로 표시하지 않으며, 별도의 `추정기 미구현` 배지도 노출하지 않는다.
- CHP-42GP-775ABHL i67의 15 PPR AB 엔코더를 STM32 quadrature ×4로 읽으므로 출력축 1회전은 4020 count로 환산한다. 웹 각도는 영점 기준 상대각이며 선형 변위(mm)는 기구 치수가 확정되기 전까지 변환하지 않는다.
- 모터 방향과 IMU 장착축은 벤치 검증 전이므로 축/부호 설정 버전을 세션 metadata로 남길 수 있어야 한다.

---

## 3. Arduino에서 PC로 보낼 통합 JSON

백엔드는 STM32 binary packet을 직접 해석하지 않는다. Arduino가 CRC와 길이를 검증하고 좌석 MPU6050 데이터를 결합한 JSON을 백엔드로 보낸다.

권장 JSON 예시는 다음과 같다.

```json
{
  "type": "stroller_telemetry",
  "schema_version": 1,
  "device_id": "stroller-01",
  "seq": 1250,
  "arduino_time_us": 15200000,
  "stm32_time_us": 15198400,
  "system": {
    "state": 3,
    "mode": 0,
    "fault": 0
  },
  "chassis": {
    "accel_mps2": [0.12, -0.05, 9.74],
    "gyro_rads": [0.01, -0.02, 0.0],
    "rpy_deg": null
  },
  "seat": {
    "accel_mps2": [0.08, -0.03, 9.76],
    "gyro_rads": [0.0, -0.01, 0.0],
    "rpy_deg": [0.6, -0.4, 2.8]
  },
  "motors": {
    "duty": [0.12, 0.10, -0.08, -0.09],
    "count": [1210, 1194, -840, -828],
    "speed_cps": [53.0, 51.0, -39.0, -40.0],
    "target": [1250, 1250, -800, -800],
    "error": [40, 56, 40, 28],
    "enabled": [true, true, true, true],
    "limit_active": [false, false, false, false]
  },
  "timing": {
    "control_period_us": 2000,
    "stm32_tx_drop_count": 0
  },
  "links": {
    "stm32_uart_ok": true,
    "stm32_packet_age_ms": 2,
    "stm32_packet_loss": 0,
    "wifi_rssi_dbm": -47
  }
}
```

JSON 규칙:

- 모든 필드는 명시된 SI 단위를 사용한다.
- 사용할 수 없는 값은 가짜 0 대신 `null`로 보낸다.
- 숫자 enum은 원본 그대로 전달하고 백엔드/프론트엔드가 이름으로 변환한다.
- 필수 배열 길이는 accel/gyro/RPY 3개, motor 관련 배열 4개다.
- `schema_version`이 지원 범위를 벗어나면 백엔드는 해당 메시지를 저장하지 않고 오류를 기록한다.
- Arduino가 JSON을 만들 때 NaN과 Infinity를 전송하면 안 된다. 해당 값은 `null`로 변환한다.
- STM32가 아직 연결되지 않았거나 유효 프레임이 timeout된 경우 `stm32_uart_ok`는 `false`로 보내고, STM32에서 유래한 timestamp·상태·차체·모터·timing 값은 가짜 0 대신 `null`로 보낸다. 이때도 Arduino sequence, 시간, 좌석 IMU, Wi-Fi RSSI는 정상 전송한다.

---

## 4. 권장 웹 프로젝트 구조

현재 저장소 최상위에 다음 구조로 추가하는 것을 권장한다.

```text
web/
├─ README.md
├─ .env.example
├─ backend/
│  ├─ pyproject.toml
│  ├─ app/
│  │  ├─ main.py
│  │  ├─ config.py
│  │  ├─ models.py
│  │  ├─ device_ingest.py
│  │  ├─ websocket_hub.py
│  │  ├─ connection_monitor.py
│  │  ├─ storage.py
│  │  ├─ analytics.py
│  │  └─ export.py
│  └─ tests/
├─ frontend/
│  ├─ package.json
│  ├─ vite.config.ts
│  └─ src/
│     ├─ app/
│     ├─ components/
│     ├─ pages/
│     ├─ hooks/
│     ├─ services/
│     ├─ stores/
│     ├─ types/
│     └─ utils/
└─ shared/
   ├─ telemetry.schema.json
   ├─ enums.json
   └─ sample-telemetry.json
```

권장 초기 기술 스택:

- Backend: Python, FastAPI, Pydantic, Uvicorn, SQLite
- Frontend: React, TypeScript, Vite
- Chart: uPlot 또는 Recharts
- Test: pytest, Vitest, React Testing Library

실시간 50 Hz 그래프 성능이 중요하면 uPlot을 우선 고려한다. 초기 UI 구현 편의성을 우선하면 Recharts를 사용하되 화면 갱신률을 제한해야 한다.

---

## 5. 백엔드 요구사항

### 5.1 연결 구조

권장 연결은 WebSocket producer/consumer 분리 방식이다.

```text
Arduino ── WebSocket ──> /ws/device/{device_id}
Browser ── WebSocket ──> /ws/live
Browser ── REST ───────> /api/...
```

Arduino는 WebSocket 연결 전에 UDP 8001번으로 `RIDELAB_DISCOVER_V1|<device_id>|<nonce>`를 broadcast한다. Backend는 `RIDELAB_BACKEND_V1|<device_id>|<nonce>|<tcp_port>`를 unicast로 응답한다. Arduino는 응답 패킷의 발신 IP를 사용하므로 노트북 IP를 펌웨어에 고정하지 않는다.

Arduino 연결에는 장치 token을 사용한다.

```text
ws://<PC_IP>:8000/ws/device/stroller-01?token=<DEVICE_TOKEN>
```

브라우저로 전달하는 메시지 형식:

```json
{
  "event": "telemetry",
  "server_time_ms": 1785780000123,
  "data": {}
}
```

연결 상태 변경은 별도 event로 전송한다.

```json
{
  "event": "device_status",
  "device_id": "stroller-01",
  "connected": false,
  "last_seen_ms": 1785780000123,
  "reason": "telemetry_timeout"
}
```

### 5.2 REST API

최소 API:

| Method | Path | 기능 |
|---|---|---|
| GET | `/api/health` | 서버 상태 |
| GET | `/api/devices` | 장치 목록과 연결 상태 |
| GET | `/api/live/latest` | 가장 최근 텔레메트리 |
| POST | `/api/recordings/start` | 새 기록 세션 시작 |
| POST | `/api/recordings/stop` | 현재 기록 세션 종료 |
| GET | `/api/recordings` | 세션 목록 |
| GET | `/api/recordings/{id}` | 세션 metadata |
| GET | `/api/recordings/{id}/samples` | 구간별 샘플 조회 |
| GET | `/api/recordings/{id}/export.csv` | CSV 내보내기 |
| DELETE | `/api/recordings/{id}` | 명시적 세션 삭제 |

삭제 API는 UI에서 확인 절차를 거쳐야 한다.

### 5.3 수신 검증

Pydantic model 또는 동등한 schema 검증으로 다음을 검사한다.

- `type == stroller_telemetry`
- 지원되는 `schema_version`
- 배열 길이 3 또는 4
- 숫자 범위와 유한값
- state/mode enum 범위
- device ID와 인증 token 일치
- 메시지 최대 크기 제한
- 잘못된 JSON 또는 누락 필드

잘못된 메시지는 전체 서버를 중단시키지 않고 장치별 오류 카운터에 기록한다.

### 5.4 연결 상태와 packet loss

권장 기본 판정값:

- 0~200 ms: 정상
- 200~500 ms: 지연 경고
- 500 ms 초과: 연결 끊김

연결 상태 판단에는 백엔드가 메시지를 받은 `server_time_ms`를 사용한다. Arduino/STM32 timestamp만으로 연결 상태를 판정하면 안 된다.

sequence gap으로 packet loss를 계산한다.

```text
expected = previous_seq + 1
lost = current_seq - expected
```

sequence 감소 시 다음을 구분한다.

- 장치 재부팅
- unsigned 32-bit wrap
- 순서가 뒤바뀐 packet

### 5.5 메모리와 broadcast

- 최근 60초, 50 Hz 기준 최소 3000개 샘플을 메모리 ring buffer에 보관한다.
- 느린 브라우저가 Arduino 수신 처리를 막으면 안 된다.
- 브라우저별 송신 queue에 상한을 두고, 가득 차면 오래된 live frame을 버린다.
- 저장 작업은 WebSocket 수신 coroutine을 장시간 block하지 않도록 batch 처리한다.

### 5.6 저장 구조

초기 구현은 SQLite를 사용한다.

`recording_sessions`:

```text
id
device_id
started_at_ms
ended_at_ms
sample_count
schema_version
notes
configuration_json
```

`telemetry_samples`:

```text
id
session_id
server_time_ms
arduino_time_us
stm32_time_us
sequence
payload_json
```

권장 정책:

- SQLite WAL mode
- 50~100개 단위 또는 1초 단위 batch commit
- 기록 버튼을 누른 세션만 영구 저장
- 원본 JSON을 보존하고 CSV export 시 평탄화
- 서버가 비정상 종료되어도 마지막 batch 이외 데이터는 복구 가능해야 함

### 5.7 분석 기능

초기 분석값:

- 차체/좌석 가속도 RMS: X, Y, Z, vector magnitude
- peak-to-peak
- 평균과 표준편차
- STM32 UART packet loss
- Backend 수신률
- 모터별 duty/count/speed/error

진동 RMS는 중력의 영향을 줄이기 위해 분석 window에서 평균을 제거한 값으로 계산한다.

```text
dynamic_accel[i] = accel[i] - mean(accel)
RMS = sqrt(mean(dynamic_accel²))
```

임시 진동 전달률과 저감률:

```text
transmissibility = seat_rms / chassis_rms
reduction_percent = (1 - transmissibility) * 100
```

`chassis_rms`가 0에 가까우면 계산값은 `null`로 처리한다. 이 공식은 최종 실험 방법이 확정되면 수정할 수 있도록 한 함수에 격리한다.

실시간 화면은 기본 8초의 동일 구간 두 IMU 샘플로 RMS를 계산하고, 차체·좌석 RMS에 각각 시정수 1.5초의 시간 기반 평활화를 적용한 후 위 비율을 표시한다. 저진동 기준은 초기 0.05 m/s²로 설정하며 실제 정지 노이즈 측정 후 표시 설정에서 조절한다. 기준 부근의 표시 전환을 줄이기 위해 80% 미만에서 저감률 산출을 중단하고 120% 이상에서 복귀한다. 저진동·IMU 누락·수신 단절·구간 수집 중에는 `—%`를 표시하며, 0%로 대체하지 않는다. 실제 RMS는 차체·좌석 항목에 표시하고 음수 저감률은 유지한다. 500 ms 초과 단절 또는 센서 누락 후에는 연속된 두 IMU 구간을 다시 수집한다. 화면 평활화는 원본 텔레메트리와 저장·세션 분석 값에 적용하지 않는다.

---

## 6. 프론트엔드 요구사항

### 6.1 화면 구성

#### 실시간 대시보드 `/`

상단 상태 영역:

- Arduino/Backend 연결 상태
- STM32 UART 상태
- 마지막 packet 수신 시간
- Wi-Fi RSSI
- 시스템 state와 control mode
- fault 요약
- 기록 시작/정지 버튼

실시간 그래프:

- 차체 accel X/Y/Z
- 좌석 accel X/Y/Z
- 차체/좌석 gyro
- 차체와 좌석 RMS 비교
- 모터 duty 4개

현재 엔코더 계측 이상이 해결될 때까지 화면에서는 엔코더 각도·count·speed·target/error를 숨긴다. 원본 수신·저장 계약은 유지해 나중에 진단할 수 있게 한다. 세션 재생의 모터 그래프도 현재는 실제 적용 duty만 표시한다.

모터 카드:

- FL, FR, RL, RR 고정 순서
- duty
- enabled
- limit active

#### 기록 세션 `/sessions`

- 시작/종료 시간
- 기록 길이
- sample 수
- 연결 손실 수
- fault 발생 여부
- 메모
- CSV 다운로드

#### 세션 상세 `/sessions/:id`

- 시간 범위 선택
- 그래프 확대/축소
- 차체와 좌석 비교
- 모터별 그래프 선택
- RMS 및 저감률 요약
- fault 발생 시점 표시

#### 설정 `/settings`

- Backend URL
- 표시 시간 window
- 그래프 갱신률
- 축 표시 여부
- RMS window
- 단위와 소수점 자리수

설정 화면에는 모터 구동 명령을 넣지 않는다.

### 6.2 UI 상태 표현

| 상태 | 색상 예시 |
|---|---|
| DISARMED | 파랑 또는 회색 |
| ARMED | 초록 |
| FAULT | 빨강 |
| 연결 지연 | 노랑 |
| 연결 끊김 | 빨강 |
| 데이터 없음 | 회색 |

색상만으로 상태를 구분하지 말고 텍스트와 아이콘을 함께 사용한다.

### 6.3 그래프 성능

원본 수신은 50 Hz지만 React component 전체를 매 packet마다 다시 렌더링하지 않는다.

권장 방식:

- 수신 데이터는 store/ring buffer에 즉시 추가
- 상태 카드 갱신: 10~20 Hz
- 그래프 렌더링: 10~20 Hz
- 화면에 표시하는 point 수: 그래프당 최대 500~2000개
- 긴 세션은 backend downsampling API 또는 클라이언트 decimation 사용

### 6.4 Fault 표시

`fault_code`를 단순 숫자로만 표시하지 않는다.

예시:

```text
0x0008 CONTROL_OVERRUN
0x2000 COMMAND_TIMEOUT
```

실시간 대시보드의 빨간 fault 배너에서는 현재 진단 보류 중인 `ENCODER_DELTA_EXCEEDED (0x0800)`만 제외한다. 다른 bit가 함께 설정되면 나머지 bit의 코드와 이름을 모두 보여준다. 이 예외는 표시 전용이며 수신·저장되는 원본 fault와 STM32의 `system.state`는 변경하지 않는다. `system.state == FAULT`인데 원본 `fault == 0`인 불일치는 별도 데이터 경고로 표시한다.

### 6.5 데이터 없음 처리

- `null` 값은 0으로 그래프에 찍지 않는다.
- `chassis_rpy == null`이면 자세 수치를 화면에 표시하지 않는다. 미구현 상태 안내 배지는 두지 않는다.
- 연결이 끊기면 마지막 숫자를 정상 색으로 유지하지 말고 stale 표시를 적용한다.
- 연결 복구 시 그래프에 gap을 남겨 연결되지 않았던 구간을 직선으로 연결하지 않는다.

---

## 7. 시간 동기화 정책

세 종류의 시간이 존재한다.

```text
STM32 시간: stm32_time_us
Arduino 시간: arduino_time_us
PC 수신 시간: server_time_ms
```

저장과 세션 기준 시간은 `server_time_ms`를 사용한다. STM32와 Arduino 시간은 센서 간 상대 정렬과 지연 분석에 사용한다.

백엔드는 장치별로 32-bit microsecond timestamp를 unwrap한 64-bit 내부 시간을 만들 수 있어야 한다. 원본 값도 함께 보존한다.

정밀한 차체/좌석 센서 동기화가 필요하면 Arduino가 STM32 frame 수신 시점과 좌석 IMU 샘플 시점을 같이 기록하도록 향후 packet을 확장한다.

---

## 8. 보안 및 안전 요구사항

- 장치 token과 비밀값은 `.env`에 두고 저장소에 commit하지 않는다.
- Arduino가 접속하려면 Backend TCP 8000번과 UDP 탐색 8001번이 `0.0.0.0`에 bind되므로 방화벽 허용 범위를 Private network로 제한한다.
- WebSocket 메시지 크기와 수신률에 상한을 둔다.
- 입력 JSON을 신뢰하지 않고 항상 schema 검증한다.
- 프론트엔드에서 HTML로 fault/장치 문자열을 직접 삽입하지 않는다.
- 웹은 인증된 Arduino WebSocket을 통해 ACTIVE ON/OFF만 전달한다. 명령 sequence/CRC, heartbeat timeout, 통신 단절 시 OFF 래치와 STM32 안전 조건을 유지한다.
- 수동 duty나 위치 target 등 추가 원격 제어를 넣으려면 별도 인증, 물리 비상정지와 STM32 RX 경로에 대한 안전 검토가 선행돼야 한다.

---

## 9. 개발 순서

1. `shared/telemetry.schema.json`과 예제 JSON 작성
2. 50 Hz 가상 텔레메트리 simulator 작성
3. Backend device WebSocket과 schema 검증 구현
4. Backend live broadcast와 연결 timeout 구현
5. Frontend 연결 상태와 최신값 카드 구현
6. 실시간 IMU/모터 그래프 구현
7. SQLite 기록 세션과 CSV export 구현
8. 세션 재생과 분석 지표 구현
9. Arduino 다중 Wi-Fi 연결과 UDP Backend 자동 탐색
10. Arduino 실제 Wi-Fi/WebSocket 송신 연결
11. 장시간 안정성 및 packet loss 시험

Arduino 코드가 준비되기 전에도 simulator를 사용하여 백엔드와 프론트엔드를 독립적으로 개발할 수 있어야 한다.

---

## 10. 인수 테스트 기준

### 데이터 수신

- simulator가 50 Hz로 10분간 송신해도 Backend가 종료되지 않는다.
- 배열 길이 오류, 잘못된 enum, NaN, 잘못된 JSON을 보내도 정상 연결에 영향을 주지 않는다.
- sequence gap이 packet loss로 계산된다.
- timestamp wrap과 장치 재부팅을 처리한다.

### 연결 상태

- 마지막 수신 후 200 ms부터 지연 경고가 표시된다.
- 500 ms를 넘으면 연결 끊김으로 표시된다.
- 다시 수신하면 자동 복구된다.
- 노트북 IP가 바뀌어도 UDP 탐색 후 새 WebSocket 주소로 자동 연결된다.

### 프론트엔드

- state/mode/fault가 사람이 읽을 수 있는 이름으로 표시된다.
- 네 모터가 항상 FL/FR/RL/RR 순서로 표시된다.
- 모터 duty는 STM32 `applied_command`와 같은 인덱스·부호·값으로 표시된다.
- 시퀀스 시험 중 개별 단계에서는 선택된 한 채널만 `+0.30`, 대각선 단계에서는 해당 두 채널만 `-0.30`으로 표시되고 나머지는 0/COAST로 표시된다.
- 엔코더 count/speed가 비현실적으로 커도 프론트엔드가 숨기거나 clamp하지 않고 STM32 원본값을 표시해 결선·입력 노이즈 진단에 사용한다.
- `null` 데이터가 0으로 표시되지 않는다.
- 50 Hz 입력 중에도 그래프와 UI 조작이 원활하다.
- 연결이 끊긴 그래프 구간에 gap이 표시된다.

### 기록

- 기록 시작과 정지가 명확히 동작한다.
- Backend 재시작 후에도 완료된 세션을 조회할 수 있다.
- CSV에 server/Arduino/STM32 시간과 모든 센서·모터 필드가 포함된다.
- 10분 이상 세션을 재생할 수 있다.

### 안전

- 웹 UI와 Backend에 STM32 arm/duty/target 송신 경로가 존재하지 않는다.
- FAULT 상태와 연결 끊김이 다른 상태보다 눈에 띄게 표시된다.

---

## 11. 1차 구현 범위에서 제외할 항목

- 웹 기반 수동 duty/위치 target 원격 제어
- STM32 firmware update
- 클라우드 배포 및 외부 인터넷 공개
- 사용자 계정과 다중 사용자 권한
- 복수 유모차 동시 제어
- 검증되지 않은 자세 추정값 생성
- 기구 치수 확정 전 mm 단위 변환
- AI 기반 진동 제어 또는 자동 gain 튜닝

이 항목들은 실시간 모니터링, 저장, 재생 기능이 안정화된 뒤 별도 단계로 진행한다.

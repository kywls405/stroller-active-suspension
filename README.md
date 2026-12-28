# IMU 기반 액티브 서스펜션 유모차

STM32F405의 차체 자세 제어, Arduino UNO R4 WiFi의 좌석 계측·통신, 웹 텔레메트리를 결합한 캡스톤 프로젝트입니다. 실제 하드웨어는 24 V DC 기어모터 4개와 BTS7960 드라이버를 사용합니다.

[![실제 제작한 프로토타입입니다. 제출 시연 영상의 장치 사진을 사용했습니다](docs/images/prototype.webp)](docs/images/prototype.webp)

*실제 제작한 프로토타입입니다. 제출 시연 영상의 장치 사진을 사용했습니다.*

[시연 영상](Display_Video.mp4) · [최종 제어 문서](docs/STM32_FINAL_CONTROL.md) · [회로 기록](#회로와-기록)

> 최종 소스 기준: **2026-10-02 / final-pd-v8.4**. 마지막 합의된 제어값을 제출용 기본값으로 확정했습니다. 이는 실기 안정성·승차 안전·진동 저감 성능을 검증했다는 뜻이 아닙니다.

## 제출 자료

- [Display_Video — 시연 영상 보기/다운로드](Display_Video.mp4)
- [최종 제출 보고서 PDF](<IMU 기반 액티브 서스펜션 유모차의 진동 저감 및 자세 안정화 시스템.pdf>)
- [최종 STM32 제어 로직·파라미터·기동 절차](docs/STM32_FINAL_CONTROL.md)

영상과 PDF는 저장소에 원본으로 포함합니다. PDF는 GitHub 파일 페이지에서 확인할 수 있고, 영상은 파일 페이지의 Raw/Download로 재생·다운로드할 수 있습니다. 발표 원본 PPTX, 운영 비밀값, 원시 센서 로그·DB 및 빌드 산출물은 공개 대상에서 제외합니다. 제출 자료와 최신 구현 설명이 다르면 아래 소스·제어 문서를 기준으로 판단합니다.

## 시스템 구성

```mermaid
flowchart LR
    CH["차체 GY-521 / MPU6050"] --> STM["STM32F405RGT6\n차체 roll/pitch PD"]
    ENC["AB 엔코더 ×4\n진단 전용"] -.-> STM
    STM --> DRV["BTS7960 ×4"]
    DRV --> MOT["24 V 기어모터 ×4\n동시에 최대 2개"]
    SEAT["좌석 GY-521 / MPU6050"] --> UNO["Arduino UNO R4 WiFi\n계측·통신 게이트웨이"]
    STM <-->|"UART 115200 bps / CRC16"| UNO
    UNO <-->|"Wi-Fi WebSocket"| WEB["FastAPI / SQLite / React\n텔레메트리·ACTIVE ON/OFF"]
```

| 항목 | 구현 |
|---|---|
| 제어 MCU | STM32F405RGT6 Black Board |
| 통신·좌석 계측 | Arduino UNO R4 WiFi |
| 센서 | 차체·좌석 MPU6050 / GY-521 |
| 액추에이터 | CHP-42GP-775ABHL DC 24 V, 감속비 i67, FL·FR·RL·RR |
| 드라이버 | BTS7960 4개, 양방향 PWM 20 kHz, 채널별 EN |
| 피드백 | **차체 IMU만** roll/pitch 제어에 사용; 좌석 IMU는 모니터링 |
| 엔코더 | 타이머 x4 계측·진단만 사용. 15/17 PPR 및 신호 신뢰성 미확정 |
| 웹 | 명시적 ACTIVE ON/OFF 전달, 상태·duty/EN·IMU 표시 및 세션 기록 |

## 최종 제어 로직

기본 빌드는 `MOTOR_STANDALONE_CYCLE_MODE=0`, `MOTOR_OFF_CYCLE_MODE=0`, `BODY_WEB_PD_MODE=1`입니다. **배터리 연결이나 웹 OFF로 모터를 자동 반복 구동하지 않습니다.**

1. 전원 인가 → GPIO/PWM·엔코더·UART·차체 IMU·스케줄러 초기화, 모든 모터 OFF.
2. 차체를 중립·정지 상태로 유지하며 약 5초 자동 보정. 기준 자세는 부팅 때 잡고 ON마다 다시 보정하지 않습니다.
3. 보정 준비 후 새 명시적 **OFF → ACTIVE ON**으로 제어를 시작합니다. 부팅 전부터 유지된 ON은 재기동 권한이 아닙니다. TTL 시작 명령은 필요 없습니다.
4. 차체 roll/pitch 오차와 필터링한 각속도로 `u = -Kp·e - Kd·ω`를 계산합니다. P 항에서는 정지 범위를 제외합니다.
5. 기록된 응답 방향에 가장 잘 맞는 **FL+RR 또는 FR+RL** 한 페어를 선택합니다. 구동 크기는 ±40%, 요청 시간은 PD 요구에 따라 150~180 ms입니다. 회전량·토크 피드백 제어는 아닙니다.
6. 펄스 종료 후 최소 1.5초 OFF. 다음 출력도 자세/명령 freshness·휴지·누적 예산·응답 보호를 통과해야 합니다. 웹 OFF나 고장에는 즉시 PWM 0·EN LOW로 종료합니다.

### 확정한 마지막 파라미터

| 항목 | 최종 기본값 |
|---|---|
| Kp / Kd | **3.0 / 0.15** |
| roll·pitch 시작 | **0.4° 이상, 250 ms 지속** |
| 정상 정지 | **두 축 모두 0.15° 이하 + 2°/s 이하** |
| 빠른 각속도 시작 | 원시·필터 값 모두 8°/s 이상, 50 ms 지속 |
| 각속도 필터 / 요구 상한 | 80 ms / 8°/s |
| 모터 출력 | ±40%, 대각선 한 페어, 동시에 최대 2개 |
| 펄스 요청 / 강제 휴지 | 150~180 ms / 실제 OFF 이후 1,500 ms |
| 10초 rolling 예산 | 최대 2회, 예약 ON 합 최대 360 ms; OFF/ON으로 초기화하지 않음 |
| 응답 보호 | 각도 악화 0.5°·250 ms, 2회 후 개선량 0.2° 미만, 사건 최대 3회 |
| 입력 freshness | 차체·foreground 30 ms, UART 명령 500 ms |
| 자세·각속도 상한 | 기준 대비 8° / 60°/s |
| 워치독 | IWDG /32, reload 249; nominal 약 250 ms, 실제 LSI 편차 있음 |

150 ms는 요청 하한이지 강제 유지 시간이나 회전량 보장이 아닙니다. quiet/OFF/방향 변경/고장에는 더 일찍 종료할 수 있습니다. 보호 정지 뒤 held ON만으로 자동 재시작하지 않습니다. 자세한 사유·상태·복구 절차는 [최종 제어 문서](docs/STM32_FINAL_CONTROL.md)를 따릅니다.

## 빌드와 실행

1. **모터 배터리를 분리**한 상태로 STM32CubeIDE에서 `2026_Capstone/` 프로젝트를 가져오거나 Refresh → Clean/Build → 업로드합니다.
2. 배터리 연결 후 차체를 중립으로 약 5초 유지하고 보정 준비 상태를 확인합니다.
3. 기존 Arduino·백엔드·대시보드가 연결된 상태에서 **OFF → ON**을 누릅니다. OFF는 실제 정지입니다.
4. 종료는 웹 OFF 또는 배터리 분리입니다. 웹/무선 소프트웨어는 물리 비상정지를 대체하지 않습니다.

이번 최종화는 Arduino·웹의 wire schema나 핀맵을 변경하지 않습니다. 운영 Wi-Fi 암호와 장치 토큰은 로컬 설정으로 관리하며 Git에 넣지 않습니다. UART freshness가 필요한 최종 모드와 달리, 이전 배터리 자동 왕복은 [별도 벤치 빌드](docs/STM32_MOTOR_CYCLE.md)로만 남습니다.

## 프로젝트 구성

```text
2026_Capstone/     STM32CubeIDE 프로젝트, HAL/FatFs, 최종 제어 소스
arduino/           UNO R4 WiFi 게이트웨이와 설정 예제
web/               FastAPI 백엔드와 React 대시보드
tools/             모의 회귀 검사·텔레메트리 분석 도구
docs/              최종 제어·통신·프로젝트 문서와 회로 이미지
backups/           v8.4 제어 원본 snapshot (SHA-256 manifest)
Display_Video.mp4  제출 시연 영상
*.pdf             최종 제출 보고서
```

주요 소스: [설정](2026_Capstone/Inc/app_config.h), [초기화·스케줄러](2026_Capstone/Src/app_main.c), [PD 계산](2026_Capstone/Src/body_pd.c), [운영 상태 머신](2026_Capstone/Src/commissioning.c), [모터 출력·IRQ 보호](2026_Capstone/Src/motor.c), [Arduino](arduino/RideLabTelemetry/RideLabTelemetry.ino), [웹 안내](web/README.md).

## 검증 범위와 한계

실제 C 소스를 사용한 mock GPIO/timer/clock 검사는 기동/정지·시작 문턱·펄스 deadline·휴지/예산·통신 timeout·응답 보호를 확인합니다. 소스·snapshot 검사와 ARM 문법/경고 검사를 함께 수행합니다. **이 검사는 실기 PWM·전류·전원 레일·기구 이동·폐루프 안정성을 증명하지 않습니다.** 최종 소스의 실제 업로드와 반복 OFF/ON 성능 시험은 별도입니다.

- 엔코더 기반 내부 위치/속도 폐루프, heave 제어, 절대 위치·끝단 자동 차단, 실측 전류·24 V 보호는 구현/검증되지 않았습니다.
- 응답 계수는 과거 무부하 유한 시험의 평균 자세 변화이며 정확한 plant/모터 속도 식별값이 아닙니다.
- 구동 중 MCU breakpoint/일시정지는 금지합니다. CPU가 정지하면 소프트웨어 tick 기반 종료를 보장할 수 없습니다.
- 무인·승차·제품 안전 인증 또는 정량 진동 저감 성능을 주장하지 않습니다.

## 회로와 기록

![KiCad 전체 계층 회로도](docs/images/kicad/png/Capstone_Schematic.png)

[전원 입력](docs/images/kicad/png/Capstone_Schematic-01_POWER_INPUT.png) · [전원 레일](docs/images/kicad/png/Capstone_Schematic-02_POWER_RAILS.png) · [모터 드라이버](docs/images/kicad/png/Capstone_Schematic-03_MOTOR_DRIVERS.png) · [STM32·엔코더](docs/images/kicad/png/Capstone_Schematic-04_STM32.png) · [좌석 IMU·Arduino](docs/images/kicad/png/Capstone_Schematic-05_SEAT_IMU_WIFI.png)

이미지는 설계 기록이며 실제 배선·승차 안전의 검증 자료는 아닙니다. [과거 제어/시험 이력](docs/STM32_COMMISSIONING.md), [프로젝트 인벤토리](docs/PROJECT_INVENTORY.md), [변경 전 80개 파일 snapshot](backups/stm32-control-v8.4-offcycle-v2-20261001-161140/CONTROL_BACKUP.md)을 구분해 보관합니다.

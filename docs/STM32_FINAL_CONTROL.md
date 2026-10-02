# 최종 STM32 제어 — 2026-10-02 / final-pd-v8.4

사용자가 마지막 값을 최종 제출값으로 확정하도록 요청해 v8.4의 차체 PD 설정을 기본 실행 경로로 채택했다. 새로운 물리 시험으로 식별·튜닝한 값은 아니다. 원본 제어 snapshot은 수정하지 않는다.

## 빌드 profile

- `MOTOR_STANDALONE_CYCLE_MODE=0`, `MOTOR_OFF_CYCLE_MODE=0`: 부팅/웹 OFF는 전 모터 정지.
- `COMMISSIONING_MODE=1`, `IMU_PD_SHADOW_MODE=1`, `BODY_WEB_PD_MODE=1`: 운영 스케줄러/추정기와 전용 웹 PD owner 사용. 일반 manual 출력은 잠긴다.
- `BODY_AUTO_START=0`: 부팅 후 자동 구동 금지. 새 명시적 OFF → ON 필요.
- response/단발 feedback/RL/6단계 시험 mode는 모두 0. TTL 시작 명령은 필요 없다.
- 부팅 marker: `firmware=2026-10-02-final-pd-v8.4`, `#RELEASE,profile=CHASSIS_PD`, `web_OFF_stops=1`.

배터리 자동 왕복과 OFF 왕복은 소스에 남아 있는 **선택적 벤치 빌드**다. 기본 최종 빌드에서 실행하지 않는다. 이 문서의 OFF 정지 의미는 위 두 시험 mode가 모두 0일 때에만 해당한다.

## 초기화와 기동

`main.c`는 RCC reset 원인 저장 → HAL/clock/GPIO/DMA/timers/UART 초기화 → `App_Init()` → IWDG 시작 → `App_Task()` 반복 순서다. `app_main.c`는 motor PWM·엔코더 타이머·control 상태·차체 MPU6050·UART·스케줄러/commissioning/IMU 추정기를 초기화한다. 오류 때 출력은 OFF다. 엔코더는 진단으로 읽되 noisy delta는 PD 위치 피드백으로 쓰지 않는다.

차체만 새 표본으로 약 5초 정지 보정한다. 좌석 IMU·Wi-Fi는 이 보정의 필수 입력이 아니다. 보정 중엔 구동하지 않고, 준비 이후 웹 명시적 OFF → ON을 수신해야 차체 PD owner가 활성화된다. ON은 기준 자세를 다시 영점으로 만들지 않는다. `state=3,mode=2`는 제어 활성 상태이며 항상 모터 ON이라는 뜻이 아니다.

정상 OFF는 즉시 EN LOW/PWM 0이다. held ON, 기본 AUTO, reset 전 ON, 보호 정지 후 ON heartbeat만으로 재기동하지 않는다. 통신 timeout `0x2000`만 새 유효 OFF/출력 OFF 조건에서 선택적으로 해제하고 이후 새 ON을 요구한다. 다른 fault는 무조건 지우지 않는다.

## 제어 계산

차체 공통축 roll/pitch 오차 `e = pose - reference`, 필터 각속도 `ω`로 계산한다.

```text
e_control = sign(e) * max(abs(e) - 0.15°, 0)
u = clamp(-3.0 * e_control - 0.15 * filtered_rate, -8, +8) [°/s demand]
```

roll/pitch 시작은 0.4°를 250 ms 지속하거나 원시·필터 각속도 8°/s를 50 ms 함께 지속할 때다. 정지는 두 축 모두 0.15°·2°/s 이내다. gyro 80 ms 필터, 페어 점수 1.5배 전환 히스테리시스를 적용한다.

과거 무부하 응답 방향 계수 `(roll,pitch)`는 FL+RR `(13.770,12.010)`, FR+RL `(3.052,-1.958)`이다. PD 요구에 가장 잘 정렬된 대각선 한 페어만 선택한다. 계수 단위는 평균 자세 변화 / 요청 duty-second이고 정확한 모터 속도·회전량·plant 식별값이 아니다.

출력은 ±40% 고정 기동 pulse이고 projected demand 크기로 150~180 ms를 요청한다. 방향 문턱은 0.005다. 자세/rate가 quiet가 되거나 OFF/페어·방향 변경/고장이 생기면 하한 전에 종료할 수 있다. 차체 IMU를 통한 외부 자세 피드백이며, 모터 회전량/속도/힘에 대한 내부 폐루프는 아니다. 좌석 IMU·엔코더는 제어 피드백에서 제외하며 heave는 OFF다.

## 보호와 복구

- 동시에 최대 2개; FL+RR 또는 FR+RL만 적용.
- pulse deadline은 IRQ tick에서 관리, 반복 heartbeat로 연장하지 않음.
- 실제 출력 OFF 뒤 최소 1,500 ms 휴지.
- 10초 rolling 예산 최대 2회/예약 ON 360 ms. 조기 종료도 환급하지 않고 OFF/ON·새 owner·quiet로 초기화하지 않음.
- 응답 악화: 구동 전 각도 norm보다 0.5° 증가를 250 ms 지속하면 정지. 확인 중 추가 출력 없음.
- 2회 뒤 지표 개선 0.2° 미만, 한 사건 3회 상한에도 정지. 외부 손동작과 구동 효과를 분리해 식별하는 기능은 아님.
- 차체/foreground 30 ms, 명령 500 ms freshness. 기준 대비 8°/60°/s 상한.
- IWDG /32·reload 249, LSI 32 kHz 기준 nominal 약 250 ms. reset 후 새 OFF→ON 필요.
- `DRIVE_BUDGET`, `BODY_ERROR_GROWING`, `BODY_ERROR_NOT_REDUCING` 등 보호 정지를 자동 재시도하지 않음. 출력 OFF/정지 원인 확인 후 새 OFF→ON 및 남은 휴지·예산을 검사.

세부 TTL/read-only snapshot/stop reason은 [과거 v8 제어 이력](STM32_COMMISSIONING.md)에 있다. 그 문서의 OFF 반복 절차는 역사적 선택 profile 설명이며 현재 최종 기본값이 아니다. `diag web gains`는 OFF/idle에서만 사용하는 정비용 명령이고 이번 확정값을 바꾸는 데 사용하지 않았다.

## 사용자 업로드 절차

1. 배터리 분리 상태에서 STM32CubeIDE Refresh → Clean/Build → 업로드.
2. 전원 연결 후 중립·정지 약 5초 유지, 보정 READY와 fault 확인.
3. 기존 Arduino/백엔드/대시보드 연결 확인 후 OFF → ACTIVE ON.
4. 작은 정지 범위 때문에 잘못된 기준 중립도 요구가 될 수 있음. 전원이 흔들리거나 끝단 접근/지속 누적이 있으면 OFF 후 배터리 분리.
5. 실제 동작 시험은 무부하·구동 범위 밖에서 감시. MCU를 breakpoint/일시정지할 때는 모터 전원을 먼저 분리.

이 작업은 flash/실제 구동 명령/서비스 재시작을 수행하지 않는다. 코드 검사와 실제 검증은 별개다. 끝단 자동 차단·실측 전류/24V 감시·엔코더 위치 폐루프·승차 안전은 없다.

## 검증 항목

real driver/PD/commissioning/UART 소스를 사용하는 mock 회귀로 default OFF 무출력·held ON 차단·차체 단독 보정·0.4°/0.15° 문턱·150~180 ms·휴지/rolling 예산·timeout/악화/무응답·tick wrap을 확인한다. standalone/OFF-cycle는 별도 opt-in 정의로 회귀한다. ARM 문법/경고 및 Python source/snapshot 검사도 실행한다. 전체 CubeIDE link/flash, 최종 하드웨어 반복 성능, 전류/전원/기구 이동·승차 안전은 별도 미검증이다.

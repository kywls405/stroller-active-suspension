# STM32 과거 제어·시험 이력 — 2026-10-01 v8.4 / OFFCYCLE v2

2026-10-02 최종 기본 설정은 **차체 PD / 웹 OFF 정지**다. 마지막 v8.4 제어값을 채택하고 `MOTOR_STANDALONE_CYCLE_MODE=0`, `MOTOR_OFF_CYCLE_MODE=0`으로 확정했다. 현재 기동/정지는 [STM32_FINAL_CONTROL.md](STM32_FINAL_CONTROL.md)를 따른다. 아래 내용은 당시 OFFCYCLE 선택 profile·실기 이력을 보존한 기록이며 **OFF 반복은 현재 기본값이 아니다**. 배터리 자동 왕복은 [STM32_MOTOR_CYCLE.md](STM32_MOTOR_CYCLE.md)의 opt-in bench profile이다. 변경 전 파일은 [제어 코드 snapshot](../backups/stm32-control-v8.4-offcycle-v2-20261001-161140/CONTROL_BACKUP.md)에 보존한다.

## OFF 반복 구동 — 보관한 제어 profile의 설정

사용자 요청으로 **STM32만** 수정했다. Arduino·Backend·frontend·UART/JSON schema는 유지한다. ON PD의 게인, 시작/정지 기준, 출력 길이, rolling 예산과 보호는 변경하지 않는다. 별도 `MOTOR_OFF_CYCLE_MODE=1` owner가 OFF 구동을 담당하며 TTL response 모드를 활성화하거나 일반 manual API 잠금을 해제하지 않는다.

**중요: 이제 웹 `정지 / OFF` 버튼과 ACTIVE OFF는 정지가 아니라 반복 구동 선택이다.** UI 문구는 수정하지 않았다. 끝단 자동 차단/신뢰할 위치 피드백이 없으므로 equal-time 왕복도 복귀 위치를 보장하지 않는다. 무부하·구동 범위에 사람이 없는 상태에서 감시하며, 배터리를 분리할 수 있어야 한다. 웹 종료/연결 단절로 정지를 기대하지 않는다.

순서는 `FL CCW 200 ms → OFF 5초 → FL CW 200 ms → OFF 5초 → FR … → RL … → RR … → FL 반복`이다. 출력은 양방향 40%, 한 번에 한 모터만 허용한다. 기존 +출력 네 모터가 모두 반시계였다는 사용자 관찰과 현 PWM sign을 적용한 명칭이며 실제 회전 방향을 이번 코드로 다시 측정한 것은 아니다. 최초 OFF 선택 뒤에도 5초 출력 OFF로 대기한다. 모든 5초 대기는 **실제 EN/PWM OFF 완료 시각 뒤**부터 측정한다. pulse는 독립 IRQ에서 200 ms에 종료하고 heartbeat/반복 호출로 연장되지 않으며, 이상/정지는 200 ms 전에도 취소한다. 정상 8펄스 한 바퀴는 구동 1.6초 + 휴지 40초로 약 41.6초이며 전환/스케줄 지연은 별도다.

기동 조건은 부팅 이후 modern 기본 프레임 `override=0`을 먼저 관찰하고 이후 **명시적 웹 OFF**를 수신하는 것이다. 두 MCU가 함께 배터리로 켜지는 현재 구조에서 중립 5초 정지 보정을 마친 후 웹 `정지 / OFF`를 누르고 ON은 누르지 않는다. 기본/구형 OFF나 STM32만 reset한 뒤 남아 있는 기존 명시적 OFF로는 반복하지 않는다. `diag offcycle status`의 `boot_default_seen=1`, `enabled=1`, `rest_ms`로 대기를 확인한다.

**v2 변경:** 기존 OFFCYCLE v1은 명령 검증 실패를 모두 `reason=3` 종료/재시작 금지로 처리했다. v2는 유효한 modern 명시적 OFF의 **나이가 500 ms를 넘는 경우만 PWM OFF 일시 대기**로 구분한다. 명시적 OFF가 1초 이상 연속 신선하고 실제 출력 종료 뒤 최소 5초가 지난 경우에만 이어간다. 복구 자격 확인 자체는 출력하지 않으며 다음 foreground에서 명령을 다시 읽고 구동한다. IRQ에서 짧은 재단절도 복구 시간을 초기화한다. 신선한 프레임 한 번만 수신하거나 heartbeat를 갱신하는 것으로 PWM이 재개되지 않는다.

중간에 취소된 펄스는 소프트웨어 경과 시간을 요청 200 ms에서 차감하고 **같은 모터·같은 방향의 남은 시간만** 실행한다. 예를 들어 50 ms 후 통신 지연으로 중지했다면 5초 이상의 휴지/통신 복구 뒤 나머지 150 ms를 실행하고, 다시 5초 뒤 반대 방향으로 넘어간다. 방향당 누적 요청 200 ms가 완료된 경우만 다음 step으로 진행한다. `pulses`는 수락된 구동 구간 수여서 중단/복구가 있으면 한 바퀴에 8보다 많아질 수 있으며 `step`/`cycles`는 완료된 방향/바퀴를 나타낸다. 이는 회전량/복귀 위치/실제 토크를 측정한 것이 아니다.

`diag stop`, `diag offcycle stop`, 일반 motor stop/emergency stop, 차체/foreground stale(30 ms), blocking fault, 보정 epoch 변경 및 8°/60°/s 초과, 명령 유효성/override 소실·구형 protocol·Arduino reboot는 출력 종료/반복 금지를 유지한다. 보호/TTL 정지 뒤 OFF heartbeat만으로는 재시작하지 않으며 원인 확인 후 두 MCU 전원을 함께 다시 켜야 한다. ON을 선택하면 실행 중 또는 대기 중인 OFF owner를 즉시 취소하고 정상 PD 경로로 넘기되 직전 실제 출력 종료 뒤 기존 PD 최소 휴지는 유지한다. Arduino reboot/ON/override 소실은 CRC 검증 뒤 UART RX IRQ에서도 owner를 취소한다. IWDG와 shadow lock은 유지한다. ON PD의 명령 타임아웃/복구 경로는 변경하지 않았다.

현 Arduino는 웹 연결이 끊겨도 `override=1,active=0` UART를 계속 보낼 수 있어 **웹 단절과 정상 OFF를 STM32에서 구별할 수 없다**. 따라서 정상 정지 수단은 **배터리 분리 또는 TTL `diag stop`**이다. 별도 웹 STOP을 만들려면 추후 전체 command 경로를 수정해야 한다.

관찰은 `#OFFCYCLE,config/status/link/started/pulse_start/pulse_end/paused/resumed/stopped`, `g_off_cycle`과 D/E/C/S 원시 기록을 사용한다. `diag offcycle status`는 세션 상태와 link 상태 두 줄을 출력한다. `paused=1,enabled=1,blocked=0`은 통신 대기이고 `blocked=1`은 자동 복구하지 않는 정지다. `command_flags`는 bit 0 유효·bit 1 modern·bit 2 명시적 override·bit 3 ON이며 명시적 OFF는 7이다. 명령 나이/flags는 최근 task snapshot 또는 종료를 결정한 snapshot이고, `last_trigger_age_ms`/`paused.trigger_age_ms`는 IRQ가 처음 대기시킨 시점의 나이다. 종료 로그는 cause·driver reason·fault·미완료 시간도 기록한다.

START/END의 EN latch/input·timer CCR/ARR·출력 gate 레지스터는 별도 `#OFFCYCLE,output/pwm,diag=1`로 기록한다. 기존 bounded RAM queue를 공유하지만 OFF 기록은 `#WEBPD`로 표시하지 않고 ON PD 예산에도 합산하지 않는다. UART formatting은 모든 실제 출력이 OFF일 때만 수행하며 overflow 시 기록을 잃을 수 있다. phase 14는 OFF 벤치이며 A/WEBPD 분석 기준은 ON PD 전용이다. `pulse_end.elapsed_ms`는 소프트웨어 tick이지 물리 회전량/전압/전류 계측이 아니다.

이번 로컬 검사는 순서 2바퀴·한 모터 한정·200 ms deadline·양 방향 및 RR→FL 5초·통신 지연 대기/잔여 시간 재개·IRQ 재단절/EN 준비 중 타임아웃·명시적 정지/고장 중 복구 금지·ON preemption·UART CRC/metadata/reboot·재기동 금지/tick wrap을 모의 검증했다. 상태 머신 4설정, PD/IMU/UART/IWDG 모의 회귀, ARM GCC 9소스×4설정 문법/경고 및 Python 62개 통과. CubeIDE 전체 link/flash와 실제 구동은 수행하지 않았다.

## 변경 이유와 범위

이하 v8 PD 설명의 출력 시간·게인·예산은 **ACTIVE ON** 경로에 해당한다. OFF 반복은 위의 별도 설정/절차를 따른다. v5~v8 실기 수치는 변경 이력이며 이번 OFF 반복의 실기 검증을 대신하지 않는다.

사용자는 v7 ACTIVE에서 과도한 자세 보정과 지속적인 모터 구동, 전원 레일 불안정을 보고했다. 전압/전류 계측으로 원인을 확정한 것은 아니다. 소스에서 좁은 정지 범위(0.15°/0.5°/s), 작은 요구에도 최소 40% 적용, 연속/누적 시간 제한 부재, 전환 코스트 10 ms를 확인했다. v8은 이 운영 경로를 **출력 OFF가 기본인 보호 펄스 PD**로 바꾼다. 이전에 요청했던 배터리 연결 후 자동 출력은 이번 보호 변경으로 비활성화했다.

모터가 기울이는 대상은 차체라고 사용자가 확인했다. 차체 IMU 기반 PD를 유지하고 좌석은 보고용이다. 이 확인은 실제 모터 출력 부호·응답·폐루프 안정성을 검증한 결과가 아니다. 순수 수직 들어올림만으로는 롤·피치 외란이 보장되지 않으며 현재 heave 제어는 OFF다.

v8 실기에서 자동 차체 보정 500개 표본, 웹 ACTIVE `state=3,mode=2`, 정지 상태의 출력/구동 횟수 0을 확인했다. 사용자가 RL/RR 방향으로 번갈아 기울인 20초 수집은 409개 A 표본, 최대 롤 오차 1.20°·피치 1.34°, 필터 각속도 절댓값 최대 약 3.11°/s였고 모터 pulse는 0이었다. 단일 축·단일 방향의 모터 응답 시험은 아니며 이전 2°/150 ms 기준 아래였다. 사용자가 더 크게 누르기 어렵다고 알려 **v8.1은 1°/250 ms로만 시작 조건을 변경**한다. 0.75° 정지 범위, 게인, rate 경로, 출력/휴지/예산/응답 보호는 유지한다. 짧은 “틱”을 무조건 출력으로 연결하거나 이 데이터로 게인을 확정하지 않는다.

v8.1 다음 실기 수집에서는 FL+RR 두 번/FR+RL 한 번, 각각 −40%·20 ms **요청**이 기록됐고 네 번째 시작은 `DRIVE_BUDGET`으로 차단됐다. 사용자는 실제 모터 움직임이 전혀 없었다고 확인했다. 수집 중 FR/RL의 소프트웨어 출력 상태 −400 permille/EN ON 표본 한 개가 있었지만, 실제 핀 파형·24V·전류·출력 지속시간을 계측한 것은 아니다. 당시의 IMU 변화로 보정 효과나 게인을 확정하지 않는다. 이후 웹 OFF·MCU 출력 OFF를 조회했다.

**기존 진단 추가판 `v8.1 / web_pulse_diag=1`은 당시 제어 파라미터를 변경하지 않았다.** 펄스가 짧았을 가능성과 조기 취소/출력 경로 문제를 구분하기 위한 기록만 추가했다. 당시 최소 펄스 20 ms, 최대 80 ms, ±40%, 게인, 휴지/예산/응답 보호 및 시작/정지 조건은 유지했다.

이후 20초 실기 수집에서 FL+RR −40% 요청 3회는 소프트웨어 tick 기준 20 ms를 모두 채우고 `DEADLINE`으로 끝났다. START LPWM CCR=3360/ARR=8399·EN mask=9, END CCR/EN=0, 차체 sample age 4 ms·명령 age 최대 241 ms·CRC 오류 0이었다. 최대 피치 오차 1.437°였으나 사용자는 모터 움직임과 밀어내는 느낌이 전혀 없었다고 보고했다. 네 번째 요청은 `DRIVE_BUDGET`으로 정지했고 종료 OFF를 확인했다. 후속 조회의 UART 오류/Backend 조회 timeout은 별도 관찰이며, 이 기록으로 전원 계측·실제 PWM 파형·기동 부족 원인·PD 효과를 확정하지 않는다.

과거 **v8.2 / revision=2는 최소 요청 시간만 20→60 ms로 변경**했다. 기존 산식을 60~80 ms로 clamp하고 나머지 보호는 유지했다. 이후 사용자는 실제 모터가 돌지만 움직임이 굉장히 미세하다고 보고했다. TTL에서 1회 구동 뒤 `BODY_ERROR_GROWING` 정지를 확인했으며 사용자는 차체 한쪽을 들어올렸다고 설명했다. 실제 펄스 종료 시간과 모터가 오차를 악화시켰는지는 확보한 기록으로 확정할 수 없다. 한쪽 들어올림은 롤·피치 외란이지만 계속 들어올린 변화와 구동 효과가 섞인다.

과거 **v8.3 / revision=3은 40%·100~120 ms 요청, 시작 0.8°/250 ms, 10초 최대 2회/예약 ON 240 ms를 반영**했다. 게인·응답 계수·정지 0.75°·800 ms 휴지·통신/절대 각도 보호를 유지했다. 정지 deadband를 P 항에서 제외하는 계산과 0.8° 시작을 함께 만족시키도록 방향 결정 문턱을 0.03→0.005로 조정했다. 이는 PWM 세기 변경이 아니며 모의 검사에서 정지 상태의 ±0.8° 롤/피치가 250 ms 뒤 실제 펄스 요구를 만들었다.

`BODY_ERROR_GROWING`은 각속도 항을 제외한 각도 오차 norm이 직전 pulse 시작보다 **0.5° 초과 증가한 상태가 250 ms 연속**일 때 확정한다. 확인 중에는 센서/heartbeat만 갱신하고 추가 pulse는 내보내지 않는다. 짧은 증가/quiet/OFF는 확인을 취소하며 절대 각도·rate·freshness 보호는 기다리지 않고 정지한다. 지속적인 외부 들어올림도 이 기준을 만족시킬 수 있으므로 오검출을 모두 없애거나 외란과 잘못된 출력 부호를 식별한 기능은 아니다.

v8.3 로그 `captures/stm32-diag-20261001-124518-953.log`의 ON run=2 약 43초/857개 A 표본은 롤 오차 0.449~0.500°·피치 0.286~0.329°로 0.8° 문턱 미만이었고 요청/적용 출력 모두 0이었다. 사용자의 누름 시점을 별도 동기화하지 않아 특정 RL/RR 동작의 최대값으로 단정하지 않는다. 추가 수집 `captures/stm32-diag-20261001-124702-340.log`는 MCU 시간/보정 번호가 초기화된 뒤 보정 표본 500개를 완료했지만 새 ON/A 표본은 없었다. 재시작 원인은 확정하지 않는다.

사용자는 **롤·피치 모두 시작 0.4°·정지 0.15°**와 더 긴 단발 구동을 요청했다. **v8.4 / revision=4**는 시작 250 ms·rate 경로·게인·응답 계수를 유지하고 P deadband와 quiet에 동일한 0.15°를 적용한다. 요청은 **150~180 ms**로 늘리고 실제 종료 뒤 휴지는 **1,500 ms**, 10초 최대 **2회/예약 ON 360 ms**로 맞췄다. 예산 소진 시 보호 정지는 유지하며 새 owner/OFF→ON/quiet로 예산을 지우지 않는다. 0.4°는 두 축 공통 기준이며 피치에 옛 0.8° 문턱이 남지 않는다. 작은 정지 범위는 중립 자세 변화에도 더 민감하므로 전원 연결 후 기준 중립을 유지해 보정한다.

150 ms는 요청 하한이며 강제 ON/회전량 보증이 아니다. quiet/OFF/페어·방향 전환/고장에는 더 일찍 끊는다. 소스 작성 완료와 실제 150~180 ms 응답·폐루프 튜닝·전원/승차 안정성 검증 완료는 구분한다. 이번 변경은 STM32 소스·검사·분석기·문서만이며 Arduino/Backend/frontend와 wire schema는 변경하지 않는다.

### 모터 회전량 피드백의 구현 수준

현재는 차체 IMU의 자세 오차·각속도를 외부 피드백으로 사용하되, 모터 내부 구동은 시간 기반이다. 엔코더가 신뢰되지 않아 회전량·속도·절대 위치는 제어에 사용하지 않는다. 모터 목표각/변위를 기준으로 내부 폐루프를 구성하려면 엔코더 계측/부호·환산값을 먼저 검증하고, 기구 각도→필요 변위→모터 회전량 변환, 기준 위치/이동 한계와 위치·속도 제어를 별도로 검증해야 한다. 이번 수정은 그러한 내부 폐루프나 실제 토크/힘 제어를 추가하지 않는다. 수동 기울임에 의한 IMU 변화로 모터 회전량을 대신 추정하거나 게인을 확정하지 않는다.

## 현재 보호 설정

| 항목 | v8.4 기본값/동작 |
|---|---|
| 자동 정지 보정 | 새 차체 sample로 5초, 보정 동안 출력 OFF |
| 부팅 후 구동 | 자동 시작 없음. 새 명시적 웹 OFF → ON 필요 |
| 자세 시작 기준 | 롤 또는 피치 오차 0.4° 이상을 250 ms 연속 확인 (두 축 공통) |
| 빠른 기울임 시작 | 원시/필터 각속도 모두 8°/s 이상을 50 ms 연속 확인. 단발 spike의 필터 꼬리로는 시작하지 않음 |
| 정상 정지 기준 | 두 축 모두 오차 0.15° 이하, 각속도 2°/s 이하 |
| PD | Kp=3.0(1/s), Kd=0.15, gyro 필터 80 ms, 요구 상한 8°/s |
| 오차 처리 | P 항에서 정지 범위 0.15°를 제외, 페어 전환은 점수가 1.5배 이상 좋아질 때 |
| 출력 | FL+RR 또는 FR+RL 한 페어, 최대 2개, ±40% 고정 기동 펄스 |
| 펄스 길이 | 요구 크기에 따라 150~180 ms 요청, 정지 조건에 조기 종료 가능. 반복 명령으로 deadline 연장 불가 |
| 강제 휴지 | 실제 출력 종료 후 최소 1,500 ms. 방향/페어 변경은 즉시 OFF 후 같은 휴지 적용 |
| 10초 구동 예산 | 최대 2회, 예약 ON 합 최대 360 ms. 일찍 끊어도 예약량 환급 없음 |
| 예산 보존 | OFF/ON·새 owner·quiet로 초기화하지 않음. 예약 pulse 종료부터 10초 뒤 순차 만료 |
| 응답 악화 | pulse 종료/휴지 뒤 각도 오차 norm이 시작 때보다 0.5° 초과 증가를 250 ms 연속 유지하면 정지. 확인 중 추가 출력 없음 |
| 무응답 | 2회 pulse 뒤 최초 지표보다 0.2° 이상 감소하지 않으면 정지 |
| 한 보정 사건 | 최대 3회. quiet 500 ms 후 사건만 초기화하며 10초 예산은 유지 |
| 필수 입력 보호 | 차체/foreground 30 ms, 웹 UART 명령 500 ms, 기준 대비 8°/60°/s |
| 고장 뒤 동작 | PWM 0·EN LOW 코스트, 자동 재시도 없음. 새 OFF→ON 및 남은 휴지/예산 검사 |
| 독립 워치독 | IWDG /32, reload 249, LSI 32 kHz 기준 명목 250 ms. 완료된 foreground·새 tick·IRQ unmasked에서만 refresh |

**위 수치는 실측으로 확정한 기구/전원 안전 한계가 아니라 보수적인 초기 보호값이다.** PWM 40%는 전류/토크 40% 제한이 아니다. 반복 기동에서도 큰 전류가 흐를 수 있다. 시간 제한은 절대 위치·끝단·과전류 보호를 대체하지 않는다.

시작 각도 충족은 즉시/강제 pulse를 뜻하지 않는다. 페어 배분 후 projected duty 방향 문턱 0.005와 driver 보호를 통과해야 출력한다. P/D 상쇄로 요구가 0이 될 수도 있다. 250 ms 미만의 각도 변화가 rate 경로까지 충족하지 않으면 출력하지 않는다. 들기/누르기를 더 강하게 반복해서 조건을 만들지 않는다. 짧은 동작은 웹 OFF에서 raw ring의 10 ms 표본으로 먼저 확인하며, 20 Hz live trace만으로 순간 최대값을 확정하지 않는다.

무응답 지표는 max(롤·피치 오차 norm, 0.25 s × 필터 각속도 norm)으로 D-only 동작도 포함한다. **악화 판정만은 각도 norm을 따로 사용하고 250 ms 지속을 확인**한다. 어느 쪽도 외부 움직임과 구동 효과를 분리한 plant 식별은 아니다. 검사는 pulse 종료 및 1,500 ms 휴지 이후 시작한다. IRQ가 출력 deadline을 관리하며 foreground stall은 30 ms freshness로 먼저 차단한다. IWDG는 IRQ/foreground 동시 정체에서 reset하지만 실제 timeout은 LSI 편차가 있다. reset 후 자동 출력하지 않는다. RCC reset 원인을 기록하며 option byte/BOR는 변경하지 않는다. [ST RM0090 IWDG 참고](https://www.st.com.cn/resource/en/reference_manual/dm00031020-stm32f405415-stm32f407417-stm32f427437-and-stm32f429439-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)

24V 전압·모터 전류 ADC 입력은 없고 이번 변경에도 추가하지 않았다. 워치독은 전원 레일 감시가 아니다. reset 중 EN 핀이 떠도 확실히 OFF가 되는 외부 풀다운, 실제 전원 보호/배선/기구 한계는 별도 확인해야 한다. 코스트는 기계적 자세 유지 브레이크가 아니다.

## 업로드와 기동

1. 모터 배터리를 분리한 채 사용자가 CubeIDE Refresh → 빌드/업로드한다. 새 header `Inc/app_watchdog.h`는 main에서 포함되며 새 source/build entry는 필요 없다. `body_pd.c`가 기존 빌드에 포함돼 있어야 한다.
2. 이번 변경에서는 Arduino/Backend/frontend 코드와 UART/JSON schema를 변경하지 않았다. 기존 gateway/backend/대시보드를 사용한다. 이번 수정만을 위해 Arduino 재업로드, Backend 재시작, frontend 재배포를 할 필요는 없다.
3. 전원을 켠 뒤 기준으로 삼을 중립 자세에서 차체를 5초 정지 유지한다. **배터리만 연결해도 출력이 자동 시작되지는 않는다.** 부팅 때 이미 들어오던 ON이나 기본 AUTO heartbeat로 구동하지 않는다.
4. OFF 반복 시험은 준비/전원 문제 확인 후 **정지 / OFF** 버튼을 한 번 누르고 ON은 누르지 않는다. 5초 대기 뒤 FL 반시계부터 시작한다. 기존 PD를 선택하려면 OFF 선택 후 출력 대기 중 ACTIVE ON을 누른다. 페이지 로드/상태 조회는 명령을 보내지 않는다. TTL 기동 명령은 필요 없다.
5. `state=3,mode=2`는 제어 활성이지 항상 출력 ON이라는 뜻이 아니다. 작은 자세 변화에는 출력하지 않고, 필요한 경우에만 유한 pulse를 적용한다. 응답/구동 예산 보호가 걸리면 다시 켜기 전에 원인을 확인한다. 타임아웃 복구 추가판에서는 정상적인 명시적 OFF 수신/전 출력 OFF 조건에서 `COMMAND_TIMEOUT(0x2000)`만 해제하고 새 ON을 기다린다. 다른 기존 fault는 해제하지 않으며, `0x2000`이 사라졌는지 확인한 뒤 ON을 누른다. 계속 timeout이 발생하면 반복 ON 대신 새 원인 로그를 확인한다.
6. 전원이 여전히 흔들리면 시험을 중단하고 배터리를 분리한다. 물리 비상정지·끝단·전류/전압 보호가 없는 현 상태에서 승차/유부하/무감시 운전을 승인하는 코드가 아니다. debugger CPU halt나 브레이크포인트 중 출력 보호를 가정하지 않는다.

Frontend의 `정지 / OFF` 버튼은 이번 STM32-only 설정에서 **반복 구동 시작 명령**이다. 반복을 멈출 때는 배터리 분리 또는 TTL `diag stop`을 사용한다. 네트워크 단절/브라우저 종료는 정지 수단이 아니며 웹 STOP은 아직 구현하지 않았다.

## 상태·로그와 정지 사유

```text
diag web status
diag web gains 3.0 0.15
diag web stop
```

위 명령은 선택적 조회/설정/정지용이며 기동에 필요하지 않다. gains는 idle/OFF에서만 변경한다. 새 소스는 `firmware=2026-10-01-v8.4`, `#WEBPD,status,version=8,revision=4`로 구분한다. `#WEBPD,config`에서 macro 기반 `start_mdeg=400,start_hold_ms=250,stop_mdeg=150`, `min_pulse_ms=150,max_pulse_ms=180`, `error_growth_basis=ANGLE_ONLY,error_growth_hold_ms=250,direction_deadband_milli=5`를 확인한다. ON에는 `rest_ms=1500,window_ms=10000,max_starts=2,max_on_ms=360`이 표시된다. `timeout_recovery=1`도 유지한다. `#WEBPD,safety`는 구동 수/예약 ON/휴지 잔여, `#WEBPD,response_guard`는 현재/구동 전 각도 norm·악화 확인 여부/경과 시간을 표시한다. 응답 정지 때 `#WEBPD,response_stop`에 basis·각도·rate·확인 시간을 남기고 `cause_not_identified=1`로 외란/구동 원인 미식별을 표시한다. A 24필드와 wire version은 그대로이며 새 응답 확인 필드는 Live Expressions `g_body_web`에서 볼 수 있다.

부팅 줄의 `web_pulse_diag=1`과 `#WEBPD,diagnostics,version=1`은 유지한다. RAM 기록 누락 `records_lost`와 TTL 바이트 누락 `ttl_bytes_lost`를 확인한다. 진단 record version은 1, 제어/tuning revision은 4이다.

타임아웃 복구 추가판은 부팅 줄의 `timeout_recovery=1`로 확인한다. `#WEBPD,command_timeout`은 먼저 출력을 끈 후 실패 snapshot의 `stage=ENTRY/OWNER_RECHECK`, `cause=STALE_FRAME/INVALID_COMMAND/OVERRIDE_LOST/ACTIVE_FLAG_LOST`, `t_ms/rx_ms/age_ms/limit_ms`, sequence와 valid/autonomy/override/active, 누적 수신/CRC 오류 수를 기록한다. `COMMAND_TIMEOUT`은 수신 나이뿐 아니라 명시적 override 상실에도 사용되므로 화면만으로 500 ms 수신 단절이라고 확정하지 않는다. 정상 명시적 OFF(구형 프레임의 OFF 포함)가 500 ms 이내이고 전 출력이 OFF면 해당 비트만 IRQ 잠금 안에서 해제한다. `#WEBPD,timeout_recovered`에는 나머지 fault와 `requires_fresh_ON=1`을 남긴다. held ON, 기본 AUTO, stale/무효 OFF는 해제하지 않고 새로운 ON 없이 owner/PWM을 시작하지 않는다. 복구 시 보정 기준·휴지·rolling 예산은 보존하며 500 ms timeout/출력/게인도 변경하지 않는다.

새 펄스마다 `#WEBPD,output,diag=1,stage=START/END,id=...`와 모터별 `#WEBPD,pwm`이 자동 출력된다. `id`는 부팅 이후 단조 증가하는 진단 번호이고 START/END를 연결한다. 요청 시간 `requested_ms`, driver lease 시작 `start_ms`, 관측 tick `t_ms`, 코스트 완료까지의 소프트웨어 tick 차이 `elapsed_ms`를 기록한다. END 이유는 `DEADLINE`, `ZERO_DEMAND`, `PAIR_OR_DIRECTION_CHANGE`, `EXTERNAL_STOP`, `STALE_INPUT_OR_FOREGROUND`, `BLOCKING_FAULT` 등으로 구분한다. `elapsed_ms < requested_ms`면 조기 종료다. 1 ms tick 기반 기록이지 실제 PWM ON 시간의 외부 계측은 아니다.

`en_latch`는 GPIO 출력 레지스터, `en_input`은 GPIO 입력 논리 상태이며 bit 0..3은 FL/FR/RL/RR다. `r_ready/l_ready`는 타이머 CEN·채널 CCxE·TIM1/TIM8 MOE가 설정된 모터 mask다. 각 `pwm` 줄의 `r_ccr/l_ccr`와 `r_arr/l_arr`는 실제 timer 레지스터에서 읽은 값이다. START는 출력 설정 뒤, END는 전 모터 코스트 뒤의 상태다. END에서는 CCR 0·EN 0을 기대한다. 이 값들이 정상이어도 GPIO AF/외부 배선/드라이버·모터 24V/물리 움직임을 검증한 것은 아니며 `physical_pwm_verified=0`으로 표시한다.

IRQ에서는 정지 하드웨어를 먼저 처리한 뒤 고정 크기 RAM 기록만 남긴다. 8칸 ring(사용 가능 7개), 포화 시 누락 계수를 증가시키며 정지/제어를 기다리게 하지 않는다. foreground는 전 출력 OFF 및 UART 여유 1200 byte 이상에서 호출당 한 기록만 포맷한다. START 로그가 실제 시작 뒤 늦게 출력될 수 있으므로 UART 도착 시각 대신 기록 안의 tick을 사용한다. 누락이 있으면 START/END가 모두 관측됐다고 단정하지 않는다.

| reason | 이름/의미 |
|---|---|
| 1 | WEB_OFF |
| 2 | COMMAND_TIMEOUT |
| 3 | INPUT_OR_OWNER |
| 4 | TILT_RATE_LIMIT |
| 5 | INVALID_OUTPUT |
| 6 | DRIVE_BUDGET |
| 7 | EXTERNAL_STOP |
| 8 | CALIBRATION_FAILED |
| 9 | BODY_ERROR_GROWING |
| 10 | BODY_ERROR_NOT_REDUCING |
| 11 | CORRECTION_LIMIT |

구동 예산/응답 보호를 `0x0400 INVALID_CONTROL_OUTPUT`으로 투영하지 않는다. 신규 사유는 내부 snapshot/TTL에서 구분하며 기존 16bit fault wire에 새 비트를 억지로 넣지 않았다. 보호 중에는 system FAULT 상태를 표시하되 low fault bit가 없을 수 있다. 대시보드는 이를 데이터 계약 오류로 단정하지 않고 보호 상태/로그 확인을 안내한다. 상세 reason은 기존 웹 schema에 추가되지 않았다.

`A` 24필드와 `R/D/E/C/S`, 이전 TTL `B/W/P`는 유지한다. 실제 새 pulse 시작마다 `#WEBPD,pulse,t_ms=...`를 추가하며 기다리는 요청은 시작 횟수로 세지 않는다. v8은 `guarded_body_pd_runs`, v7은 `continuous_body_pd_runs`로 구분한다. 20 Hz snapshot으로 짧은 pulse의 정확한 지속시간이나 전원 안정성을 검증할 수는 없다. 엔코더는 여전히 report-only이고 보정 기준은 RAM에 유지한다. ON으로 기준 자세를 다시 잡지 않는다.

## 확인 범위

- v8 실제 C를 사용하는 호스트 모의 테스트: 작은 각도 무출력·시작 지속/히스테리시스·gyro 필터·pulse 길이, deadline 비연장, IRQ 만료, 800 ms 휴지, OFF/ON 예산 보존, rolling 만료/tick wrap, no-response/growing-error/사건 횟수 종료, boot-held ON 차단, CRC-valid OFF/gateway reboot, IWDG 설정/상태 timeout을 검사했다.
- ARM GCC 소스 9개가 기본/웹 비활성/선택적 TTL 시험 설정에서 문법·경고 검사를 통과했다. 호스트 C 모의 PD/IMU/driver/상태 머신/UART/워치독 검사와 Python 45개(로그 분석 39, Backend 명령 소스 3, 소스 통합 3)가 통과했다. frontend 변경 컴포넌트/import의 scoped 타입 검사, 진동 5개와 제어 소스/표시 2개도 통과했다. 실행 중 3001 dashboard 읽기 조회는 연결 거부로 확인하지 못했으며 서비스는 시작/재시작하지 않았다. 전체 frontend build나 실기 E2E 검증은 아니다.
- 기존 v4 36펄스와 v5 오차 norm 0.501→0.346° / 0.694→0.566°는 과거의 유한 시험 이력이며 v8 실기 성능을 증명하지 않는다.
- v8.1 추가 검사: 모의 1.2° 피치가 250 ms 이전에는 출력하지 않고 이후 FL+RR −40%·20 ms 요구를 내는지, 0.75° 정지 범위에서 코스트하는지, 짧은 각도/gyro 신호의 필터 꼬리가 시작을 만들지 않는지 검사해 통과했다. TTL revision/config와 분석기의 v8.1 raw-only family 인식도 통과했다. 실제 C 모델·driver·상태 머신(기본/웹 OFF/선택적 TTL 기능 ON)·UART·워치독 모의 회귀, ARM GCC 9개 소스/3설정 문법·경고 검사, Python 47개(로그 분석 40, Backend 소스 3, 소스 통합 4)가 통과했다. 물리 모터 출력이나 ELF link를 실행한 검증은 아니다.
- 진단 추가판: 실제 driver 모의 테스트에서 20 ms deadline, 5 ms 요구 취소/페어 전환/외부 정지/고장, stale, tick wrap, register-readback(MOE 이상 포함), END 중복 방지, 큐 포화에서도 출력 OFF를 검사했다. 상태 머신은 20 ms 요청이 10 ms에서 `ZERO_DEMAND`로 종료되는 기록과 live pulse 중 포맷하지 않는 동작을 검사했다. 기본/웹 OFF/선택적 TTL 시험 ON 상태 머신, PD·IMU 모델/UART/워치독 모의 회귀, ARM GCC 9개 소스×3설정 문법·경고 검사, Python 48개가 통과했다. 실기 파형/최소 유효 구동 시간은 아직 확인하지 않았다.
- 타임아웃 복구 추가판: 실제 C 상태 머신 모의 검사에서 501 ms 정지와 held ON 차단, 무효/stale/AUTO OFF 거절, 정상 OFF의 0x2000 선택 해제, 비상정지/IMU/엔코더 fault 보존, 출력 ON 중 해제 거절, IRQ 상태/보정/휴지/예약 예산 보존, tick wrap, OWNER_RECHECK 중 수신 만료 로그를 확인했다. 기본/웹 OFF/선택적 TTL 시험 ON 모의 검사와 ARM GCC 9개 소스×3설정 문법·경고 검사, Python 49개가 통과했다. MCU 업로드와 실기 timeout 복구는 아직 수행하지 않았다.
- v8.2 검사: 모의 1.2° 피치에서 250 ms 지속 후 40%·60 ms 요청, 59 ms까지 유지/60 ms `DEADLINE` 종료, 10 ms `ZERO_DEMAND` 조기 종료, 작은→큰 롤 요구의 60~80 ms 가변 길이, deadline 비연장·예산/휴지·고장/타임아웃 복구 보존을 확인했다. 실제 C 상태 머신 기본/웹 OFF/선택적 TTL 시험 ON, PD·IMU 모델/UART/IWDG 모의 회귀, ARM GCC 9개 소스×3설정 문법·경고 검사, Python 49개(분석기 v8.2 family 포함)가 통과했다. 실기 v8.2 구동 검증은 아니다.
- v8.3 검사: 실제 C의 ±0.8° 롤/피치 250 ms 시작·0.79° 무출력·100/중간/120 ms 가변 요청, 100 ms deadline/10 ms 취소, 2회/예약 ON 240 ms·환급 불가, 각속도만 증가할 때 악화 미판정, 짧은 각도 악화 취소/250 ms 연속 악화 정지·확인 중 무출력·OFF/500 ms timeout/8°/60°/s 즉시 차단·tick wrap을 검사했다. 상태 머신 3설정과 PD/IMU/UART/IWDG 모의 회귀, ARM GCC 9소스×3설정 문법·경고, Python 54개가 통과했다. 분석기는 v8.3의 100~120 ms/2회와 이전 revision 한계를 구분하며 알 수 없는/모순된 한계를 안전하다고 인증하지 않는다.
- v8.4 검사: 실제 C의 ±0.4° 롤/피치 250 ms 시작·0.39° 무출력·0.15° 정지, 150/중간/180 ms 요구, 150 ms deadline/10 ms 취소, 1,500 ms 휴지·2회/예약 ON 360 ms·환급 불가, 지속 각도 악화와 OFF/timeout/절대 각도/rate 선행 차단 및 tick wrap을 검사했다. 상태 머신 3설정과 PD/IMU/UART/IWDG 모의 회귀, ARM GCC 9소스×3설정 문법·경고, Python 58개가 통과했다. 분석기는 v8.4의 150~180 ms/2회/360 ms와 이전 revision의 한계를 분리한다.
- STM32 ELF link/map/최종 CubeIDE 빌드와 업로드는 사용자 수행이다. v8.2에서 작은 움직임은 사용자 관찰됐지만 v8.4 실제 응답·전원 계측·기구 끝단·승차 성능은 미검증이다. v8.3 수집 2개는 로컬에 저장했다. 이번 수정 작업에서 MCU 업로드, 모터 구동 명령, 서비스 재시작, 파일 삭제, Git commit/push는 하지 않는다.

## v7 변경 이력

v7은 Kp 4.5/Kd 0.20, 최소 40%~최대 50% 연속 PWM과 자동 보정/구동을 사용했다. 당시 v6 예산 bit→0x0400 alias 제거와 gateway AUTO/명시적 OFF 구분을 구현했고 모의 연속출력 검사를 통과했지만, 이번 사용자의 지속 구동/전원 불안정 보고에 따라 **v8에서 연속 최소출력과 자동 시작을 폐기**했다. v7 방식으로 실행하거나 아래 과거 TTL 절차를 현재 보호 운전 절차로 사용하지 않는다.

## 아래는 v5 및 이전 시험 이력/기존 TTL 경로

아래 내용은 v5/v4 및 이전 시험 이력이다. v5 TTL Kp=4.0/Kd=0.20, ±40% 고정·가변 pulse, 1초/2펄스/200 ms 제한은 선택적 진단 기능으로만 남기고 v8 기본값은 비활성이다. 현재 v8은 부팅 후 보정만 하고 출력은 OFF다. 아래 이전 업로드/ACTIVE 잠금/유한 시험 절차를 현재 운전 절차로 사용하지 않는다.

## 이번 업로드 후 바로 할 일

1. 모터 24V를 분리하고 차체·좌석을 움직이지 않게 둔다. IMU/STM32/Arduino 전원과 텔레메트리는 유지한다. 수평이면 분석이 편하지만 약간 기울어진 정지 자세도 보정 가능하다.
2. CubeIDE Refresh → 사용자가 빌드/업로드. **새 `Src/body_pd.c`가 빌드에 포함됐는지 확인한다.** TTL의 `firmware=2026-10-01-v5`, `NORMAL_CONTROL_LOCKED_OFF`, `#FEEDBACK,enabled=1,...auto_start=0`을 확인한다. `diag feedback status`의 `version=5,max_percent=40,runtime_max_percent=40,outputs_off=1`을 확인한다. 업로드만으로 모터나 보정이 자동 시작되지 않는다.
3. `diag imu calibrate`를 보내고 **차체와 좌석 모두 5초 동안 건드리지 않는다.** `#IMUCAL,state=2`면 성공, `state=3`이면 실패다. 명령 거절 시 수신 validity/age를 확인한다. 엔코더 fault를 clear할 필요는 없다.
4. 업로드 완료를 알려주면 TTL로 v5·EN/PWM OFF·정지 보정을 확인한다. `diag feedback status`의 `ready=1`이 필요하다. 장착 축 확인은 반복하지 않는다. 보정 후 웹 ACTIVE는 OFF로 유지한다. 보정값·목표각·게인은 RAM에만 있어 reset/업로드로 초기화된다.
5. 보정/무출력 확인 뒤 배터리를 연결하고, 무부하·중립·양방향 여유를 직접 확인한다. 손/도구/사람은 구동 범위 밖에 두고 커넥터 분리가 가능해야 한다. 끝단 자동 차단/비상 스위치는 **없다**. 디버거로 CPU를 halt하지 않는다.
6. 배터리 연결/준비 이후 `tools/run_body_pd_trial.ps1 -Port COM8 -Mode pd -Execute`로 **한 번만** PD 시험한다. 기본 목표는 보정 기준 대비 롤 +0.5°/피치 0°다. 사전 250 ms OFF → PD 활성 창 최대 1초 → 사후 750 ms OFF → raw dump를 저장한다. `-Execute`를 생략하면 포트를 열거나 파일을 생성하지 않고 계획만 보여준다. 반복/재시도/보정은 자동으로 하지 않는다.

## v5 제어 계산과 명령

- 오차 `e = 차체 각도 − (정지 보정 기준 + 목표 offset)`; 요구 보정 `v = −Kp·e − Kd·필터 각속도`. 각도는 °, 각속도는 °/s, Kp는 1/s, Kd는 무차원이다. **기존 ACTIVE 게인과 단위/출력 경로가 다르다.** 초기 Kp 4.0/Kd 0.20은 튜닝 시작값이지 실측 확정 게인이 아니다.
- `imu_shadow.c`의 새 차체 quaternion 자세·bias 차감 공통축 gyro만 사용한다. D는 각도 차분 대신 body gyro 롤/피치 성분의 50 ms 저역통과를 사용한다. 기울어진 자세의 정확한 Euler 각속도 변환은 아니다. 동일 sample timestamp를 재적분하지 않는다. 약 5 Hz 좌석 패킷은 피드백 주기를 제한하지 않는다. 최초 정지 보정은 기존처럼 두 센서 모두 필요하다.
- v4 양방향 실측 평균의 임시 응답 벡터는 FL+RR `[13.770,12.010]`, FR+RL `[3.052,-1.958]` °/(requested duty·s). 요구 보정에 가장 잘 정렬되는 페어를 고르고 해당 페어 두 모터에 같은 signed duty를 준다. 단독 반응 합/이상화 코너 믹서를 사용하지 않는다. 이 계수는 사후 평균 자세 기반 배분 후보이며 선형 플랜트 속도 식별값은 아니다.
- 작은 PWM에서 움직이지 않았으므로 진폭은 ±40%로 유지하고 투영 요구값에 비례해 20~100 ms 펄스 폭을 선택한다. `once`는 최대 100 ms 한 펄스다. P/PD에서는 차체 샘플마다 계속 계산하고 deadband 도달/동일 페어 반전 요구 시 코스트한다. 각도 deadband 0.15°, rate deadband 0.5°/s, 축별 요구 제한 4°/s다.
- 두 페어를 동시에 켜지 않는다. 활성 창 100~1000 ms, 최대 2펄스/요청 ON 합계 200 ms, 펄스 사이 OFF 최소 300 ms다. 실제 ON 시간은 조기 코스트/준비 지연으로 요청 budget보다 짧을 수 있다. 부팅 OFF·시간 종료·센서 오류 정지는 유지했다. 차체 sample/제어 heartbeat 30 ms 초과, 보정 epoch 변경, 기준 대비 3° 초과, 20°/s 초과, ACTIVE 요청/다른 주요 fault/stop에는 trial을 취소하며 자동 복구하지 않는다. 엔코더 `0x0800`만 보고용이다.
- `direction_checked/p_checked`는 사후 오차 감소/낮은 rate를 기록하는 참고 flag다. PD 실행의 필수 관문도, 안정성 인증도 아니다. 일반 웹 ACTIVE·연속 4코너·heave 제어는 여전히 잠겨 있다.

```text
diag feedback status
diag feedback gains 4 0.20
diag feedback target 0.5 0
diag feedback arm
diag feedback pd 1000
```

`arm`은 5초 안에 1회 명령만 허용한다. `pd` 대신 `p 1000` 또는 `once`도 가능하다. gains/target 변경은 OFF·not busy에서만 가능하며 arm을 취소한다. Kp 범위 0<Kp≤10, Kd 0≤Kd≤1, 목표 offset 각 축 ±1°다. 목표 0/0이며 기준 자세에 정지해 있으면 무출력일 수 있다. 시험 중 추가 파라미터 변경은 거절하며 종료 후 다음 명시적 trial에 반영한다.

```powershell
# 포트/파일 접근 없는 계획
.\tools\run_body_pd_trial.ps1 -Port COM8
# 사용자가 업로드/정지 보정/구동 준비를 확인한 뒤 한 번만 실행
.\tools\run_body_pd_trial.ps1 -Port COM8 -Mode pd -Kp 4 -Kd 0.20 -RollTarget 0.5 -PitchTarget 0 -Execute
```

다음 목표/게인은 오차·rate·요구 페어와 실제 PWM을 분석한 뒤 정한다. 스크립트 기본 목표 +0.5°는 작은 의도적 시험 offset이며 기구 원점 복귀를 보장하지 않는다. reset 없이 TTL로 값을 바꿀 수 있다.

v3 FL 실측에서 +10%·50 ms와 +30%·100 ms는 눈에 보이는 움직임이 없었고, +30%·250 ms에서 아주 약한 움직임이 관찰됐다. 이에 v4 반복 시험은 **±40%·100 ms**, 펌웨어 명령 상한은 **±40%·250 ms**다. 대칭 펄스도 원점 복귀를 보장하지 않는다. 약 5 Hz 좌석 수신에서 100 ms의 순간 peak/시작 지연은 식별하기 어려우므로 사후 750 ms의 새 좌석 패킷을 함께 비교한다. 계수 요약은 채널별 영향과 반복 편차를 제공하며 최종 Kp/Kd를 자동 확정하지 않는다.

## v4 최초 업로드 실측과 초기화 상한 수정

- COM8에서 v4·모터 EN/PWM OFF·차체 10 ms/좌석 약 200 ms 수신을 확인했다. 첫 보정 요청은 좌석 validity가 0이라 거절됐고, 이후 `seat=1,crc_err=0` 복귀 후 5초 보정이 성공했다. 표본은 차체 500개/좌석 24패킷, `state=2,id=1`이다. 모터 출력은 0이었다.
- 첫 FL +40%·100 ms 요청은 펄스 적용 전에 `one/two-motor lease rejected`로 중단됐다. 저장 로그에서 실제 EN/duty는 모두 0이고 완료 펄스는 0개다. 이 로그로 모터 응답 계수나 게인을 정하지 않는다.
- 원인은 `App_InitializeActuators()`가 response 설정 40%와 별개로 기존 `COMMISSIONING_MAX_DUTY=30%`를 드라이버 런타임 상한에 덮어쓴 것이다. 초기화가 `MOTOR_MAX_DUTY_DEFAULT`를 사용하도록 수정했다. TTL에 `runtime_max_percent`를 추가했고 PC 스크립트도 실제 상한 40을 확인한 뒤 시작한다. 아래 반복 실측에서 수정 펌웨어와 실제 상한 40을 확인했다.
- 기록: `captures/stm32-diag-20261001-034825-331.log` (보정 거절), `captures/stm32-diag-20261001-035000-986.log` (보정 성공), `captures/motor-response-batch-20261001-035041-550.log` (첫 요청 중단).

## v4 수정 업로드 후 36펄스 실측 — 2026-10-01

- COM8의 `version=4,max_percent=40,runtime_max_percent=40,outputs_off=1`을 확인했다. 새 5초 보정은 `state=2,id=1`, 차체 500개/좌석 24패킷으로 성공했다. 웹 ACTIVE OFF·좌석 valid·UART CRC 오류 0을 확인했다.
- 사용자가 배터리 연결/시험 준비를 확인한 뒤 첫 1회(12펄스)를 수행했다. 사용자는 실제 움직임이 전부 정상이라고 확인했다. 같은 조건으로 2회(24펄스)를 더 실행했다. 각 세트의 ±40%·100 ms가 3회씩 완료됐고, 36개 모두 요청 출력 관측/완료가 확인됐다. 로그에서 동시 출력 최대 2개, 적용 duty 최대 절댓값 400 permille, malformed/conflicting duplicate 0개였다. 이는 기록된 출력 상태의 검증이며 물리 이동 한계의 보증은 아니다.
- 종료 후 별도 TTL 조회에서 `permit=0,lease=0,outputs_off=1,blocking_fault=0`을 다시 확인했다. 엔코더 `0x0800`은 계속 발생하며, 이 결과에서는 위치/속도/원점 복귀 판단에 사용하지 않는다.

차체 공통축의 **펄스 후 750 ms 평균 자세 − 펄스 전 250 ms 평균 자세**(단위 °, 각 3회 평균)는 다음과 같다. 순간 peak/최종 정지 각도나 제어 게인이 아니다.

| 출력 세트 | +40% 롤 | −40% 롤 | +40% 피치 | −40% 피치 |
|---|---:|---:|---:|---:|
| FL | +0.103 | −0.196 | +0.091 | −0.216 |
| FR | +0.129 | −0.218 | −0.151 | +0.113 |
| RL | +0.012 | −0.080 | −0.052 | +0.076 |
| RR | +0.113 | −0.033 | +0.104 | −0.074 |
| FL+RR | +0.564 | −0.538 | +0.454 | −0.506 |
| FR+RL | +0.138 | −0.106 | −0.119 | +0.038 |

FL+RR의 차체 롤 표준편차는 +/− 방향 각각 0.008/0.019°, 피치는 0.060/0.023°였다. 두 페어의 차체 롤·피치 응답은 각 방향 3회 모두 자기 방향의 평균과 부호가 같았다. 하지만 FR+RL 피치는 양방향 크기 비가 약 0.317이고, 일부 단독 채널은 변화가 작거나 방향별 편차가 크다. 페어 반응도 단독 반응의 단순 합과 같지 않으므로 기존 코너별 이상화 믹서를 그대로 검증 완료로 취급하지 않는다.

좌석 수신 간격은 계속 약 200 ms다. FL+RR의 좌석 롤은 +/− 출력 모두 평균 음수(−1.167/−0.884°)였고, FR+RL 좌석 피치는 반복 표준편차가 1.60/2.27°로 컸다. 이 값으로 모터 방향이나 Kp/Kd를 확정하지 않는다. 차체 데이터가 더 반복 가능하다는 관측은 좌석 센서/배선 고장의 확정이 아니며, 희소 수신·동적 가속도·기구 결합의 영향을 구분해야 한다.

분석기에 `bidirectional_consistency`를 추가했다. 양방향 정규화 평균 부호, 반복별 부호 일치, 크기 비를 제공하며 **안정성 판정/게인 자동 산정은 하지 않는다**. 관련 Python 회귀 테스트 23개가 통과했다. 사용자에게 50% 비교시험 허용을 받았지만 현재 40%로 실제 움직임과 차체 응답을 얻었으므로 우선 불필요하다고 판단했다. response 상한 40%, 일반 ACTIVE 상한 30%, 기존 미튜닝 Kp/Kd는 변경하지 않았다.

v5에서는 차체 롤·피치를 목표로 하는 별도 `body_pd.c`/`diag feedback` 경로를 구현했다. 측정 기반 출력 조합의 음의 피드백·오차 감소와 Kp/Kd·구동 문턱값은 다음 보드 시험에서 검증한다. `Control_UpdateActive()`는 여전히 미검증 전륜 데모/가속도 기반 상대 PD이며 새 시험 경로로 대체되거나 웹에서 활성화되지 않는다.

원본 기록:

- [새 정지 보정](../captures/stm32-diag-20261001-040526-016.log)
- [첫 12펄스](../captures/motor-response-batch-20261001-040613-776.log)
- [추가 24펄스](../captures/motor-response-batch-20261001-040755-353.log)

## 2026-10-01 v2 보드 실측 (무출력)

- TTL COM8에서 v2 `P` 레코드와 `diag imu calibrate` 실행을 확인했다. 5초 보정은 `state=2/READY`, `fault=0`으로 완료됐고 중복을 제외한 차체 표본 500개, 좌석 수신 패킷 24개가 집계됐다. 이 실측 구간의 D/E 180개에서 모터 Enable과 실제 적용 PWM은 모두 0이었다.
- 공통축 정지 gyro bias는 차체 `[-172,-3219,+2001] mdps`, 좌석 `[+1,-61,+16] mdps`다. 정지 가속도 평균은 차체 `[+77,+170,-961] mg`, 좌석 `[-62,+32,-998] mg`; 이는 기울어진 장착 자세를 포함한 *기준값*이며 가속도 bias로 차감하지 않는다. 가속도 벡터 표준편차는 차체/좌석 `30/27 mm/s²`, gyro는 `53/45 mdps`였다.
- 사용자가 좌석을 앞뒤로 수동 기울인 10초 `seat_bounce` run에서 좌석 raw Y 가속도 `-158..+239 mg`, raw X gyro `-17.853..+19.535 dps`가 관측됐다. 차체 raw Y 가속도는 `-91..-64 mg`였다. 가상 PD의 피치 오차는 `-5.80..+3.79°`, 롤 오차는 `-2.23..+2.17°`, 상대 수직 가속도 오차는 `-2.500..+2.184 m/s²`였다. 가상 선택 duty 최대 절댓값은 17.8%였고, D/E 260개에서 실제 Enable/PWM은 계속 0이었다.
- 알려진 방향 시험에서 사용자가 좌석 앞쪽을 낮춰 유지했을 때, 좌석 raw Y 평균은 약 `+101 mg`(보정 기준 `+62 mg`), 가상 피치 오차 평균은 `-2.53°`, 롤 오차 평균은 `-0.31°`였다. 원위치 복귀 후 최근 10개 P 레코드의 피치/롤 평균은 `-0.27°/-0.02°`였다. **앞쪽을 낮추면 공통축 피치 오차가 음수**라는 부호를 이 무출력 시험에서 확인했다. 실제 모터 duty 방향과의 관계는 아직 검증되지 않았다.
- STM32의 좌석 패킷 실제 간격은 약 `185..231 ms`, 추가 6초 구간의 고유 PD 갱신 30회 간격 평균은 `203.7 ms`였다. Arduino USB의 `cmd_tx`와 웹 `tx`도 각각 약 5회/초 증가했다. [Arduino 설정](../arduino/RideLabTelemetry/AppConfig.h)의 `kStm32ControlPeriodMs=20 ms`, `kSeatSamplePeriodMs=10 ms`는 현재 *목표값*이며 실측 속도가 아니다. [메인 루프](../arduino/RideLabTelemetry/RideLabTelemetry.ino)는 IMU 읽기, 네트워크 처리, 명령 송신, 웹 텔레메트리를 순차 호출한다. 어느 호출이 루프를 늦추는지 단계별 시간 측정은 아직 없다. 이 결과는 STM32 수신 누락만으로 설명되지 않는다.
- 모터 출력 OFF 중 추가 4초 관측에서 엔코더 네 채널 raw/상대 count가 0으로 유지됐고 fault는 0이었다. 과거 모터 구동계의 대량 count 이상이 해결됐다는 증거는 아니다. 실제 모터 응답·끝단 보호·제어 게인 조정은 별도 검증이 필요하다.

위 수치는 TTL와 Arduino USB를 세션 중 메모리에서 판독한 요약이다. 전체 raw 로그 파일은 저장하지 않았으므로 정밀한 사후 재계산이나 파형 복원 자료로 취급하지 않는다. 가상 PD가 움직임에 반응했다는 사실만으로 능동 제어 안정성이나 모터 반응을 입증할 수 없다.

## 현재 확정/미확정 정보

- 모터: CHP-42GP-775ABHL DC24V, 감속비 i67.
- 기존 6단계의 최초 4단계는 FL → FR → RL → RR에 +30%를 주며, 사용자가 모두 반시계 회전을 관찰했다. 관찰 기준면과 실제 차체 상승/하강 방향은 아직 확정되지 않았다.
- 5/6단계는 FL+RR, FR+RL에 -30%를 준다. 반대 방향 출력이며 정확한 기구 원점 복귀를 보장하지 않는다.
- 엔코더: 코드의 15 PPR과 첨부 사양의 17 PPR이 상충한다. 출력축 CPR 후보는 4,020/4,556이다. `MOTOR_ENCODER_PPR_CONFIRMED=0`으로 RPM/회전수 validity를 비활성화하고 raw count/cps를 수집한다.
- 차체 IMU raw 축: +X 오른쪽(FR/RR), +Y 뒤쪽, +Z 아래. 정지 specific force는 대략 [0,0,-9.81] m/s²이다.
- 좌석 IMU raw 축: +X 왼쪽, +Y 뒤쪽, +Z 위. 수평·정지 specific force는 대략 [0,0,+9.81] m/s²이다. 장착 축은 사용자 확인으로 확정했으며 센서 편향·동작 중 부호·통신 신뢰성은 별도 검증한다.

### 확정된 IMU 좌표 변환

ACTIVE 제어의 공통 좌표계는 +X 앞쪽, +Y 오른쪽, +Z 아래다. 아래 변환은 가속도와 자이로에 동일하게 적용하며, `app_config.h`의 차체/좌석 accel·gyro MAP/SIGN 설정으로 반영한다.

| 입력 | 공통 제어 X | 공통 제어 Y | 공통 제어 Z |
|---|---|---|---|
| 차체 raw | -raw Y | +raw X | +raw Z |
| 좌석 raw | -raw Y | -raw X | -raw Z |

좌석 raw를 차체 raw 축 기준으로 비교할 때는 (-좌석 X, +좌석 Y, -좌석 Z)다. 수평·정지 상태에서 두 센서는 변환 후 모두 대략 [0,0,-9.81] m/s²를 나타내야 한다. 기울어진 자세에서는 중력 성분이 X/Y에도 분산된다.

`ACTIVE_SEAT_IMU_FRAME_CONFIRMED=1`은 장착 방향의 확정만 의미한다. 센서 유효성·freshness를 완화하지 않으며, `COMMISSIONING_MODE=1`과 모든 부팅 출력 OFF를 유지한다. 엔코더 DELTA fault에 대한 v3 단독 시험의 제한적 예외는 아래에 별도로 명시한다. 기존 ACTIVE PD는 차체·좌석의 상대 heave/roll/pitch를 사용하도록 남아 있고 진단 모드에서는 실행되지 않는다. UART 프레임, 웹 텔레메트리와 진단 C/S 레코드는 변환 전 raw 장착축을 그대로 보존하므로 수신/분석 측에서 중복 변환하지 않는다.

## 부팅과 출력 제한

`COMMISSIONING_MODE=1`, `IMU_PD_SHADOW_MODE=1`, `MOTOR_RESPONSE_TEST_MODE=1`, `MOTOR_SEQUENCE_TEST_MODE=0`, `RL_BENCH_TEST_MODE=0`이 기본이다. 일반 Enable/EnableAll/SetDuty는 모든 EN LOW/PWM 0을 강제하며 기존 pulse/six도 거절한다. reset, `fault clear`, 일반 arm, 웹 ACTIVE로 잠금을 해제할 수 없다. 보정값은 RAM에만 있어 reset/업로드 후 다시 보정한다. 웹 ACTIVE는 OFF로 두고 IMU/텔레메트리는 계속 갱신한다. response 기능을 컴파일 시 `MOTOR_RESPONSE_TEST_MODE=0`으로 끄면 단독 시험도 거절된다.

### v4의 실제 응답시험

- `diag response arm`이 **5초 이내 한 명령**에만 유효한 허용을 부여한다. 잘못된 pulse 요청도 허용을 소비한다. stop/새 run/보정/reset에는 취소된다.
- FL/FR/RL/RR 단독 또는 FL+RR/FR+RL, 0 제외 signed ±40%, 20~250 ms. 두 페어에 같은 signed duty를 적용하며 최대 2개다. 다른 페어/3개/4개 동시 출력은 거절한다. 페어 중 한 채널에 stop을 요청해도 페어 전체를 종료한다.
- arm/요청/실제 펄스 시작 전에 보정 READY, 두 IMU valid/fresh(차체 100 ms·좌석 500 ms), 최근 shadow 갱신, ACTIVE OFF, 초기화 성공을 확인한다. 펄스가 시작되면 IMU stale·5° 자세 변화·보정 상태 변화로 조기 종료하지 않는다. 이때의 validity/age/flags/raw도 계속 기록하며 분석기는 stale 또는 비정상 자세 추정을 응답 계수 계산에서 제외한다.
- 전역 fault mask/래치는 변경하지 않는다. 엔코더 잡음 `FAULT_ENCODER_DELTA_EXCEEDED=0x0800`만 이 명시적 유한 시험에서 차단 조건에서 제외한다. 모든 raw count/fault는 계속 기록한다. 엔코더 이동량/스톨/cps를 안전 판단이나 게인 산정에 사용하지 않는다. `FAULT_ENCODER_INVALID/INIT_FAILED`, 그 밖의 critical fault, UART2/TTL 오류·TTL RX overflow는 계속 차단한다.
- 250 ms OFF 사전 기록 → 펄스 → EN LOW/PWM 0의 코스트 750 ms 기록 → 완료. PC 스크립트가 매번 새 arm과 요청을 보내고, 완료/출력 OFF/raw dump를 확인한 뒤 다음 시험을 시작한다. 오류/abort/응답 timeout에는 전체 계획을 멈추고 `diag stop`을 보낸다. 펌웨어 reset이나 포트 재연결은 계획을 재시작하지 않는다.
- 드라이버의 시간 허용은 PWM/EN 전에 설정하고 SysTick와 foreground에서 종료한다. 준비 중 IRQ stop/timeout이 발생하면 PWM을 다시 켜지 않는다. foreground 지연이 생겨도 IRQ가 동작하는 한 종료하며, 준비 시간도 제한 시간에 포함된다. CPU halt/전체 인터럽트 중단/MCU 고장은 보호하지 못한다.

물리 끝단 자동 차단, 절대 위치 제한, 전류 기반 차단은 검증되지 않았다. 배터리 커넥터 분리가 현재 유일한 물리 전원 차단 수단이다. 무인/유부하 시험과 연속 폐루프 제어를 위한 보호가 갖춰졌다는 뜻이 아니다.

아래는 소스에 보존한 **기존 `diag pulse`/`diag six` 구동 시험 제한**이다. shadow 기본 모드에서는 이 명령들이 차단된다. v3 response에는 위의 별도 조건을 적용한다. shadow 플래그 해제만으로 실제 기구 안전이 검증되거나 시험이 승인되는 것은 아니다.

- 허용 모터 집합: FL/FR/RL/RR 단독 또는 FL+RR/FR+RL. 최대 2개 동시 구동.
- signed duty: 0을 제외한 ±30% 이내. 요청 범위를 넘으면 조용히 clamp하지 않고 거절한다.
- 명령 구동 시간: 20~250 ms. 드라이버 준비 시간이 명령 시간에 포함된다.
- 시작 전에 1초간 모든 모터 OFF. 각 엔코더의 누적 절대 카운트 변화가 20 count를 넘으면 거절/중단한다. 수동으로 기구를 움직이는 동안에는 이 시험을 시작하지 않는다.
- 차체 IMU는 100 ms 이내, 좌석 IMU를 포함한 Arduino 패킷은 500 ms 이내의 유효 데이터가 필요하다. 모든 엔코더 타이머의 SMS/CEN/CCER 및 GPIO mode/AF를 확인한다.
- 선택한 모터의 누적 절대 이동량이 250 count를 넘으면 중단한다. 이 제한은 절대 위치/기구 endpoint 검증을 대신하지 않는다.
- 100 ms가 지나도 선택한 모터의 엔코더 응답이 2 count 미만이면 중단한다. 원인은 낮은 duty/막힌 기구/미연결 엔코더 중 하나일 수 있으므로 자동으로 duty를 올리거나 역회전하지 않는다.
- 종료 후 EN LOW, PWM 0으로 코스트하며 1초간 응답을 기록한다.
- SysTick IRQ가 시간 제한을 확인해 foreground I2C/CLI 작업 지연 중에도 펄스를 종료한다. CPU halt, 인터럽트 전체 비활성화, MCU 고장까지 보호하는 하드웨어 watchdog은 아니다.

디버거는 구동 중 Live Expressions로 읽는다. **구동 중 breakpoint/step/pause로 CPU를 정지시키지 않는다.** CPU가 멈추면 SysTick 안전 종료도 멈추고 PWM 하드웨어는 계속 동작할 수 있다. CPU 정지가 필요하면 먼저 `diag stop`을 보내고 EN/PWM이 0인지 확인하거나 모터 24V 전원을 분리한다.

## TTL 명령

USART3, 115200 baud, 8N1, CR/LF이다. `diag help`로 전체 명령을 확인한다. TTL COM 번호는 장치 연결마다 확인한다.

| 명령 | 수행 내용 |
|---|---|
| `diag status` | run/phase, 기록·손실·주기·deadline 상태 |
| `diag imu calibrate` / `imu calibrate` | 두 IMU 5초 정지 gyro bias/기준 자세 보정, 모터 출력 없음 |
| `diag imu status` | shadow 상태/flags, 표본 수, bias/std와 수신 간격 |
| `diag imu reset` | RAM 보정값/가상 PD 초기화. 정지 보정 다시 필요 |
| `diag quiet` | 5초 모터 OFF, 엔코더 누적 절대 변화 수집 |
| `diag encoder` | 네 모터 GPIO/타이머 레지스터와 A/B 입력 probe |
| `diag encoder fl` | 해당 채널만 probe; fault가 있어도 출력 OFF에서 가능 |
| `diag capture rest 5000` | 모터 OFF 상태에서 5초 수집; label은 1~23자 영문/숫자/_/- |
| `diag mark right_down` | 외부에서 가한 움직임의 label/time 기록; 모터 출력 없음 |
| `diag response status` | mode/1회 허용/출력 lease/blocking fault/좌석 RX 간격 |
| `diag response arm` | 보정·freshness 확인 후 5초 이내 단독/페어 명령 1회 허용. 출력 없음 |
| `diag response fl 10 50` | 유효 arm 뒤 FL +10%·50 ms 1회 실제 구동. FR/RL/RR도 개별 지정 가능 |
| `diag response fl 40 100` | 유효 arm 뒤 FL +40%·100 ms 1회 구동 |
| `diag response flrr -40 100` | 유효 arm 뒤 FL+RR를 각각 −40%·100 ms. FR+RL은 `frrl` |
| `diag pulse ...` / `diag six` | 현재 shadow 모드에서 거절, 모든 출력 OFF |
| `diag trace off` / `on` | TTL 실시간 CSV 출력 중지/시작. 메모리 수집은 유지 |
| `diag dump` | 보존된 메모리 기록을 시간 순서로 TTL 전송 |
| `diag stop` / `disarm` / `motor stop` | 시험 중단, 모든 EN LOW/PWM 0 |
| `estop` | 시험 중단 및 emergency fault 래치 |
| `fault clear` | idle/완료/중단 상태에서만 fault clear. 새 시험을 시작하지 않음 |

`diag stop`/disarm/estop은 진행 중 보정도 취소한다. 보정/수집/dump가 진행 중이면 새 보정/reset은 거절하며 `diag imu status`는 계속 허용한다.

## IMU shadow 계산과 한계

- 보정은 명령 이후의 새 차체 timestamp와 새 좌석 command sequence만 집계한다. 5초 동안 차체 200개/좌석 10패킷 이상, 가속도 크기 1g ±20%, gyro norm 0.175 rad/s 이하와 가속도/gyro 벡터 표준편차 0.15 m/s² / 0.020 rad/s 이하를 요구한다. 수신 끊김·invalid·비정상 수치·출력이 OFF가 아님을 감지하면 실패한다. 기준값은 초기 보수적 후보이며 실제 노이즈로 재검토한다. 센서만으로 일정한 느린 회전을 완벽히 정지와 구별할 수 없으므로 사용자의 정지 유지가 필요하다.
- 두 센서의 gyro 평균만 bias로 뺀다. 평균 가속도는 장착 기울기/중력이므로 X/Y를 0으로 보정하지 않는다. 기준 자세와 정지 수직 offset을 별도로 저장한다.
- 공통 FRD 축에서 quaternion을 새 샘플의 실제 dt로 적분한다. 1g ±10%이고 추정 중력과 30° 이내인 가속도만 자세 feedback에 사용한다. 추정 중력 방향으로 가속도를 투영해 world +Z 아래의 중력 제거 수직 가속도를 구한다. 절대 yaw는 추정하지 않는다.
- 필터는 가속도계의 선형 가속도와 중력을 완전히 식별하지 못한다. 크기가 1g에 가까운 지속 가속도도 자세 오차를 만들 수 있어 동작 중 검증이 필요하다. 이는 단순 gyro/accel complementary 방식의 제한이다. 참고: [x-io Fusion의 센서 융합/가속도 rejection 설명](https://github.com/xioTechnologies/Fusion). 해당 라이브러리를 통합한 구현은 아니다.
- PD는 새 좌석 패킷이 도착하고 양 센서가 fresh이며 RX/sample 시각 차이가 50 ms 이내일 때만 갱신한다. heave는 중력 제거 수직 가속도의 상대값, roll/pitch는 보정 기준에 대한 상대 각도다. heave derivative/filter/slew에도 실제 paired dt를 사용한다. 기존 ACTIVE 게인은 튜닝 없이 가상 후보에만 사용한다.
- 가상 4코너 요구값을 ±30%로 제한하고 새 paired 패킷마다 FL+RR(9)/FR+RL(6)을 번갈아 선택한다. 최대 2개의 **가상** duty만 선택되며 passive run의 실제 E duty/EN은 모두 0이어야 한다. response 펄스 중에는 자세 추정은 유지하지만 가상 PD duty를 0으로 초기화한다. 이것은 저속 수신에서 실제 페어를 구동할 스케줄러가 아니다. 기존 전륜 ACTIVE 데모와 별도의 검증 경로다.
- 차체 age >100 ms, 좌석 age >500 ms, 비정상 수치/출력 상태에는 가상 duty도 0으로 초기화한다. 샘플 간격이나 age >50 ms를 저속 경고로 표시한다. 4~5 Hz 좌석 패킷은 정지 보정이 가능해도 폐루프 준비가 끝났다는 뜻이 아니다. gyro/자세/paired PD 적분에 같은 held 패킷을 반복 사용하지 않는다.
- UART sequence는 **명령 패킷 번호이지 IMU 샘플 ID가 아니다.** 센서 acquisition timestamp가 없어 새 패킷에 같은 센서 측정값이 실렸는지, 전송 이전에 얼마나 지연됐는지 STM32만으로 확정할 수 없다. RX 시각 차이 조건은 동기화 보장이 아니다. 최종 제어 전 Arduino 측 sample timestamp/데이터율을 별도로 확인해야 한다.

`g_imu_shadow`의 state: 0 미보정, 1 보정 중, 2 보정 완료, 3 보정 실패. flags bit0/1은 차체/좌석 fresh, bit2 보정 완료, bit3 마지막 paired prediction 유효, bit4/5 차체/좌석 저속, bit6 현재 RX/sample 시각 차이 경고, bit7 가속도 feedback 제외, bit8 비정상 수치/범위, bit9 실제 출력 OFF 아님, bit10 보정 움직임, bit11 보정 표본 부족, bit12 보정 중 stale이다. bit3은 held 예측에도 남을 수 있으므로 새 계산 여부는 `last_pd_ms`로 판단한다. 보정 실패 이유는 재보정/reset까지 유지된다. ENC fault와 shadow flags는 별개다.

`encoder zero`는 disarmed이고 수집/시험이 진행 중이지 않을 때만 허용한다. `estop` 직후에는 app state가 FAULT이므로 먼저 원인을 확인하고 `fault clear`한 뒤 zero를 실행한다. 모터 시험 자체는 기존 zero를 보존하며 시험 시작/종료를 빼서 이동량을 계산한다.

## 실제 모터 응답 수집 순서

1. 업로드·무출력·정지 보정을 확인한다. 엔코더 근본 원인 검증은 반복하지 않고 raw/fault를 보존한다.
2. 기본 계획은 FL/FR/RL/RR/FL+RR/FR+RL 순서, 각 세트 +40/−40%·100 ms, 3회 반복이다. 한 번의 스크립트 실행으로 36펄스를 기록한다. 실제 상승/하강 관찰을 IMU 부호와 비교한다. CCW만으로 기구 부호를 확정하지 않는다.
3. script는 완료 후 각 100 Hz raw ring을 dump하므로 다음 run이 이전 데이터를 덮기 전에 저장된다. 실시간 R은 두 센서의 자세/수직 가속도, D/E는 적용 PWM/EN을 남긴다.
4. 분석기의 `response_coefficients`에서 세트·방향·펄스 시간별 각도 변화 평균/표준편차, signed duty·time 대비 계수, 부호 일치율과 표본 수를 비교한다. 페어 계수와 해당 단독 계수 합의 차이는 상호작용/시작 자세/부하 차이를 포함한다. 엔코더에서 속도/이동량/gain을 추정하지 않는다.
5. 로그와 실제 움직임이 일치하는 채널 영향 계수를 얻은 후 제어 배분 부호·상대 보정 계수를 정한다. Kp/Kd는 이 단일 진폭 펄스만으로 유일하게 정할 수 없으며, 응답 시간·감쇠·센서율을 확인한 유한 폐루프 검증이 추가로 필요하다.

```powershell
# 계획 보기: 포트 접근/모터 구동 없음
.\tools\run_motor_response_batch.ps1 -Port COM8
# v4 업로드, 정지 보정, 배터리 연결/준비 이후 실제 실행
.\tools\run_motor_response_batch.ps1 -Port COM8 -Execute
# 필요 시 반복 수/시간만 명시적으로 변경 (duty는 ±40% 고정)
.\tools\run_motor_response_batch.ps1 -Port COM8 -Cycles 1 -PulseMs 100 -Execute
```

## 기록, 시간, 디버거

메모리 수집 목표는 100 Hz이며 실제 `time_ms` 간격을 사용한다. `CommissioningRecord`는 160 byte, 256개 ring은 40 KiB이다. 최대 약 2.56초의 최신 기록을 보존한다. 긴 수집과 6단계 전체는 실시간 TTL 로그도 함께 저장한다. 완료/중단 뒤 ring은 마지막 terminal record를 포함해 동결되고 다음 run까지 유지된다. `diag dump`는 이 기록을 손실되지 않도록 TX 여유를 확인하면서 내보낸다.

실시간 TTL 목표는 20 Hz이며 `D/E/C/S` 4줄이 `(run,index)` 하나의 스냅샷이다. dump와 live trace에서 같은 index가 반복되면 중복 제거한다. 출력이 밀리면 `trace_skipped`, 버퍼 교체는 `overwritten_records`, TTL 버퍼 손실은 `debug_dropped_bytes`로 구분한다. 실제 시작/코스트/중단/완료는 `#DIAG` 이벤트에 남는다. 기존 구동 경로만 `#STEP` encoder 이동량/peak cps를 출력하며 v3 response는 이를 신뢰 가능한 응답 요약으로 출력하지 않는다. `elapsed_foreground_ms`는 foreground가 종료를 확인한 시간이며 실제 PWM 활성 시간의 정밀 측정이 아니다.

v2부터 live trace에만 10 Hz `P`를 출력하며 v3 response run에는 20 Hz 목표의 `R`, v5 feedback run에는 같은 시점의 `B`를 추가한다. P/R/B는 40 KiB raw ring에 저장하지 않으며 `diag dump`에서 재생하지 않는다. R은 두 센서별 자세/중력 제거 수직 가속도와 실제 적용 duty, B는 차체 PD 요구값과 실제 출력을 구분한다. 고속 raw D/E/C/S와 live R/B를 함께 저장한다. 보정 결과는 `#IMUCAL`로 자동 출력한다. 빌드 후 실제 map 여유는 사용자가 확인한다.

| 레코드 | 필드 |
|---|---|
| D | run,index,time_ms,phase,step,drive_mask,requested_permille,enabled_mask,AB_bits,valid_bits,faults,loop_interval_us |
| E | run,index,raw CNT ×4,relative count ×4,last-update delta ×4,applied duty permille ×4 |
| C | run,index,chassis sample timestamp_ms,raw 장착축 Ax/Ay/Az mg,Gx/Gy/Gz mdps |
| S | run,index,Arduino command sequence,STM32 수신 timestamp_ms,raw 좌석축 Ax/Ay/Az mg,Gx/Gy/Gz mdps |
| P | run,index,shadow t_ms,state,flags,cal_id,chassis dt_ms,seat RX dt_ms,chassis age_ms,seat age_ms,RX skew_ms,last_pd_ms,roll error mdeg,pitch error mdeg,heave error mm/s²,roll rate mdps,pitch rate mdps,heave derivative mm/s³,virtual mask,selected virtual duty permille ×4 |
| R | run,index,t_ms,state,cal_id,flags,body roll/pitch mdeg,seat roll/pitch mdeg,body/seat vertical linear mm/s²,body/seat dt_ms,body/seat age_ms,driver lease active,enabled mask,actual duty permille ×4 |
| B | run,index,t_ms,mode,cal_id,error roll/pitch mdeg,filtered rate roll/pitch mdps,demand roll/pitch mdps,desired mask,projected duty permille,requested pulse_ms,whole window,pulse lease,pulse count,reserved ON_ms,enabled mask,actual duty permille ×4,body age_ms |

모터 배열은 항상 FL/FR/RL/RR 순서다. AB_bits는 모터별 2bit이고 각 2bit에서 A=bit1, B=bit0이다. valid_bits는 bit0 차체 valid, bit1 좌석 valid, bit2 차체 fresh, bit3 좌석 fresh이다. phase는 0 idle, 1 quiet, 2 drive, 3 settle, 4 passive capture, 5 complete, 6 aborted, 7 probe, 8 response pre, 9 response drive, 10 response post, 11 feedback pre, 12 feedback run, 13 feedback post다. B mode는 0 once/1 P/2 PD다. C/S는 필터/축 변환 이전 raw이며 R/B는 공통 FRD 축이다. native float와 MPU ADC raw/temperature는 디버거 snapshot에 그대로 보존한다.

좌석 시각은 STM32의 패킷 수신 시각이며 실제 센서 측정 시각이 아니다. 같은 command sequence나 chassis timestamp 반복은 독립 IMU 샘플로 세지 않는다. 현재 UART 포맷에는 좌석 센서 자체의 acquisition timestamp가 없으므로 두 센서가 완전히 동기화됐다고 판단할 수 없다. MPU 재초기화 동안에는 `capture_gap`을 남기고 엔코더 raw 기준만 다시 맞추며 상대 원점은 보존한다.

Live Expressions에서 `g_commissioning`을 펼치면 phase/deadline, quiet/pulse travel, peak cps, 두 IMU, GPIO/타이머, probe 결과와 최신 스냅샷을 읽을 수 있다. 보존된 고속 기록은 `g_commissioning_records`에 있다. IDE의 여러 Live Expression 읽기는 원자적이지 않으므로 정밀한 시간 분석에는 완전한 CSV snapshot을 사용한다.

`g_imu_shadow`는 gyro_bias/rest_accel/std, quaternion/roll/pitch/vertical_linear, 상대 error/rate/component, 가상 requested/selected duty, dt/age/flags를 보존한다. `requested_duty`의 네 값은 최대 2개 정책 적용 **전**의 가상 요구값이며 실제 모터 명령이 아니다.

`g_body_feedback`는 v5 kp/kd, 기준·offset·target, error/rate/demand, 원하는 mask/투영 duty/펄스 폭, 사전·사후 오차 norm을 제공한다. 실제 적용값은 `g_commissioning`/E/R/B의 applied duty와 EN을 확인한다. B의 desired mask/projected duty만으로 모터가 켜졌다고 판단하지 않는다.

## 로그 저장과 분석

다른 serial monitor가 TTL 포트를 점유하지 않은 상태에서 프로젝트 루트에서 실행한다. COM 번호는 실제 TTL 장치 번호로 바꾼다. 아래 스크립트는 MCU를 reset하지 않으며 `diag trace on`과 지정 명령만 보낸다. 기존 파일을 덮어쓰지 않는다.

```powershell
.\tools\capture_stm32_diagnostics.ps1 -Port COM6 -Seconds 8 -Command 'diag quiet'
.\tools\capture_stm32_diagnostics.ps1 -Port COM6 -Seconds 5 -Command 'diag encoder'
.\tools\capture_stm32_diagnostics.ps1 -Port COM6 -Seconds 8 -Command 'diag capture rest 5000'
.\tools\capture_stm32_diagnostics.ps1 -Port COM6 -Seconds 8 -Command 'diag imu calibrate'
```

위 명령은 각각 완료 후 실행한다. 기본 로그 위치는 `captures/stm32-diag-<시각>.log`다. v3에서도 기존 `diag pulse`/`diag six`는 거절한다. `diag response arm`과 pulse 명령은 같은 열린 TTL 연결에서 보내고 live R을 저장한다. 이 스크립트는 자동으로 arm하지 않으므로 위 예제만으로 모터가 작동하지 않는다. 별도로 모터 시험을 승인·준비한 뒤 단독 명령을 보내며 완료 후 `diag dump`로 raw 고속 ring도 저장한다.

```powershell
python -B tools/analyze_commissioning.py captures/stm32-diag-<시각>.log
```

Python이 PATH에 없으면 설치된 Python 실행 파일 경로로 대체한다. 분석기는 JSON 요약을 stdout으로 출력한다. 잘린 줄, 불완전 snapshot, 중복/conflict, reset으로 재사용된 run ID를 구분한다. P는 `shadow_runs`로 held prediction을 중복 제거하며 가상 duty 상한은 300 permille다. R은 `response_runs`로 phase 8/9/10별 자세와 실제 출력 범위를 요약하고 고유 C timestamp/S sequence만 표본으로 집계한다. raw IMU도 phase별 native mg/mdps로 집계한다. 관측 EN/duty가 허용된 최대 2개/400 permille인지 검사한다. `response_coefficients`는 완료·정상 출력 관측·허용 요청이 있는 run만 묶어 각도/duty-second 계수를 제공한다. 요청값/적용값 일치는 전기적 PWM·물리 움직임 확인을 대신하지 않으며, 저속 좌석 데이터를 100 Hz 표본으로 간주하지 않는다. 최종 feedback Kp/Kd는 자동 적용하지 않는다.

v5 B/`#FEEDBACK`/phase 11~13은 `body_feedback_runs`로 분리한다. 희소 live와 raw를 합쳐 실제 PWM 관측·상한, pulse budget, 고유 fresh body error/rate/demand, 완료 보고의 오차 감소를 제공한다. feedback의 R 행을 고정 dose 실험으로 오인해 `response_coefficients`에 넣지 않으며 엔코더 cps/gain을 추정하지 않는다. 로그의 완료·오차 감소만으로 안정성을 선언하거나 최종 게인을 자동 적용하지 않는다.

## 최종 제어 반영에 추가로 필요한 관찰

- 각 코너의 positive duty가 실제 상승/하강 중 어느 쪽인지와 encoder 증가 방향.
- 중립 encoder count, 양쪽 실제 기구 endpoint, 여유를 둔 허용 범위. 상대 zero만으로 부팅 후 절대 위치를 알 수 없으므로 초기화/홈 확인 방법도 결정해야 한다.
- encoder count와 링크 각도/좌석 변위의 관계, 링크 길이 및 이동 범위. 한 바퀴 회전이 불가능한 기구에서 PPR 확인을 위해 억지로 회전하지 않는다.
- 확정된 두 IMU 장착축의 실제 움직임 검증, stationary bias/noise와 통신 지연. 좌석 IMU의 Arduino→STM32 유효 수신도 확인한다.
- 실제 하중, 모터 응답·코스트·데드밴드, 코너 사이의 기계적 결합.
- 전류 센서/하드웨어 차단 유무와 전원 용량. 엔코더 반응만으로 전류를 측정할 수 없다.

v4는 v2 추정기를 유지해 단독/페어 시험 중 개별 IMU 자세를 기록한다. 이후 실제 방향/데드밴드, 좌석 데이터율·시각, 엔코더 기반 위치 제한/내부 루프 또는 검증된 대체 보호, 제어 페어의 서로 다른 duty 배분, 유한 단일 축 저게인 시험을 검증한다. 현재의 미튜닝 PD나 시간 적분한 데모 각도는 완성 기구의 검증된 제어기로 취급하지 않는다.

## v4 검증 범위 (과거 보드 시험)

ARM GCC `-fsyntax-only -Wall -Wextra -Werror`로 관련 C 소스 10개를 response 기능 ON/OFF 두 설정에서 검사해 통과했다. 에이전트는 STM32 ELF/bin 생성이나 보드 업로드를 수행하지 않았다. 로그 분석기의 현재 23개 테스트는 중복 dump, 단위, 잘림, reboot, stale/tick wrap, P/R 선택적 처리, held prediction/pose 중복 제거, 실제/가상 duty 구분, 요청/관측 범위, 반복 계수와 페어 비교, 무출력/중단 데이터 제외, 양방향 일관성을 실행해 통과했다. PowerShell 구문 검사와 mock 수신의 분할 줄 복원/거절 응답 처리, 무구동 계획 출력을 확인했다.

이번에는 설치된 Visual Studio MSVC 호스트 compiler로 **C 회귀 테스트를 실행했다**. 모든 GPIO/타이머/IMU/UART는 mock이며 실제 하드웨어를 열지 않는다.

- `tools/test_motor_response.c`: 일반 API 잠금, NaN/범위/잘못된 ID/IRQ 비활성 요청 거절, 네 단독/두 페어 양방향, deadline/tick wrap, 주요 fault 및 준비 중 stop/timeout 경합, 페어 중 한 채널 stop/duty cap 축소 시 전체 출력 OFF, 종료 후 재시작 방지. feature OFF 빌드도 전 출력 OFF를 확인했다.
- `tools/test_response_commands.c`: arm 만료/1회 소비, 미허용 페어 거절/대각선 페어 허용, 무보정 거절, 40% 경계, pre→drive→post→complete, 올바른 R 필드 순서, encoder DELTA 한정 예외. 시작 조건 거절과 구동 중 stale/보정/ACTIVE 상태 변화로 조기 종료하지 않는 동작, 치명 fault/stop 종료를 확인했다.
- `tools/test_imu_shadow.c`: bias/축 변환/중복 표본, 기울어진 정지 자세/중력 분리, 움직임·stale·NaN 거절, virtual pair/duty 한계, OFF 검사와 tick wrap를 실행해 통과했다.

보드에서 v4 calibration/수신율/단독·페어 36펄스 적용·종료 후 EN/PWM OFF를 확인했다. map 메모리 여유의 별도 검토와 실제 폐루프/최종 게인 검증은 아직이다.

## v4 로컬 변경 파일

- 추가: `tools/run_motor_response_batch.ps1` (PC TTL 반복 수집 전용).
- 수정: `2026_Capstone/Inc/app_config.h`, `motor.h`, `2026_Capstone/Src/app_main.c`, `motor.c`, `commissioning.c`, `tools/test_motor_response.c`, `tools/test_response_commands.c`.
- 분석/문서 수정: `tools/analyze_commissioning.py`, `tools/test_commissioning_analysis.py`, `README.md`, `docs/STM32_COMMISSIONING.md`, `docs/PROJECT_INVENTORY.md`.
- Arduino/Backend, UART 프레임, 전역 fault mask/래치, 기존 STM32 빌드 산출물은 변경하지 않았다. 엔코더 DELTA를 v4 response에서만 차단 조건에서 제외한다. 파일 삭제, Git commit/push와 보드 업로드는 하지 않았다.

## v5 로컬 검증/변경 범위

- 추가: `Inc/body_pd.h`, `Src/body_pd.c`, `tools/test_body_pd.c`, `tools/run_body_pd_trial.ps1`, `tools/test_body_pd_trial.ps1`.
- 수정: `app_config.h`, `motor.h/.c`, `commissioning.h/.c`, `imu_shadow.h/.c`; 관련 C/Python 회귀 테스트, 로그 분석기, v4 batch 버전 인식, README/본 문서/인벤토리.
- ARM GCC 문법/경고 검사: 관련 소스 7개, 기능 ON/response 전체 OFF/body feedback만 OFF. 호스트 mock C 시험: 모델, 명령 상태 전이, PWM 활성 중 deadband 코스트·차체 pose/gyro 갱신, IRQ whole-window/pulse budget, stop/센서/보정 epoch 취소, feature OFF. Python 로그 분석 29개 시험과 PowerShell AST·mock 수신·무구동 계획 검사를 통과했다. STM32 ELF/bin link·map 검토·실제 v5 구동은 사용자 업로드 후 별도다.
- Arduino/Backend/UART 프레임/기존 ACTIVE 게인/기존 STM32 빌드 산출물은 변경하지 않았다. 파일 삭제·Git commit/push·보드 업로드는 하지 않았다.

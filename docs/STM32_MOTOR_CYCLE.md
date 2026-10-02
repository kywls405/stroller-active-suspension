# STM32 모터 단독 자동 반복 — 2026-10-01 v1

2026-10-02부터 **별도 opt-in 벤치 코드**이며 기본 업로드가 아니다. 최종 기본값은 [차체 PD / 웹 OFF 정지](STM32_FINAL_CONTROL.md)다. 이 벤치 동작은 `MOTOR_STANDALONE_CYCLE_MODE=1`을 명시적으로 선택한 빌드에만 해당한다. 제어/보정 실험이 아니라, 배터리로 MCU를 부팅하면 4개 모터를 단독 왕복 순회한다. Arduino·Backend·웹·핀맵·PWM sign은 수정하지 않았다.

## 동작

`초기화 → 전 출력 OFF 5초 → FL(+200ms / OFF 5초 / −200ms / OFF 5초) → FR → RL → RR → FL 반복`

- 양방향 duty 40%, 한 번에 1개, 방향마다 요청 200ms, 모든 방향/모터 전환에 최소 5초 전 출력 OFF.
- 기존 사용자 관찰상 +는 반시계·−는 시계다. 이번 소스 작성은 물리 방향/회전량 검증이 아니다.
- 웹 ON/OFF나 TTL arm 없이 자동 시작한다. 차체 IMU·좌석 IMU·Arduino heartbeat·엔코더 count가 시작 조건이 아니다.
- 기본 profile은 차체 MPU/IMU shadow/PD/엔코더 수집을 실행하지 않는다. 기존 UART에는 MCU 상태와 duty/EN이 전송되지만 차체 IMU는 invalid, 엔코더 count/speed는 미수집 값이다. Arduino 좌석 IMU는 기존 Arduino 코드의 별도 기능이다.
- 정상 8펄스 한 바퀴는 약 41.6초이며 초기 대기/스케줄 지연은 별도다. 같은 시간 왕복이 같은 회전량이나 원위치를 보장하지 않는다.

## 업로드와 시작

1. 모터 배터리를 분리한다. MCU가 USB로 켜져 있어도 모터 24V는 분리한다.
2. CubeIDE에서 기존 `2026_Capstone` 프로젝트 Refresh → Clean/Build → STM32 업로드한다. 전체 ELF 빌드와 업로드는 사용자가 수행한다.
3. USB 전원까지 포함해 MCU 전원을 완전히 끈 뒤 배터리로 다시 켠다. 기구는 무부하·중립·양방향 이동 여유가 있어야 하고 사람은 구동 범위 밖에서 감시한다.
4. 초기화 뒤 5초가 지나면 FL부터 자동으로 반복한다. 웹 버튼은 누를 필요가 없고 ON/OFF 모두 무시한다.

MCU 재부팅을 시작 기준으로 한다. 24V 연결 감지 입력이 없으므로 USB가 계속 MCU를 공급하면 배터리 재연결을 새 부팅으로 인식할 수 없다. STM32만 software/reset pin으로 다시 시작해도 watchdog reset이 아닌 경우에는 같은 자동 sequence를 실행한다.

## 정지와 남겨 둔 보호

**웹 OFF/브라우저 종료/Arduino 통신 단절은 정지 수단이 아니다.** 배터리를 분리하거나 TTL `stop`, `disarm`, `motor stop`, `diag stop`, `diag offcycle stop`, `estop`을 사용한다. TTL `status`/`diag offcycle status`는 읽기 전용 상태다. PD·manual·arm·fault clear·SD 구동 명령은 허용하지 않는다.

SysTick은 독립적으로 200ms deadline·foreground 30ms freshness·모터/내부/정지 fault를 검사하고 EN LOW/PWM 0으로 종료한다. 휴지는 실제 출력 OFF 완료 이후부터 센다. IRQ는 RAM만 기록하고 `#MOTORCYCLE,output/pwm`의 EN/CCR/ARR 기록은 모든 출력 OFF 중 UART로 출력한다. 요청/레지스터/tick 관측은 실제 핀 파형·전류·모터 회전 계측이 아니다.

명시적 정지·foreground 지연·모터 초기화 실패·blocking fault는 세션을 취소하고 App_Task/명령 복구/fault clear로 재시작하지 않는다. watchdog으로 시작된 부팅은 auto-start를 금지하며 원인 확인 후 전원 재시작을 권장한다. 별도의 수동 reset/전원 재시작은 새로운 부팅이므로 위의 시작 절차를 따른다. UART TX/센서 상태는 이 profile의 구동 권한이 아니지만, TTL RX overflow는 정지 명령을 놓칠 수 있어 출력 종료 사유다. 물리 비상정지 스위치·검증된 끝단 차단·실측 전류/전압 감시는 없으므로 무인/승차 운용 안전을 보증하지 않는다.

구동 중 MCU를 breakpoint/일시정지하거나 IRQ를 장시간 막지 않는다. CPU/tick이 멈추면 소프트웨어 200ms 종료를 보장할 수 없으며 timer/EN 출력이 남을 수 있다. 디버깅으로 MCU를 멈출 때는 모터 배터리를 먼저 분리한다.

## 제어 코드 보관 및 검증

원본 v8.4 차체 PD/OFFCYCLE v2는 [snapshot 안내](../backups/stm32-control-v8.4-offcycle-v2-20261001-161140/CONTROL_BACKUP.md)에 80개 파일과 SHA-256으로 보관했다. `MOTOR_STANDALONE_CYCLE_MODE=1`을 별도로 선택하면 제어 분기는 compile-time 제외되거나 비활성이고 모터-only App 경로만 실행한다. 최종 기본은 `=0`이고 OFF-cycle도 0이므로 차체 PD/웹 OFF 정지 경로다. 당시의 정확한 파일 snapshot을 자동 덮어씌우지는 않았다. 아래 검증은 벤치 버전 작성 당시 기록이다.

실제 driver/App/CLI/UART와 mock GPIO/timer/clock으로 명령 없는 2바퀴·200ms·방향/모터/RR→FL 5초·웹/reboot frame 무시·CLI stop·고장/초기화 실패·watchdog reset·준비 중 취소·tick wrap을 검사했다. legacy 상태 머신 4설정 회귀 및 PD/IMU/UART/IWDG 모의 검사도 통과했다. ARM 10소스×2프로필 문법/경고와 Python 67개 source/snapshot 검사를 통과했다. CubeIDE 전체 link/flash 및 이 코드의 실제 모터 반복/원위치/전원 안정성은 미검증이다.

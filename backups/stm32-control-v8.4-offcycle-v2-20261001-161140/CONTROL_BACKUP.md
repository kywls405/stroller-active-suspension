# STM32 제어 코드 보관 — v8.4 / OFFCYCLE v2

사용자 요청에 따라 배터리 자동 모터 반복 모드로 변경하기 **전**의 코드와 관련 문서를 보관한 로컬 snapshot이다. 원본 파일과 복사본의 SHA-256 일치를 확인했으며 `SNAPSHOT_SHA256.json`에 기록했다. Git commit/push·외부 업로드는 하지 않았다.

## 보관 내용

- `2026_Capstone/Inc`, `Src`, `Startup`, CubeIDE/CubeMX 설정, linker script: 차체 PD·IMU shadow·UART·CLI·OFFCYCLE v2와 MCU 초기화.
- `README.md`, `docs/STM32_COMMISSIONING.md`, `docs/PROJECT_INVENTORY.md`: 당시 제어 설정/시험 절차와 검증 범위.
- `tools/`의 관련 모의 검사: driver/상태 머신/UART/PD/IMU/IWDG 및 source guard.

차체 PD는 Kp=3.0/Kd=0.15, 양 축 시작 0.4°/250ms, 정지 0.15°/2°/s, ±40%·150~180ms, 휴지 1500ms, 10초 최대 2회/예약 360ms다. OFFCYCLE v2는 명시적 웹 OFF 뒤 4모터 각각 +40%·200ms / 5초 OFF / −40%·200ms / 5초 OFF 순회였다. UART age >500ms만 대기/복구했고 IMU/명령 authority/고장/명시적 정지는 자동 복구하지 않았다.

## 복원

이 폴더는 Drivers/Middlewares와 생성된 ELF를 포함한 독립 프로젝트가 아니다. 현재 workspace의 해당 상대 경로에 필요한 snapshot 파일을 복원한 뒤 CubeIDE에서 Clean/Rebuild해야 한다. 복원은 이번 작업에서 자동 실행하지 않는다. source/헤더/설정을 함께 복원하고, Arduino·웹은 별도로 변경하지 않는다.

같은 소스의 legacy 제어 경로는 업로드용 설정 `MOTOR_STANDALONE_CYCLE_MODE=0`으로 선택할 수도 있으나, 정확한 이전 파일 복원이 필요하면 이 snapshot을 기준으로 한다. 실제 최종 제어 성능/안전성은 아직 미검증이며 소프트웨어 검사 통과가 승차 안전 검증은 아니다.

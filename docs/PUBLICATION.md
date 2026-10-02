# 최종 제출 공개 범위 — 2026-10-02

저장소: `https://github.com/kywls405/stroller-active-suspension`, branch `main`.

## 포함

- 최종 STM32CubeIDE source/config와 필요한 HAL/CMSIS/FatFs 파일. vendor 저작권/라이선스 표기는 보존한다.
- 기존 Arduino 게이트웨이, 웹 backend/frontend/shared source와 설정 예제. 제어 계약·핀맵·운영 로직은 변경하지 않는다.
- 모의 검사/분석 도구, 최종 제어·과거 시험 문서, KiCad 원본 및 README 회로 이미지.
- v8.4 변경 전 80파일 snapshot, SHA-256 manifest. Git line-ending 변환도 금지해 원본 바이트를 보존한다.
- `Display_Video.mp4`와 최종 제출 보고서 PDF 원본. SHA-256/크기는 [제출 파일 manifest](SUBMISSION_ARTIFACTS.json)에 기록한다.

## 제외와 설정 차이

실제 `arduino_secrets.h`, `.env`, 운영 비밀값, 실행 DB·raw capture, node_modules/venv, Debug/ELF·빌드 산출물, 참가신청/구매 자료, 126MB 발표 편집 원본 PPTX는 공개하지 않는다. PDF/영상 내용은 수정하지 않는다.

현재 로컬 Arduino·웹은 시험용 인증 token을 코드의 기본값에도 담고 있었다. **운영 원본은 그대로 두고 공개 복사본에서만** 다음 파일의 기본 token을 `replace-with-device-token` 예제로 바꾼다:

- `arduino/RideLabTelemetry/AppConfig.h`
- `web/backend/app/config.py`
- `web/backend/simulator.py`
- `web/README.md`

Arduino Wi-Fi 예제 SSID도 `your-wifi-name`으로 바꾼다. 공개 소스 실행 시 자신만의 동일한 token을 Arduino/Backend에 설정하고 Wi-Fi 정보는 로컬 secrets 파일에만 입력한다. 예제 token은 보안용 비밀값이 아니다. 기존 실제 장치에 이번 공개용 token 예제를 업로드할 필요는 없다.

## 검증 기록

- Python source/snapshot 회귀 71개 통과.
- real C mock regression 10개 빌드/실행 통과: 최종 기본, response, feedback, web-disabled, OFF-cycle, standalone, PD, IMU, UART, IWDG.
- ARM GCC strict syntax/warnings: 11개 source × 3개 profile(최종/standalone/OFF-cycle) 통과.
- 최종 mock에서 ACTIVE OFF 직후 PWM/EN OFF 및 이후 fresh OFF 12초 동안 재출력/왕복 없음 확인.

MSVC host에서는 compile-time mode 분기의 상수 조건 경고 C4127만 제외하고 /W4 /WX로 검사한다. target ARM 검사는 -Wall -Wextra -Werror이다. 전체 CubeIDE link/flash와 최종 실기 응답/전원/기구/승차 안전은 이 작업에서 검증하지 않았다. public Git source와 제출 자료의 게시 여부는 commit/push 뒤 원격 ref로 별도 확인한다.

# RideLab 유모차 능동 서스펜션 대시보드

STM32/Arduino 통합 텔레메트리를 PC에서 수신해 실시간으로 표시하고, 선택한 구간을 SQLite에 기록·분석하는 로컬 전용 웹 애플리케이션입니다. 웹은 안전 조건을 거친 ACTIVE ON/OFF만 전달하며, raw duty나 위치 target을 직접 보내는 경로는 없습니다.

## 주요 파일

- `backend/app/main.py`: FastAPI 진입점과 REST/WebSocket 라우트
- `backend/app/discovery.py`: Arduino의 UDP Backend 자동 탐색 응답기
- `backend/simulator.py`: Arduino 대신 50 Hz 데이터를 보내는 가상 장치
- `frontend/app/page.tsx`: 실시간 대시보드 진입 화면
- `frontend/src/components/DashboardApp.tsx`: 실시간 카드·그래프·모터 UI
- `shared/telemetry.schema.json`: Arduino → Backend 데이터 계약
- `shared/sample-telemetry.json`: 개발/검증용 예제 packet

## 로컬 실행

아래 명령은 **VS Code의 PowerShell 터미널**을 기준으로 작성했습니다.

### 가상환경 생성과 실행 방식

다음 명령은 `.venv` 폴더를 생성합니다.

```powershell
python -m venv .venv
```

성공해도 일반적으로 아무 메시지가 출력되지 않으며 터미널 앞에 `(.venv)`가 붙지 않습니다. 이것은 오류가 아닙니다.

이 프로젝트는 아래처럼 `.venv` 안의 Python을 직접 호출하면 되므로, 가상환경을 별도로 활성화하지 않아도 실행할 수 있습니다.

```powershell
.\.venv\Scripts\python.exe --version
```

`Activate.ps1`은 `python`이라는 짧은 명령을 사용하고 싶을 때만 선택적으로 실행합니다.

### 최초 1회 설치

가상환경은 `web\backend\.venv` 하나만 사용합니다. `web\.venv`를 별도로 만들지 않습니다.

새 PowerShell 터미널을 열고 프로젝트 최상위 폴더에서 다음 명령을 실행합니다. 터미널 앞에 이미 `(.venv)`가 표시되어 있다면 먼저 `deactivate`를 실행한 뒤 진행합니다. 다른 가상환경이 활성화된 상태에서 기존 `.venv`를 다시 생성하면 Python 버전과 설치 패키지가 섞일 수 있습니다.

```powershell
cd web\backend
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".[test]"
```

이미 `web\backend` 폴더에 들어와 있다면 `cd web\backend`는 다시 실행하지 않습니다. 또한 `.venv`가 이미 만들어져 있다면 `python -m venv .venv`도 반복할 필요가 없습니다.

가상환경 Python이 정상인지 다음 명령으로 확인합니다.

```powershell
.\.venv\Scripts\python.exe -c "import sys; print(sys.executable)"
```

출력 경로가 아래처럼 `web\backend\.venv\Scripts\python.exe`로 끝나면 정상입니다.

```text
...\web\backend\.venv\Scripts\python.exe
```

PowerShell 프롬프트에 `(.venv)`가 표시되지 않아도 위 경로가 나오면 정상입니다.

원한다면 다음 명령으로 활성화한 뒤 `python`을 짧게 사용할 수도 있습니다.

```powershell
.\.venv\Scripts\Activate.ps1
python --version
```

### VS Code Python 인터프리터 선택

VS Code에서 Python 파일 실행과 새 터미널의 가상환경 자동 활성화를 사용하려면 다음처럼 선택합니다.

1. `Ctrl+Shift+P`를 누릅니다.
2. `Python: Select Interpreter`를 선택합니다.
3. `web\backend\.venv\Scripts\python.exe`를 선택합니다.
4. 기존 터미널을 닫고 새 PowerShell 터미널을 엽니다.

### 1. Backend 실행

PowerShell 터미널을 열고 실행합니다.

```powershell
cd C:\Users\yati0\OneDrive\Desktop\College\Bachelor_KU\2026_Capstone\web\backend
.\.venv\Scripts\python.exe -m uvicorn app.main:app --host 0.0.0.0 --port 8000
```

저장소의 `web/.env.example`을 `web/.env`로 복사하고 실제 Arduino token으로 바꾸면 됩니다. 기본 개발 token은 `replace-with-device-token`입니다.

Frontend 개발 서버가 3000번 포트를 사용할 수 없으면 Vite가 3001번으로 자동 이동할 수 있습니다. 기본 CORS 설정은 `localhost`와 `127.0.0.1`의 3000/3001을 모두 허용합니다. `.env`에 `FRONTEND_ORIGINS`를 직접 설정한 경우에도 실제로 연 Frontend 주소를 쉼표로 포함해야 기록/ACTIVE 요청이 차단되지 않습니다.

Backend는 TCP 8000번(WebSocket/REST)과 UDP 8001번(Arduino 자동 탐색)을 사용합니다. Windows 방화벽 질문이 표시되면 현재 사용하는 Private network에 대해 Python의 접근을 허용합니다. 별도 규칙이 필요하면 관리자 PowerShell에서 다음처럼 추가합니다.

```powershell
New-NetFirewallRule -DisplayName "RideLab Backend TCP 8000" -Direction Inbound -Action Allow -Protocol TCP -LocalPort 8000 -Profile Private
New-NetFirewallRule -DisplayName "RideLab Discovery UDP 8001" -Direction Inbound -Action Allow -Protocol UDP -LocalPort 8001 -Profile Private
```

### 2. 가상 Arduino 실행

실제 Arduino가 연결되지 않았을 때만 별도의 PowerShell 터미널에서 실행합니다.

```powershell
cd C:\Users\yati0\OneDrive\Desktop\College\Bachelor_KU\2026_Capstone\web\backend
.\.venv\Scripts\python.exe simulator.py
```

실제 Arduino를 사용하는 경우에는 `simulator.py`를 실행하지 않습니다.

### 3. Frontend 실행

또 다른 PowerShell 터미널에서 실행합니다.

```powershell
cd C:\Users\yati0\OneDrive\Desktop\College\Bachelor_KU\2026_Capstone\web\frontend
npm install
npm run dev
```

`npm install`은 최초 설치 또는 `package.json` 변경 후에만 필요합니다. 평소에는 `npm run dev`만 실행하면 됩니다.

브라우저에서 `http://localhost:3000`을 엽니다. Backend API 문서는 `http://localhost:8000/docs`에서 확인할 수 있습니다.

## 종료 방법

정상 종료는 실행한 PowerShell 창에서 각각 `Ctrl+C`를 누르는 방식이 가장 안전합니다.

1. `simulator.py` 창에서 `Ctrl+C` — 가상 텔레메트리 송신 중지
2. Uvicorn 창에서 `Ctrl+C` — Backend와 8000번 포트 종료
3. `npm run dev` 창에서 `Ctrl+C` — Frontend와 3000번 포트 종료

Backend를 껐는데 나중에 다시 실행했을 때 곧바로 가상 데이터가 들어오면, 이전 `simulator.py` 창이 아직 실행 중인 것입니다. 해당 창에서도 반드시 `Ctrl+C`를 누릅니다.

8000번 포트가 이미 사용 중이라는 `WinError 10048`이 나오면 기존 서버의 PID를 확인합니다.

```powershell
netstat -ano | Select-String ':8000'
```

출력의 마지막 숫자가 PID입니다. 예를 들어 PID가 `2136`이라면 다음처럼 종료합니다.

```powershell
Stop-Process -Id 2136
```

PID는 실행할 때마다 달라지므로 실제 출력에 나온 숫자를 사용합니다. 종료 후 `netstat` 명령에서 `LISTENING` 항목이 사라졌는지 확인하면 됩니다.

## 검증

```powershell
cd web/backend
.venv\Scripts\python.exe -m pytest -q

cd ../frontend
npm run build
```

## 연결 계약

Arduino는 Wi-Fi 연결 후 서브넷 broadcast 주소의 UDP 8001번으로 다음 요청을 보냅니다.

```text
RIDELAB_DISCOVER_V1|stroller-01|<NONCE>
```

Backend는 요청을 보낸 Arduino에 다음 응답을 보냅니다. Arduino는 문자열에 IP를 넣지 않고 **응답 패킷의 발신 IP**를 Backend 주소로 사용합니다.

```text
RIDELAB_BACKEND_V1|stroller-01|<NONCE>|8000
```

발견 이후 Arduino WebSocket 주소:

```text
ws://<PC_IP>:8000/ws/device/stroller-01?token=<DEVICE_TOKEN>
```

Browser WebSocket 주소:

```text
ws://<PC_IP>:8000/ws/live
```

백엔드는 200 ms 이후 지연, 500 ms 이후 연결 끊김으로 판단합니다. 기록 버튼을 누른 세션만 `backend/data/stroller.db`에 저장되며 CSV에는 PC/Arduino/STM32 시간과 모든 센서·모터 필드가 포함됩니다.

## 실시간 저감률 표시

실시간 저감률은 기본 8초 구간의 가속도 크기에서 평균을 제거한 RMS를 계산한 뒤, 차체·좌석 RMS 각각에 시정수 1.5초의 평활화를 적용해 표시합니다. 차체 저진동 기준의 초기값은 0.05 m/s²이며, 설정 화면에서 실제 정지 노이즈에 맞춰 조정할 수 있습니다. 원 안은 항상 % 형식이며 저진동 구간에서는 0% 대신 `—%`와 산출 대기 안내를 표시합니다. 실제 차체·좌석 RMS는 오른쪽에 표시합니다. 기준의 80% 미만에서 저감률을 숨기고 120% 이상에서 복귀하는 여유 구간을 둡니다. 두 IMU의 동일 구간 데이터가 쌓여야 계산하며, 센서 누락이나 500 ms 초과 수신 단절 뒤에는 구간을 다시 채웁니다. 음수 저감률은 진동 증폭으로 유지합니다. 이 처리는 실시간 화면 전용이며, 원본 그래프·저장 데이터·세션 분석 값은 변경하지 않습니다.

## STM32 모터 값 표시 계약

엔코더 결선·계측 이상이 해결될 때까지 대시보드와 세션 재생에서는 각도·count·speed·position target/error 값을 표시하지 않습니다. 실시간 모터 카드에는 FL/FR/RL/RR별 STM32 적용 duty와 PWM/COAST 상태를 남기고, 세션 재생에는 적용 duty 그래프를 표시합니다. 실시간 빨간 fault 배너는 `0x0800` 단독일 때 숨기고, 다른 fault가 함께 있으면 그 fault만 표시합니다. STM32의 `SYSTEM STATE`와 수신·저장되는 원본 fault/엔코더 텔레메트리는 그대로 보존합니다.

모터 배열 순서는 전체 경로에서 `0=FL`, `1=FR`, `2=RL`, `3=RR`로 고정됩니다.

| 화면 값 | STM32 원본 | 의미 |
|---|---|---|
| Applied duty | `MotorState.applied_command` | RPWM/LPWM에 실제 반영된 부호 포함 정규화 duty |
| Count | `Encoder_GetRelativeCount()` | 영점 기준 상대 엔코더 count |
| Speed | `Encoder_GetSpeedCountsPerSecond()` | 엔코더 counts/s |
| Enabled | `MotorDriver_IsEnabled()` | 해당 채널 EN 출력 상태 |
| Limit active | 모터별 위치 한계 비교 | 설정된 위치 한계 도달 여부 |

현재 STM32는 `MOTOR_SEQUENCE_TEST_MODE=1`로 4모터 결선을 확인하는 단계입니다. 유효한 차체 IMU 샘플 이후 5초를 기다린 다음 `FL → FR → RL → RR → FL+RR → FR+RL`을 한 번만 실행합니다. 개별 출력은 `+0.30`으로 250 ms, 대각선 복귀 출력은 `-0.30`으로 250 ms이며 각 단계 사이에는 1초 전체 OFF가 들어갑니다. 동시에 활성화되는 모터는 최대 2개입니다. 이 시험 모드에서는 웹 ACTIVE 요청보다 시퀀스가 우선하지만 텔레메트리와 대시보드 표시는 계속 동작합니다.

시험 모드를 해제한 뒤의 일반 ACTIVE 경로는 현재 `ACTIVE_DEMO_FRONT_ONLY=1` 설정 때문에 FL/FR만 실제 구동 대상으로 선택하며 RL/RR은 COAST/0 duty로 표시되는 것이 정상입니다. 좌석 IMU 장착 축/부호가 확정되기 전에는 일반 ACTIVE 빌드를 막습니다.

확인된 차체 MPU6050 raw 좌표는 `+X=차체 우측`, `+Y=차체 후방`, `+Z=아래쪽`이며 정지 시 `az≈-9.8 m/s²`입니다. ACTIVE 제어 내부에서는 `+X=전방`, `+Y=우측`, `+Z=아래`로 변환합니다. Frontend는 텔레메트리의 raw 센서 값과 모터 값을 재계산·clamp하지 않고 STM32 → Arduino → Backend로 전달된 배열을 같은 인덱스와 부호로 표시합니다. 따라서 모터 OFF 상태에서 큰 엔코더 count/speed가 표시되면 UI 오류로 숨기지 않고 실제 입력 결선 또는 노이즈 진단 대상으로 취급합니다.

# Raspberry Pi 5용 배관 탐사 로봇 B안

Python이 Pi 5의 카메라 영상에서 균열·퇴적물·이물질을 찾고, C가 거리·자세·조종 명령과 결합해 바퀴를 제어한다. 기본 실행은 모의 주행이다. 아래 설치 예시는 Raspberry Pi OS **Bookworm 64비트**를 기준으로 한다.

### Pi 4와 Pi 5의 차이

| 구성 | Pi 5에서 할 일 |
|---|---|
| C 제어와 프로세스 간 통신 | Pi 5에서 `make`로 제어기와 `libpipeipc.so`를 함께 빌드한다. 스레드 4개, Mutex, 공유 메모리, UDP 조종 방식은 공통이다. |
| AX-12A 구동 모터 | 기존 USB–TTL 반이중 어댑터(예: U2D2의 3핀 TTL 포트)를 사용한다. `ls -l /dev/serial/by-id/`로 어댑터를 식별하고 해당 전체 경로를 `DXL_PORT`에 넣는다. by-id 항목이 없으면 어댑터를 뺐다 꽂아 확인한 `/dev/ttyUSB0` 등의 경로를 쓴다. 이 구성에서는 GPIO UART 설정이 필요 없다. 모터 전원은 별도로 공급한다. |
| PCA9685·거리·자세 센서 | `sudo raspi-config`의 Interface Options에서 I2C를 켠다. 기본 헤더에서 SDA는 GPIO2(물리 핀 3), SCL은 GPIO3(핀 5)이다. `i2cdetect -l`로 버스 목록을 확인하고, ToF·IMU 드라이버가 실제로 노출한 측정 파일을 지정한다. |
| Camera Module 3 | 전원을 끈 상태에서 카메라 쪽 15핀과 Pi 5 CAM/DISP 쪽 22핀을 잇는 Standard–Mini **카메라용** 케이블을 연결한다. `--list-cameras`에서 보이는 번호를 `--camera`에 준다. 한 대만 인식되면 일반적으로 0이다. 번호는 물리 커넥터 라벨과 별개다. |
| 전원 | Pi 5 권장 전원은 5 V·5 A USB-C다. 기존 24 V 테더와 DC-DC 변환기를 쓴다면 Pi 입력 전압과 공급 가능 전류를 카메라·모터 동작 중 확인한다. |

## 1. 부품 없이 실행하기

압축을 푼 뒤 `Makefile`이 있는 디렉터리에서 실행한다. Python 3.9 이상을 사용한다. 모의 실행은 Python 표준 라이브러리만 사용한다.

**Raspberry Pi OS / Linux**

~~~sh
sudo apt install build-essential
make
make test
~~~

**Windows 10/11, Visual Studio 2022**

시작 메뉴에서 **x64 Native Tools Command Prompt for VS 2022**를 연다. C++ 데스크톱 개발 도구와 64비트 Python이 필요하다.

~~~bat
build_windows.cmd
python tests\integration.py
~~~

통합 시험은 C 제어기와 Python 발행기를 실행해 동일 프레임 반복, 서로 다른 두 프레임, 감속·정지, 재개, 전후진, 휠 조절, 장애물, AI 갱신 중단, UDP 단절, LED 밝기 명령, IMU 롤 보정, 측정 로그 기록을 확인한다. 시험을 진행할 때는 수동으로 실행한 제어기와 발행기를 먼저 종료한다.

**직접 조종하기** — 터미널 세 개를 같은 폴더에서 연다.

| 터미널 | Pi / Linux | Windows |
|---|---|---|
| 1. C 제어 | `./build/robot` | `build\robot.exe` |
| 2. Python 검출 | `python3 py/vision.py --scene clear` | `python py\vision.py --scene clear` |
| 3. 지상국 | `python3 py/station.py` | `python py\station.py` |

1. 지상국에서 `status`를 입력한다. 정상 영상과 거리값이 들어오면 `DISARMED` 상태가 된다.
2. `arm`을 입력한 후 `status`에서 `READY`를 확인하고 `drive 40`을 입력한다. `speed`가 40이면 전진 출력을 지시한 것이다. 응답은 명령 수신 시점의 상태이므로 제어 반영 여부는 다음 `status`에서 확인한다.
3. `simdist 100`을 입력하면 거리 100 mm에서 `OBSTACLE`로 정지한다. `simdist 1000`으로 복구해도 정지를 유지한다. `arm`을 다시 입력해야 한다.
4. `wheel 250`은 250 mm **시험관용 프리셋**이다. 정지 확인 후 네 바퀴를 끝까지 수축(`wheel_phase` = HOME)한 뒤 바퀴별 측정 시간만큼 확장(EXPAND)하고 서보 신호를 끈다. 그동안과 이후 정착 시간(SETTLE)에는 주행 출력을 0으로 유지한다. 도중에 `stop`하거나 정지 조건이 생기면 서보 신호를 즉시 끄고 `wheel`을 0(직경 모름)으로 바꾼다. `wheel` 상태값은 시간으로 맞춘 값이며 실제 휠 직경 측정값은 아니다.
5. `light 60`은 LED 밝기를 60%로 바꾼다. 주행 명령과 독립이다. 모의 실행에서는 `simroll 10`으로 롤 각도를 흉내 낼 수 있다 (롤 보정은 `PIPE_ROLL_GAIN`을 줄 때만 동작).
6. 지상국을 `quit`로 종료한다. 다른 두 프로그램은 Ctrl+C로 종료한다.

**결함 장면을 바꾸는 시연** — 텍스트 파일 `scene.txt`를 만들고 `clear` 한 단어를 넣는다. 터미널 2에서 `python3 py/vision.py --scene-file scene.txt --fps 2`를 실행한다. 주행 중 파일 내용을 `crack`, `foreign`, `deposit`, `rust` 중 하나로 바꾼다. `crack`(균열)·`foreign`(이물질)은 첫 검출에서 감속하고 같은 종류가 두 프레임 연속 확인되면 정지한다. `deposit`(침전물)·`rust`(녹·결절)는 보이는 동안 감속만 하고 정지하지 않는다. 정지 후에는 `clear`로 바꾸고 `arm`을 입력하거나, 결함이 보이는 채로 `pass`를 입력해 천천히 지나갈 수 있다. Windows에서는 파일을 UTF-8로 저장하고 `python`을 사용한다.

## 2. 코드에서 Mutex 찾기

| 파일 | 맡은 기능 |
|---|---|
| `c/robot.c` | C 스레드 4개, 상태·명령 공유, UDP 지상국 통신 |
| `c/policy.c` | 워치독, 결함 반복 확인, 정지 우선순위와 재개 조건 |
| `c/ipc.c` | 최신 검출 결과 1개를 공유 메모리에서 읽고 쓰는 C 인터페이스 |
| `c/devices.c` | AX-12A 통신, PCA9685 출력, ToF·IMU 값 읽기 |
| `py/vision.py` | Python 모의 발행기, Pi 카메라 입력, YOLO 추론 및 결함 기록 |
| `py/station.py` | 노트북 조종 및 상태 조회. 0.1초 간격으로 연결 확인 메시지 전송 |
| `py/preview.py` | 브라우저로 최신 검출 영상을 확인하는 선택 기능 |
| `py/train_export.py` | 팀 데이터로 YOLO 학습 후 NCNN 형식으로 변환 |

C 제어 루프의 목표 주기는 20 ms(50 Hz)다. 센서·서보 스레드가 I2C 장치를, 모터 스레드가 AX 시리얼 포트를 전담한다. 주기는 하드웨어와 AI 부하에 따라 달라진다.

| C Mutex | 기록하는 쪽 | 읽는 쪽 | 함께 보호하는 값 |
|---|---|---|---|
| `sensor_mutex` | 센서 스레드 | 제어·통신 스레드 | 전방 거리, 기울기, 측정 시각, 유효 여부 |
| `command_mutex` | 통신 스레드 | 제어 스레드 | 속도, 휠 프리셋, 수신 시각, 정지·재개 요청 번호 |
| `actuator_mutex` | 제어·모터·센서 스레드 | 모터·센서·통신·제어 스레드 | 최종 출력(롤 보정·LED 포함), 모터 정지 확인, 서보 이동 상태, 측정 제어 주기, 상태 보고용 복사본 |

예를 들어 `sensors()`는 잠금 밖에서 측정한 뒤 `sensor_mutex`를 잡고 구조체 전체를 교체한다. `control()`도 같은 Mutex를 잡고 구조체를 지역 변수에 복사한다. 제어 스레드는 거리와 측정 시각이 같은 갱신에서 나온 값임을 보장받고, 잠금을 풀고 판단한다. `run_mutex`는 종료 여부만 보호한다.

Python 프로세스는 `ctypes`로 작은 C 라이브러리를 호출한다. Pi에서는 `shm_open`과 `mmap`으로 공유 공간을 열고 초기값 1인 네임드 세마포어로 48바이트 결과 하나를 보호한다. 정상 프레임도 기록한다. C는 `sem_trywait`로 최신 결과를 복사하며 잠금 대기가 길어져도 제어 루프를 계속 돈다. Windows에서는 같은 데이터 형식을 Windows 공유 메모리·세마포어와 배타적 SRW 잠금으로 시험한다.

## 2-1. 측정 로그 (최종 발표 수치)

환경변수 `PIPE_LOG_DIR`에 폴더를 주고 제어기를 실행하면 두 CSV를 남긴다. 파일마다 쓰는 스레드는 하나이고 Mutex 밖에서 기록한다.

| 파일 | 쓰는 스레드 | 내용 |
|---|---|---|
| `control.csv` | 제어 | 주기마다 실제 주기(ms), 판단 결과, 출력, 롤 보정값, AI 결과 나이, 거리, 롤 |
| `stops.csv` | 모터 | 주행 중 0 출력이 나간 순간의 원인과, CRACK·BLOCKAGE일 때 **확정 프레임 촬영 → 모터 0 명령**까지 걸린 시간 |

~~~sh
mkdir -p logs
PIPE_LOG_DIR=logs ./build/robot
python3 py/report.py logs
~~~

모의 통합 시험(이 저장소의 기준 환경)에서는 제어 주기 평균 20 ms, 확정 프레임→정지 명령 수십 ms가 나왔다. 실물 값은 AI 추론과 함께 Pi에서 다시 잰다.

## 2-2. IMU 롤 보정 (좌우 바퀴 싱크)

관 안에서 좌우 속도 차이로 차체가 관 둘레를 따라 돌면 IMU 롤 각도가 변한다. `PIPE_ROLL_GAIN`(롤 1°당 출력 %)을 주면 제어 스레드가 `trim = gain × roll`(데드밴드 `PIPE_ROLL_DEADBAND`, 상한 `PIPE_TRIM_MAX`)을 계산하고 모터 스레드가 1번 모터에서 빼고 2번 모터에 더한다. 후진에서는 부호를 뒤집는다. 기본값 0은 보정 끔이다. 부호와 크기는 시험관 직진 시험에서 정한다. 같은 쪽 앞뒤 바퀴는 벨트로 묶여 있으므로 앞뒤 지름 차이는 이 보정으로 고칠 수 없고 기구 보정이 필요하다.

## 3. 주행 판단 기준

아래 수치는 시제품 초기 설정이다.

| 입력 조건 | 출력 |
|---|---|
| 유효한 조종 패킷이 500 ms 넘게 끊김 | CMD_TIMEOUT, 정지 |
| 센서값 무효 또는 측정 후 300 ms 초과 | SENSOR_STALE, 정지 |
| 전방 거리가 설정한 기준 이하 | OBSTACLE, 정지 |
| AI 프레임이 없거나 촬영 시작 후 1,500 ms 초과 | AI_STALE, 정지 |
| 신뢰도 `PIPE_AI_CONF`(기본 0.35) 이상 결함 1프레임 (4종 모두) | 요청 출력의 50%로 감속 |
| 균열·이물질이 서로 다른 연속 프레임 2개에서 검출 | 균열은 CRACK, 이물질은 BLOCKAGE로 정지 |
| 침전물·녹이 계속 검출 | 감속만 유지 (정지하지 않음). 검출 장면은 `vision.py`가 사진과 `events.jsonl`로 기록 |
| 정지 후 `pass` 입력 (정지 상태, 결함이 보여도 됨) | 무장하고 `PIPE_PASS_MS`(기본 10초) 동안 균열·이물질로 정지하지 않음. 그동안 결함이 보이면 50% 감속, 상태 `PASS`. 시간이 끝났는데 아직 보이면 다시 정지 |
| 두 모터가 200 ms 이상 정지 상태이고 휠 프리셋이 새로 요청됨 | 끝까지 수축 → 바퀴별 시간만큼 확장 → 서보 신호 끔, 정착 시간까지 주행 금지 |
| 휠 조절 중 무장 해제(STOP 또는 정지 조건) | 서보 신호 즉시 끔, 휠 상태 0(직경 모름) |

정지 후에는 원인을 해소하고 `arm`을 다시 입력해야 한다. `arm`은 균열·이물질이 화면에 보이는 동안 거부된다. 운용자가 영상으로 확인하고 지나가기로 했다면 `pass`를 쓴다. 침전물·녹만 보일 때는 `arm`이 받아들여진다. 거리 센서(OBSTACLE)·통신·센서 정지는 `pass` 중에도 그대로 동작한다. 지상국의 `stop`도 잠금 정지를 요청한다. `drive 0`은 출력만 0으로 바꾼다. 지상국의 통신이 살아 있는 동안 마지막 속도 명령이 유지된다. 실물 구동에서는 `speed`가 방향을 포함한 **구동 출력 명령의 백분율**이다. AX-12A 휠 모드의 출력 제어 특성상 실제 RPM이나 차체 속도를 뜻하지 않는다.

## 4. 카메라와 실제 결함 모델 연결

1. PC의 학습 환경에서 `python -m pip install ultralytics`로 학습 도구를 준비한다. 정상 장면과 4개 결함 클래스(균열·침전물·이물질·녹)를 촬영하고 YOLO 라벨을 작성한다. 촬영 시퀀스 단위로 학습·검증 데이터를 나눈다.
2. `dataset.example.yaml`의 경로를 실제 데이터 폴더로 고친다. 각 `images/train`, `images/val` 이미지에 대응하는 YOLO 라벨은 `labels/train`, `labels/val`에 둔다. 학습용 사진·가중치는 패키지에 포함하지 않았다.
3. `python py/train_export.py dataset.example.yaml --epochs 50 --imgsz 320`으로 학습과 변환을 실행한다. 출력된 NCNN 디렉터리 전체를 Pi로 복사한다.
4. Raspberry Pi OS에서 Camera Module 3를 활성화하고 `rpicam-hello --list-cameras`로 장치를 확인한다. Pi의 Python 가상환경은 시스템의 Picamera2를 읽을 수 있어야 한다. 아래는 준비 예다.

~~~sh
sudo apt install python3-picamera2 python3-opencv python3-venv rpicam-apps i2c-tools
python3 -m venv --system-site-packages .venv
. .venv/bin/activate
python py/vision.py --list-cameras
python -m pip install ultralytics ncnn
python -c "import cv2, ncnn; from picamera2 import Picamera2; from ultralytics import YOLO"
make
python py/vision.py --mode camera --camera 0 --model ./best_ncnn_model --preview ./preview/latest.jpg
~~~

C 제어기는 별도 터미널에서 실행한다. `--preview`를 주면 최신 검출 화면을 JPEG로 갱신한다. `python py/preview.py ./preview/latest.jpg --bind 192.168.10.2` 실행 후 노트북에서 http://192.168.10.2:8080/ 을 열면 된다(예시 주소). 결함 프레임과 시각·신뢰도·영역 좌표는 `events/`에 기록한다. 동일 종류가 계속 검출되면 최소 2초 간격으로 기록한다.

**학습 사진 촬영:** 부식처럼 색으로 판단하는 결함은 자동 노출·화이트밸런스 때문에 같은 결함도 다르게 찍힌다. LED를 켠 상태에서 값을 정해 학습 촬영과 검사에 똑같이 준다. 촬영 폴더에 `camera_settings.json`이 함께 저장된다.

~~~sh
# 학습 사진 촬영 (0.5초 간격, Ctrl+C로 종료)
python py/vision.py --mode capture --out captures/run1 --exposure-us 8000 --gain 2.0 --awb-gains 1.8,1.5
# 검사 때도 같은 값
python py/vision.py --mode camera --model ./best_ncnn_model --exposure-us 8000 --gain 2.0 --awb-gains 1.8,1.5
~~~

위 수치는 예시다. 시험관에서 LED 밝기를 정한 뒤 정한다.

### 공개 데이터로 만든 1차 모델 (`models/pipe_v1_ncnn_model`)

저장소에 바로 쓸 수 있는 1차 모델을 넣어 두었다. 덕트 촬영 데이터를 더해 다시 학습하기 전까지 시험용으로 쓴다.

~~~sh
python py/vision.py --mode camera --model models/pipe_v1_ncnn_model --preview ./preview/latest.jpg
~~~

- **데이터:** [Sewer Defects](https://universe.roboflow.com/sewage-defect-detection-s68df/sewer-defects-u8zwz) v1 (Sewage Defect Detection, Roboflow Universe, **CC BY 4.0**). 하수관 내부 CCTV 사진 978장. 데이터는 저장소에 넣지 않고 출처만 적는다.
- **클래스 변환:** `datasets/class_map.sewer_defects.json` (Crack→crack, Debris→deposit, Obstacle→foreign). Buckling·Hole·Joint offset·Utility intrusion은 제외. 녹(rust) 학습 데이터는 아직 없다.
- **합치기:** `python py/merge_datasets.py <압축 푼 폴더> --map datasets/class_map.sewer_defects.json --out merged` → 사진 636장(학습 502 / 검증 68 / 테스트 66). 덕트 촬영 사진(`vision.py --mode capture` 파일 이름)은 촬영 세션 단위로 나뉜다.
- **학습:** yolo11n, imgsz 320, 80 epoch (가장 좋은 지점 58 epoch). 검증 mAP50 0.62, 정밀도 0.65, 재현율 0.57.
- **신뢰도 기준:** F1이 가장 높은 지점이 신뢰도 약 0.35여서 `PIPE_AI_CONF` 기본값을 0.35로 둔다. 0.60에서는 검증 세트 균열의 약 20%만 잡혔다. `vision.py`와 C 제어기가 같은 `PIPE_AI_CONF`를 읽는다. 덕트에서 오탐·미탐을 보며 조정한다.
- **한계:** 하수관(콘크리트·도관) 사진으로 학습했으므로 GI 덕트에서는 정확도가 떨어질 수 있다. 덕트 안 촬영 데이터를 더해 `--base`에 1차 `best.pt`를 주고 다시 학습한다.

학습 모델 클래스 이름은 `crack`, `deposit`, `foreign`, `rust`를 사용한다. 이름이 다르면 예를 들어 `{"균열":"crack","침전물":"deposit","이물질":"foreign","녹":"rust"}`를 JSON 파일로 저장한 뒤 `--labels labels.json`으로 전달한다. 정지 클래스인 `crack`, `foreign`이 없는 모델은 시작을 거부하고, `deposit`, `rust`가 없으면 경고만 출력한다. 모델이 여러 물체를 검출하면 제어기에는 균열 → 이물질 → 녹·침전물 순으로 우선해 한 건을 보내고(같은 순위면 신뢰도 순) 저장 영상에는 전체 검출을 표시한다.

## 5. 실제 로봇 연결

첫 동작 시험은 바퀴를 띄우고 수행한다. 실물 모드는 카메라 발행기의 유효한 프레임을 요구한다. 직접적인 모터·전원 고장은 소프트웨어 워치독으로 정지를 보장할 수 없으므로 실험대에서 전원을 차단할 수 있어야 한다.

- **AX-12A 2개**는 TTL 반이중 USB 어댑터와 ROBOTIS C SDK를 사용한다. 실제 통신 속도, 모터 ID, 정방향 부호와 출력 상한을 입력한다. 두 모터를 Wheel Mode에 설정하고 읽기·쓰기에 대한 Status Return Level을 2로 맞춘다. 프로그램은 두 각도 제한 레지스터가 모두 0인지 확인한다. 오른쪽·왼쪽 모터는 장착 방향에 맞춰 부호를 보정한다.
- **PCA9685**는 전용 보드의 채널 0~3을 사용하고 공칭 25 MHz 클록에서 약 50 Hz PWM을 생성한다. 휠 서보는 **360° 연속회전형**이라 펄스 폭이 위치가 아니라 **회전 속도**다. 그래서 펄스를 걸어 둔 채로 두지 않고, 시간이 끝나면 해당 채널을 **신호 없음(full off)** 으로 바꾼다. 웜이 자가 잠금이라 신호가 없어도 직경이 유지되고, 정지 펄스가 서보마다 달라 생기는 미세 회전도 없다.
  - `WHEEL_STOP_US_CH0~3`: 서보별 정지 펄스(아두이노 시험 스케치의 `[`/`]`로 맞춘 값, 보통 1480~1520)
  - `WHEEL_DIR_CH0~3`: 정지 펄스보다 큰 쪽이 확장이면 1, 수축이면 -1
  - `WHEEL_SPEED_US`: 정지 펄스 대비 차이(속도). 끝까지 수축할 때 서보가 막힌 채로 힘을 주는 시간이 짧도록 느리게 시작한다
  - `WHEEL_HOME_MS`: 어느 위치에서든 끝까지 수축하는 데 걸리는 시간 + 여유 1~2초 (네 바퀴 공통 기준점)
  - `WHEEL_200_MS_CH0~3`, `WHEEL_250_MS_CH0~3`: 수축 끝에서 각 내경에 맞을 때까지의 확장 시간. **바퀴마다 따로** 재서 넣는다 (같은 쪽 앞뒤 바퀴는 벨트로 묶여 있으므로 직경을 맞추는 핵심 값)
  - 소프트웨어는 서보 위치를 직접 측정하지 않는다. 시간 기준이므로 매번 수축 끝에서 다시 시작해 오차가 쌓이지 않게 했다.
- **ToF·IMU**는 원안에 정확한 칩 모델이 없어 Linux IIO/sysfs에 드라이버가 제공하는 수치 파일을 읽도록 구현했다. `/sys/bus/iio/devices/iio:device*/name`에서 장치를 식별하고 거리값 경로, mm 환산계수, 같은 단위인 가속도 3축 경로를 넣는다. IMU 기울기는 센서 X축 기준이며 장착 방향에 맞춰 조정한다. 다른 인터페이스를 사용하는 센서는 `devices_sense()`를 해당 드라이버에 맞춰 바꿔야 한다.
- **LED**는 PCA9685가 아니라 Pi의 하드웨어 PWM(sysfs)으로 밝기를 조절한다. PCA9685는 서보용 50 Hz로 고정되어 있어 LED를 50 Hz로 깜빡이면 카메라 영상에 줄무늬·깜빡임이 생긴다. PWM 채널을 미리 export하고 `LED_PWM`에 채널 폴더(예: `/sys/class/pwm/pwmchip0/pwm2`), `LED_PERIOD_NS`에 주기를 넣는다. LED 드라이버 DIM 입력이 받는 주파수 범위를 확인한다. 비워 두면 LED 제어 없이 실행한다.
- **지상국**은 한 대만 연결한다. 제어기는 설정한 노트북 IP의 UDP만 수신한다. 실습용 전용 이더넷에서 사용한다.

DYNAMIXEL C SDK는 Pi에서 빌드한다. 공식 SDK의 ARM용 Makefile을 사용하는 예시는 다음과 같다. 프로젝트 폴더에서 실행한다. 이미 CMake 방식으로 `/usr/local/include/dynamixel_sdk_c`와 `libdxl_c.so`를 설치했다면 `make hardware`로 바로 빌드할 수 있다.

~~~sh
sudo apt install git build-essential
git clone --depth 1 https://github.com/ROBOTIS-GIT/DynamixelSDK.git ../DynamixelSDK
make -C ../DynamixelSDK/c/build/linux_sbc
sudo make -C ../DynamixelSDK/c/build/linux_sbc install
sudo ldconfig
make hardware DXL_INC=../DynamixelSDK/c/include/dynamixel_sdk DXL_LIB=-ldxl_sbc_c
~~~

`--check-hardware`는 시리얼·I²C 장치 경로의 접근 권한을 확인하고 ToF·IMU를 한 번 읽는다. 모터나 서보에 명령을 보내지 않으므로 이 단계에서 모터 응답이나 서보 동작까지 확인되지는 않는다. 이 점검에는 장치 경로와 거리 환산계수만 필요하다. 주행을 시작할 때는 모터 설정과 채널별 서보 보정값도 채워야 한다.

~~~sh
cp hardware.env.example hardware.env
nano hardware.env
set -a
. ./hardware.env
set +a
./build/robot-hw --check-hardware
# 예시 IP. 마지막 두 인수는 시험으로 정한 정지 거리(mm)와 서보 신호를 끈 뒤 주행 전 정착 시간(ms).
./build/robot-hw --hardware 192.168.10.2 192.168.10.1 43771 180 300
~~~

Pi의 다른 터미널에서는 위 카메라 발행기를 실행한다. 노트북에서는 `python py/station.py --host 192.168.10.2`로 접속한다. 두 프로세스는 Pi에서 같은 사용자로 실행한다. 네임드 세마포어를 소유한 프로세스가 비정상 종료되어 결과가 계속 멈춰 있으면 제어기를 정지한 뒤 다시 실행해 IPC 객체를 재생성한다.

## 5-1. 바퀴 서보 측정 (`build/servo-test`)

연속회전 서보(MG90S 360° 등)는 같은 모델이라도 개체마다 정지 펄스와 속도가 다르다. 로봇 전체가 연결되지 않아도 PCA9685와 서보 전원(6 V)만 있으면 측정할 수 있다. 최종 값은 아두이노가 아니라 이 경로(PCA9685, 6 V)로 잰다. 클럭 오차와 전원이 실제 주행과 같아야 하기 때문이다.

~~~sh
make servo-test
PCA_BUS=/dev/i2c-1 PCA_ADDR=0x40 ./build/servo-test     # 하드웨어 없이 연습: --dry-run
~~~

| 명령 | 동작 |
|---|---|
| `us CH N` | 채널 CH에 N µs 펄스를 계속 보낸다 |
| `run CH N MS` | N µs를 MS 밀리초 동안 보내고 끈다 (실제 걸린 시간 출력) |
| `sweep CH A B STEP HOLD` | A→B µs를 STEP씩 바꾸며 HOLD ms씩 유지 |
| `off [CH]` / `q` | 신호 끄기 / 종료(모든 채널 끔). Ctrl+C도 모두 끈다 |

1 tick은 약 4.88 µs라 펄스는 약 5 µs 단위로만 바뀐다. **서보를 로봇에 달기 전, 또는 바퀴를 띄운 상태에서** 아래 순서로 재서 `hardware.env`에 적는다.

1. **정지 펄스 (`WHEEL_STOP_US_CHx`)**: `sweep 0 1440 1560 5 1500`. 멈춰 있는 구간(데드밴드)의 처음과 끝 값을 적고 그 가운데를 쓴다. 예: 1490~1510에서 멈춤 → 1500.
2. **방향 (`WHEEL_DIR_CHx`)**: 바퀴 메커니즘에 단 뒤 `run 0 <정지+150> 1000`. 바퀴가 커지면 1, 작아지면 -1.
3. **속도 (`WHEEL_SPEED_US`)**: 처음에는 150으로 시작한다. 끝에 닿았을 때 서보가 세게 버티면 줄인다.
4. **수축 시간 (`WHEEL_HOME_MS`)**: 가장 크게 벌린 상태에서 `run 0 <정지-방향×속도> 30000`, 끝에 닿는 순간의 시간을 재고 1~2초를 더한다. 바퀴 네 개 중 가장 긴 값을 쓴다.
5. **확장 시간 (`WHEEL_200_MS_CHx`, `WHEEL_250_MS_CHx`)**: 시험관 안에서 매번 끝까지 수축한 뒤 `run 0 <정지+방향×속도> 1500`처럼 시간을 조금씩 바꿔 가며, 패드가 관에 막 닿는 시간을 바퀴마다 따로 잰다. 바퀴끼리 값을 복사하지 않는다.

## 검증 범위와 참고 자료

Windows x64에서 C 제어기와 IPC DLL을 다시 빌드하고 Python과 UDP·공유 메모리로 연결해 모의 주행 통합 시험을 통과했다. 카메라 번호 선택·프레임 전달과 장치 경로·센서값 점검은 모의 장치로 시험했다. 실제 Pi 5에서의 SDK 빌드, 카메라 촬영·추론 속도, 모터 통신, 제동 거리와 서보 보정은 팀 장비에서 확인해야 한다.

- [ROBOTIS AX-12A 제어 테이블](https://emanual.robotis.com/docs/en/dxl/ax/ax-12a/)
- [DYNAMIXEL C SDK 설치](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/library_setup/c/)
- [Raspberry Pi용 YOLO와 NCNN](https://docs.ultralytics.com/guides/raspberry-pi/)
- [Pi 5 사양과 전원](https://www.raspberrypi.com/products/raspberry-pi-5/)
- [Pi 5 카메라 케이블](https://www.raspberrypi.com/products/camera-cable/)
- [ROBOTIS U2D2 연결 및 별도 전원](https://emanual.robotis.com/docs/en/parts/interface/u2d2/)
- [NXP PCA9685 데이터시트](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf)

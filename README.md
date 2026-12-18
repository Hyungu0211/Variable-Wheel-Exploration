# Raspberry Pi 5용 배관 탐사 로봇 v5 (가변 2륜)

Python이 Raspberry Pi 5에서 카메라 영상의 배관 결함(`tape`·`bolt`·`hole`)을 **YOLO11n(NCNN)**으로 실시간 추론·검출하고, **C11 계층**이 구동 모터(AX-12+)·가변 휠 서보(PCA9685)·거리 센서(VL53L1X ToF)·자세 센서(IMU) 제어 및 공유메모리 IPC를 전담하는 배관 탐사 로봇 시스템이다.

- **핵심 역할 분리**: Python은 영상 추론·검출과 웹 UI만 담당하며 시리얼/I2C 하드웨어에 직접 접근하지 않는다. 모든 센서·모터 I/O는 C(`c/hw_api.c`, `c/i2c_sensors.c`, `c/devices.c`, `c/ipc.c`)가 `pthread_mutex_t`로 보호해 수행한다.
- **실기 검증 환경**: Raspberry Pi 5 (Raspberry Pi OS 64-bit), IMX708 Camera Module 3, Dynamixel AX-12+ × 2, PCA9685 + MG90S × 2, VL53L1X ToF (`0x29`), IMU (`0x68`), φ200~250 가변 2륜 차체.

---
### 배관 탐사 로봇 외관 및 내부 구조

<table align="center">
  <tr>
    <th align="center">완성품 외관</th>
    <th align="center">분해 후 내부 구조</th>
  </tr>
  <tr>
    <td align="center" valign="middle">
      <img width="450" alt="배관 탐사 로봇 외관" src="https://github.com/user-attachments/assets/de7c12c7-ba29-423b-aae4-a25279a1aa5e" />
    </td>
    <td align="center" valign="middle">
      <img width="300" alt="배관 탐사 로봇 내부 구조" src="https://github.com/user-attachments/assets/cd72ab56-6551-457d-b0bc-fa9dccdb1c92" />
    </td>
  </tr>
</table>


### Pi 4와 Pi 5의 차이

| 구성 | Pi 5에서 할 일 |
|---|---|
| C 제어와 프로세스 간 통신 | Pi 5에서 `make` 및 `make build/libpipehw.so`로 제어기·하드웨어 라이브러리·`libpipeipc.so`를 함께 빌드한다. 스레드, Mutex, 공유 메모리, 조종 구조는 공통이다. |
| AX-12+ 구동 모터 | USB–TTL 반이중 어댑터(U2D2 3핀 TTL 포트)를 사용한다. `/dev/ttyUSB0`(또는 `/dev/serial/by-id/...`)를 `DXL_PORT`에 지정한다. 모터 전원(12.0 V)은 별도 DC-DC(XL4016)로 공급한다. |
| PCA9685·거리·자세 센서 | I2C 버스 1(`/dev/i2c-1`, SDA=GPIO2 물리 핀 3, SCL=GPIO3 핀 5)에 PCA9685(`0x40`), VL53L1X ToF(`0x29`), IMU(`0x68`)를 연결한다. C `I2C_RDWR` ioctl로 직접 읽고 제어한다. |
| Camera Module 3 (IMX708) | 15핀–22핀 카메라 케이블 연결 후 `rpicam-vid`로 `800×600 @ 15 fps` (장착 방향 보정 `--rotation 180`) 스트리밍한다. |
| 전원 | K2 Air 24.1 V 테더 입력 → ① XL4016 12.0 V (AX-12+, 1 W LED×2) / ② XL4016 5.20 V (Pi 5 GPIO 핀 2·4/6·14) / ③ LM2596HV 5.0 V (PCA9685 V+). |

---

## 1. 부품 없이 실행하기 (모의 주행 및 통합 시험)

압축을 푼 뒤 `Makefile`이 있는 디렉터리에서 실행한다. Python 3.9 이상을 사용하며 모의 실행은 표준 라이브러리만 필요하다.

**Raspberry Pi OS / Linux**

```sh
sudo apt install build-essential
make
make test
```

**Windows 10/11, Visual Studio 2022**

시작 메뉴에서 **x64 Native Tools Command Prompt for VS 2022**를 연다.

```bat
build_windows.cmd
python tests\integration.py
```

통합 시험은 C 제어기와 Python 발행기를 실행해 동일 프레임 반복, 서로 다른 두 프레임, 감속·정지, 재개, 전후진, 휠 조절, 장애물, AI 갱신 중단, UDP 단절을 확인한다.

**직접 조종하기** — 터미널 세 개를 같은 폴더에서 연다.

| 터미널 | Pi / Linux | Windows |
|---|---|---|
| 1. C 제어 | `./build/robot` | `build\robot.exe` |
| 2. Python 검출 | `python3 py/vision.py --scene clear` | `python py\vision.py --scene clear` |
| 3. 지상국 | `python3 py/station.py` | `python py\station.py` |

1. 지상국에서 `status`를 입력한다. 정상 영상과 거리값이 들어오면 `DISARMED` 상태가 된다.
2. `arm` → `READY` 확인 → `drive 40`으로 전진 출력을 지시한다.
3. `simdist 100`으로 100 mm 장애물 정지(`OBSTACLE`)를 확인하고, `simdist 1000` 후 `arm`으로 재개한다.
4. `wheel 250`은 250 mm 대응 프리셋이다. 정지 확인 후 적용하고 이동 시간 동안 주행 출력을 0으로 유지한다.
5. 지상국을 `quit`로 종료하고 나머지 두 프로그램은 Ctrl+C로 종료한다.

---

## 2. 코드 구조와 Mutex 설계

### 파일별 역할 분리 (C = 하드웨어 제어 / Python = 추론·UI)

| 파일 | 언어 | 맡은 기능 |
|---|---|---|
| `c/hw_api.c`, `c/hw_api.h` | **C11** | 실기 통합 공유라이브러리(`build/libpipehw.so`). DynamixelSDK C(AX-12+ 제어·전압/온도/속도), Linux `I2C_RDWR`(PCA9685 PWM, VL53L1X ToF 비블로킹 폴링, MPU6050 IMU Roll) 전담 |
| `c/i2c_sensors.c`, `c/i2c_sensors.h` | **C11** | VL53L1X ST ULD 91바이트 초기화·측정 및 IMU(`0x68`/`0x72`) 가속도 읽기 |
| `c/robot.c` | **C11** | 스레드 4개 기반 제어 루프, 상태·명령 공유, UDP 지상국 통신 |
| `c/policy.c` | **C11** | 워치독, 결함 반복 확인, 정지 우선순위와 재개 조건 |
| `c/ipc.c`, `c/ipc.h` | **C11** | 최신 검출 결과 1개(`Detection` 48 B)를 POSIX 공유메모리(`build/libpipeipc.so`)로 읽고 쓰는 인터페이스 |
| `c/devices.c`, `c/device.h` | **C11** | `robot-hw`용 AX-12+·PCA9685·센서 추상화 계층 |
| `py/web_teleop.py` | **Python** | IMX708 MJPEG 스트리밍 + **Pi 5 온보드 YOLO11n(NCNN) 실시간 검출** + 웹 조종 UI. 시리얼/I2C 직접 접근 코드 없이 `ctypes`로 `libpipehw.so`·`libpipeipc.so`만 호출 |
| `py/vision.py` | **Python** | 모의 발행기 및 카메라 YOLO 추론 발행기(`libpipeipc.so`) |
| `py/station.py` | **Python** | UDP 지상국 조종 및 상태 조회 |
| `scripts/prepare_dataset.py` | **Python** | 연속 주행 프레임 정지 중복 자동 제거 및 정상 빈 라벨 생성 |
| `scripts/labeler_server.py` | **Python** | 연속 프레임 직전 박스 복사 지원 로컬 웹 라벨러 |
| `scripts/split_dataset.py` | **Python** | 세션별 블록 층화 `7:2:1 (train/val/test)` 분할 및 `data.yaml` 생성 |
| `scripts/train_yolo.py` | **Python** | YOLO11n 입력 해상도별(`512` vs `416`) 학습 및 `val`/`test` 자동 평가 |

### C 계층 Mutex 보호 구조

| C Mutex | 파일 | 보호 대상 | 역할 |
|---|---|---|---|
| `g_dxl_mtx` | `c/hw_api.c` | Dynamixel AX-12+ 시리얼 포트 (`/dev/ttyUSB0`) | 주행 속도 명령과 텔레메트리(전압·온도·속도) 읽기 간 반이중 통신 충돌 방지 |
| `g_i2c_mtx` | `c/hw_api.c` | Linux I2C 버스 1 (`/dev/i2c-1`) | PCA9685 캠 서보 PWM 제어와 VL53L1X ToF·IMU 읽기 간 I2C 버스 충돌 방지 |
| `sensor_mutex` | `c/robot.c` | 전방 거리, 기울기, 측정 시각, 유효 여부 | 센서 스레드 기록 ↔ 제어·통신 스레드 복사 원자성 보장 |
| `command_mutex` | `c/robot.c` | 속도, 휠 프리셋, 수신 시각, 정지·재개 요청 | 통신 스레드 기록 ↔ 제어 스레드 읽기 동기화 |
| `actuator_mutex` | `c/robot.c` | 최종 출력, 정지 확인, 서보 이동 상태 | 제어·모터·센서·통신 스레드 간 액추에이터 상태 보호 |

Python 추론 스레드는 검출된 최상위 결함(`kind`, `confidence`, `bbox[4]`)을 `ctypes`로 `build/libpipeipc.so`의 `ipc_publish()`에 기록한다. Pi에서는 `shm_open`·`mmap`과 네임드 세마포어로 48바이트 구조체를 보호하고, C 제어 루프는 `sem_trywait`로 비블로킹 복사한다.

---

## 3. 주행 판단 기준 (`c/policy.c`)

| 입력 조건 | 출력 |
|---|---|
| 유효한 조종 패킷이 500 ms 넘게 끊김 | `CMD_TIMEOUT`, 정지 |
| 센서값 무효 또는 측정 후 300 ms 초과 | `SENSOR_STALE`, 정지 |
| 전방 거리가 설정한 기준 이하 | `OBSTACLE`, 정지 |
| AI 프레임이 없거나 촬영 시작 후 1,500 ms 초과 | `AI_STALE`, 정지 |
| 신뢰도 0.60 이상 결함 1프레임 | 요청 출력의 50%로 감속 |
| 같은 종류의 결함이 연속 프레임 2개에서 검출 | `CRACK` 또는 `BLOCKAGE`로 정지 |
| 두 모터 200 ms 이상 정지 상태에서 휠 프리셋 요청 | PWM 프리셋 전송, 이동 완료까지 주행 금지 |

---

## 4. 실기 하드웨어 빌드 및 실행 (Pi 5)

### 4-1. C 하드웨어 라이브러리 및 제어기 빌드

```sh
# 1) DYNAMIXEL C SDK 빌드 (최초 1회)
git clone --depth 1 https://github.com/ROBOTIS-GIT/DynamixelSDK.git ../DynamixelSDK
make -C ../DynamixelSDK/c/build/linux_sbc

# 2) C 공유메모리 IPC, 실기 제어기, 실기 하드웨어 공유라이브러리 빌드
make hardware
make build/libpipehw.so
```

빌드 산출물:
- `build/libpipehw.so`: C11 하드웨어 드라이버 (경고 0건 빌드 확인)
- `build/libpipeipc.so`: C11 공유메모리 IPC 라이브러리
- `build/robot-hw`: C11 자율·지상국 제어기

### 4-2. 실기 웹 조종 + Pi 5 온보드 YOLO 실시간 실행

```sh
# 실측 환경 확인 (hardware.env.example 참고)
/home/yyunjong/.venv-pipebot/bin/python -u py/web_teleop.py 8080
```

브라우저에서 `http://<Pi_IP>:8080` (또는 `http://yyunjong.local:8080`) 접속:
- **주행**: `W / A / S / D` (속도 `1~4`단계: `300 / 500 / 700 / 900`, 좌우 실측 보정 `L:R = 1.08:1.00`)
- **가변 휠 캠 제어 (C PCA9685 ch8/ch9)**: `E`(확장 꾹) / `Q`(수축 꾹) / 슬라이더 `0~100%` 비율 싱크 이동
- **YOLO 온보드 추론**: **`Y` 키** 또는 화면 버튼으로 ON/OFF, 신뢰도 슬라이더(`0.15~0.80`, 기본 `0.35`) 실시간 조절
- **비상 정지**: `Space` (주행 모터 + 캠 서보 즉시 정지)
- **연속 데이터 수집**: **`R` 키** (태그별 폴더 + ToF/Roll `meta.csv` 동시 저장), **`C` 키** (1장 저장)

---

## 5. 자체 배관 데이터셋 구축 및 YOLO11n 비교 실험

### 5-1. 데이터 수집 및 `7:2:1` 블록 층화 분할

실제 금속 덕트 내부에서 로봇 카메라(IMX708, LED 2개 점등, `800×600`)로 주행하며 4회차 총 `420장`을 수집했다.
1. `scripts/prepare_dataset.py`: 연속 프레임 밝기 차 `< 1.8`인 정지 중복 25장 제거 → **유효 `395장`** (`정상 덕트 89장` 자동 빈 라벨 + `결함 주행 306장`).
2. `scripts/labeler_server.py`: 3개 클래스(`0: tape`, `1: bolt`, `2: hole`) 총 **`1,037개` 박스** 수동 라벨링 및 전수 연속성·이상치 검수(형식/크기/중복 오류 0건).
3. `scripts/split_dataset.py`: 연속 프레임 간 데이터 누수를 막기 위해 세션별 **블록 층화 `7:2:1` 분할** 적용.

| 분할 | 이미지 수 | 비율 | 총 박스 수 | `tape` | `bolt` | `hole` |
|---|---:|---:|---:|---:|---:|---:|
| **`train`** | 276장 | 69.9% | 757 | 295 | 304 | 158 |
| **`val`** | 80장 | 20.3% | 206 | 76 | 67 | 63 |
| **`test` (미공개)** | 39장 | 9.9% | 74 | 21 | 16 | 37 |
| **합계** | **395장** | **100%** | **1,037** | **392** | **387** | **258** |

### 5-2. 입력 해상도 비교 실험 (`YOLO11n`, `512` vs `416`, 45 epochs)

원형 배관 롤링과 LED 반사 변화에 대응하기 위해 회전(`±20°`), 좌우/상하 반전(`fliplr 0.5`, `flipud 0.25`), HSV 밝기 증강을 적용해 동일 `7:2:1` 데이터셋으로 두 해상도를 비교했다.

| 평가 항목 (미공개 `Test 39장` 기준) | **`YOLO11n (512)` (채택)** | `YOLO11n (416)` | 차이 (`512 − 416`) |
|---|---:|---:|---:|
| **Test `mAP50`** | **`90.1%`** | 84.5% | **`+5.6%p`** |
| **Test `mAP50-95`** | **`42.5%`** | 35.9% | **`+6.6%p`** |
| **Test `Precision / Recall`** | **`90.8% / 85.5%`** | 83.6% / 79.7% | **`+7.2%p / +5.8%p`** |
| **`tape` AP50** | `100.0%` | `100.0%` | `0.0%p` |
| **`bolt` AP50** | **`71.5%`** | 67.2% | **`+4.3%p`** |
| **`hole` AP50 (소형 구멍)** | **`98.9%`** | 86.4% | **`+12.5%p`** |
| **Val `mAP50` (80장)** | **`86.9%`** | 85.4% | `+1.5%p` |
| **노트북 CPU 추론 시간** | `20.3 ms` (~49 FPS) | `16.6 ms` (~60 FPS) | `+3.7 ms` |

- **채택 근거**: `512` 모델이 `416` 대비 추론 지연은 `3.7 ms`만 증가하면서 전체 `Test mAP50`이 `+5.6%p`, 특히 면적이 작은 **`hole` 검출률이 `+12.5%p` (`86.4% → 98.9%`)** 향상되어 최종 모델로 채택했다.

#### Test 세트 혼동행렬 및 예측 결과

![Test Confusion Matrix](docs/confusion_matrix_normalized.png)

![Test Predictions](docs/val_batch0_pred.jpg)

- 정상 덕트 배경 프레임(`s0_normal`)에서 금속 용접선·LED 반사광 **오탐 0건** 확인.
- 클래스 정분류율: `tape 100%`, `bolt 94%`, `hole 97%`.

---

## 6. Pi 5 실기 통합 검증 결과

학습된 `models/pipe_512.pt`를 Pi 5에서 **NCNN**(`models/pipe_512_ncnn_model`, `10.1 MB`)으로 변환해 실기에서 검증했다.

| 항목 | 실측 결과 | 비고 |
|---|---|---|
| **C 하드웨어 초기화 (`libpipehw.so`)** | `dxl=1, pca=1, imu=1, tof=1` | 경고 0건 빌드, 4종 장치 정상 동작 |
| **구동 모터 (AX-12+, ID1/ID2)** | `12.1 V` (`L:R = 1.08:1.00`) | 직진 좌우 속도 오차 `1.3%` |
| **가변 휠 서보 캘리브레이션** | 확장 `L 14.35 s / R 16.16 s`, 수축 `L 12.60 s / R 17.50 s` | `cam_cal.json` 비율 싱크 제어 |
| **C I2C 센서 (ToF / IMU)** | VL53L1X `0x29` (`status=0`, `244~1076 mm`), IMU `0x68` (`Roll`) | `g_i2c_mtx`로 PCA9685와 충돌 0건 |
| **Pi 5 온보드 YOLO NCNN 속도** | 단독 **`55.1 ms (18.1 FPS)`** / 웹 통합 **`68.4 ms (14.6 FPS)`** | 카메라 `15 FPS` 실시간 처리 가능 |
| **열·전원 안정화 패치** | 추론 `~5 FPS` 상한(`0.20 s` 주기) + `80 °C` 자동 정지 | 유휴 `57.9 °C / 5.22 V` 안정 유지 |

---

## 참고 자료

- [ROBOTIS AX-12A 제어 테이블](https://emanual.robotis.com/docs/en/dxl/ax/ax-12a/)
- [DYNAMIXEL C SDK 설치](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/library_setup/c/)
- [Raspberry Pi용 YOLO와 NCNN](https://docs.ultralytics.com/guides/raspberry-pi/)
- [Pi 5 사양과 전원](https://www.raspberrypi.com/products/raspberry-pi-5/)
- [NXP PCA9685 데이터시트](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf)

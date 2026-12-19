# 가변 휠 배관 탐사 로봇

**GitHub Repository**  
<https://github.com/Hyungu0211/Variable-Wheel-Exploration>

**임베디드시스템 4조** · Raspberry Pi 5 · C11 · Python · YOLO11n · NCNN

배관 안에서 좌우 바퀴의 지름을 조절하고, 웹 브라우저로 로봇을 조종하면서 테이프·볼트·구멍을 찾는 탐사 로봇이다. Raspberry Pi 5가 영상을 직접 분석해 검출 위치와 신뢰도를 표시하며, 조종자가 화면과 전방 거리를 보고 감속하거나 정지한다.

[시연 영상](https://youtu.be/X8ky1LQB1y4) · [시스템 구성](#system) · [AI 성능](#ai) · [제어 구조](#control) · [빌드 및 실행 방법](#setup) · [저장소 구조](#files) · [개발 기록](#lessons) · [팀원](#team)

| 설계 범위 | 주요 주행 시험 | 객체 검출 성능 | 장시간 운용 설정 |
|---|---|---|---|
| 내경 200–250 mm | 내경 200 mm 직선 금속 덕트 | Test mAP50 **90.13%** (39장) | 추론 주기 0.20초, 약 5회/초 |

<table align="center">
  <tr>
    <th align="center">완성품 외관</th>
    <th align="center">내부 배선 및 구성</th>
  </tr>
  <tr>
    <td align="center" valign="middle">
      <img width="400" alt="배관 탐사 로봇 외관" src="https://github.com/user-attachments/assets/de7c12c7-ba29-423b-aae4-a25279a1aa5e" />
    </td>
    <td align="center" valign="middle">
      <img width="280" alt="배관 탐사 로봇 내부 구조" src="https://github.com/user-attachments/assets/cd72ab56-6551-457d-b0bc-fa9dccdb1c92" />
    </td>
  </tr>
</table>

## 시연 영상

[![가변 휠 조절부터 배관 내부 탐지까지 시연 영상 보기](docs/demo_scenes.jpg)](https://youtu.be/X8ky1LQB1y4)

[YouTube에서 보기](https://youtu.be/X8ky1LQB1y4) · [원본 MP4](demo/demo.mp4)

| 시작 | 시연 내용 | 재생 속도 |
|---|---|---|
| [00:00](https://youtu.be/X8ky1LQB1y4?t=0) | 좌우 바퀴살 확장과 수축 | 2배속 |
| [00:17](https://youtu.be/X8ky1LQB1y4?t=17) | 차동 구동과 제자리 방향 전환 | 1.5배속 |
| [00:24](https://youtu.be/X8ky1LQB1y4?t=24) | 내경 200 mm 배관에서 전후진하며 ToF 거리 확인 | 2배속 |
| [00:46](https://youtu.be/X8ky1LQB1y4?t=46) | 웹 화면에서 볼트·구멍·테이프 검출 결과 확인 | 1.5배속 |

## 1. 주요 기능

- **가변 휠** — 좌우 서보의 실측 구동 시간을 기준으로 바퀴를 조절한다. 키를 누르는 동안 움직이거나 슬라이더로 목표 확장 비율을 지정할 수 있다.
- **원격 주행** — 두 구동 모터의 속도와 방향을 독립적으로 제어한다. 배관 내부의 회전 가능 범위는 벽면 접촉과 차체 여유 공간에 따라 달라진다.
- **실시간 모니터링** — 카메라 영상과 함께 전방 거리, 기울기, 모터 상태, 보드 온도와 전압을 표시한다.
- **현장 데이터 수집** — 웹 화면에서 주행 이미지와 센서 기록(`meta.csv`)을 저장해 학습 데이터로 활용한다.

<a name="system"></a>

## 2. 시스템 구성

Python이 웹 요청과 영상 처리, 제어 작업을 관리한다. 모터·센서 통신과 검출 결과 공유는 `ctypes`로 호출하는 C11 라이브러리 두 개가 담당한다.

### 전체 시스템 구조도

#### 하드웨어 연결 구조
![Raspberry Pi 5와 센서·모터의 연결 구조](docs/system_hw_architecture.png)

#### 전원 분배 및 제어 구성
![시스템 구성: 전원 3계통과 제어](docs/system_power_architecture.png)

#### 소프트웨어 프로세스·스레드 및 IPC 구조
![소프트웨어 아키텍처](docs/system_sw_architecture.png)

### 하드웨어 구성

외부 전원(K2 Air 24.1 V 테더)을 로봇 내부에서 DC-DC 컨버터 3계통으로 나눠 공급한다. 구동 모터와 서보의 부하 변동이 Raspberry Pi 5 전원에 영향을 주지 않도록 계통을 분리했다.

| 구성 | 모델 / 사양 | 연결 방식 | 비고 |
|---|---|---|---|
| 메인 보드 | Raspberry Pi 5 (64-bit) | GPIO 핀 2·4(+5.20 V), 6·14(GND), Wi-Fi | XL4016 5.20 V 공급 |
| 구동 모터 | Dynamixel AX-12+ × 2 (좌 ID 1, 우 ID 2) | USB-TTL 반이중 UART (U2D2, `/dev/ttyUSB0`, 1 Mbps, Protocol 1.0) | XL4016 12.0 V 공급 |
| 서보 드라이버 | PCA9685 16ch PWM | I2C-1 (`/dev/i2c-1`, `0x40`, SDA=GPIO2 핀 3, SCL=GPIO3 핀 5) | 50 Hz, ch8(좌)·ch9(우) |
| 가변 휠 서보 | MG90S 연속회전 서보 × 2 | PCA9685 ch8/ch9 (슬립링 경유, `2000 µs` 확장 / `1000 µs` 수축) | LM2596HV 5.0 V 공급 |
| 거리 센서 | ST VL53L1X ToF | I2C-1 (`/dev/i2c-1`, `0x29`) | ST ULD 비블로킹 폴링 |
| 자세 센서 | MPU6050 (GY-521) | I2C-1 (`/dev/i2c-1`, `0x68`, `0x3B` 6바이트) | 가속도 4회 평균으로 Roll 계산 |
| 카메라 | Pi Camera Module 3 (IMX708) | MIPI CSI-2 (15핀-22핀 케이블) | `800×600 @ 15 FPS`, `--rotation 180` |
| 조명 | 1 W LED × 2 | 12.0 V 계통 직결 | 주행 중 상시 점등 |

### 소프트웨어 구성

시리얼과 I2C 장치 접근은 전부 C 코드에 모으고, Python은 `ctypes`로 빌드된 `.so` 파일만 호출하도록 나눴다.

- `c/hw_api.c`, `c/hw_api.h` (`build/libpipehw.so`): DynamixelSDK C로 AX-12+ 주행·텔레메트리를 제어하고, Linux `I2C_RDWR` ioctl로 PCA9685·VL53L1X·MPU6050을 직접 읽고 쓴다.
- `c/i2c_sensors.c`, `c/i2c_sensors.h`: MPU6050 슬립 해제와 VL53L1X ST ULD 91바이트 초기 설정 및 연속 측정 시작·중지를 처리한다.
- `c/ipc.c`, `c/ipc.h`, `c/platform.h` (`build/libpipeipc.so`): 최신 결함 검출 결과 1건(`Detection` 48바이트)을 POSIX 공유 메모리와 네임드 세마포어로 주고받는다.
- `py/web_teleop.py`: `rpicam-vid` 영상 수신, YOLO11n(NCNN) 온보드 추론, 웹 조종 UI, 워치독 및 과열 감시, 연속 데이터 수집을 담당한다.
- `scripts/`: 데이터 전처리(`prepare_dataset.py`), 로컬 웹 라벨러(`labeler_server.py`), 7:2:1 블록 층화 분할(`split_dataset.py`), 해상도 비교 학습(`train_yolo.py`) 스크립트 모음.

### 개발 환경

- OS: Raspberry Pi OS 64-bit (ARM64)
- 언어 및 컴파일러: C11 (`gcc`, `-std=c11 -O2 -Wall -Wextra -Wpedantic`), Python 3.11+
- 빌드 도구: GNU Make (`Makefile`)
- C 라이브러리: ROBOTIS DynamixelSDK C (`libdxl_c`), Linux `I2C_RDWR`, POSIX `pthread`, `librt`, `libm`
- Python / AI 라이브러리: `ultralytics` (YOLO11n), `ncnn`, `opencv-python`, `numpy`, `PyYAML`
- 시스템 도구: `rpicam-vid`, `vcgencmd` (Pi 5 `EXT5V_V` 전압 조회), `i2c-tools`

---

<a name="ai"></a>

## 3. 온디바이스 AI와 성능 평가

### 적용 기능과 모델 선정 이유

어두운 금속 배관 내부를 촬영한 카메라 영상(`800×600`)에서 테이프(`tape`), 볼트(`bolt`), 구멍(`hole`) 세 가지 대상을 실시간으로 찾아 웹 조종 화면에 상자와 신뢰도를 띄운다.

최종 모델은 `YOLO11n`을 입력 크기 `512×512`로 학습한 뒤 `NCNN`으로 변환한 `models/pipe_512_ncnn_model`(~10.1 MB)이다. 이 조합을 고른 이유는 크게 세 가지다.

1. 별도 가속기 없이 Raspberry Pi 5 CPU만으로 제안 목표(300 ms 이하, 5 FPS 이상)를 넘기려면 파라미터 수가 적은 `YOLO11n`이 적합했다.
2. PyTorch 그대로 돌리는 것보다 ARM CPU에 맞춘 `NCNN` 백엔드로 변환했을 때 추론 시간이 크게 줄어 Pi 5 단독 `55.1 ms (18.1 FPS)`가 나왔다.
3. 자체 데이터셋에서 `416`과 `512` 입력을 비교해 보니 추론 지연은 노트북 기준 `3.68 ms`만 늘었는데, 전체 `Test mAP50`이 `+5.60%p`, 특히 크기가 작은 구멍(`hole`)의 AP50이 `+12.41%p (86.44% → 98.85%)` 올라가 `512` 모델을 채택했다.

### 데이터셋 구축 및 해상도 비교 실험

실제 금속 덕트 내부에서 로봇 카메라(IMX708, LED 점등)로 4차례 주행하며 총 420장을 찍었다. `scripts/prepare_dataset.py`로 연속 프레임 간 밝기 차가 `1.8` 미만인 정지 중복 25장을 걸러내 유효 395장(정상 배관 89장 + 결함 주행 306장, 박스 총 1,037개)을 만들었다.

비슷한 연속 프레임이 학습과 시험에 섞이지 않도록 주행 세션별로 연속 구간을 묶어 `7:2:1` 비율로 나눴다(`train` 276장 / `val` 80장 / `test` 39장). 학습 시에는 배관 롤링과 조명 반사를 감안해 회전(`±20°`), 좌우·상하 반전, HSV 밝기 증강을 적용해 45 epoch 학습했다.

| 평가 지표 (Test 39장 기준) | YOLO11n (512, 채택) | YOLO11n (416) | 차이 (512 - 416) |
|---|---:|---:|---:|
| Test mAP50 | **90.13%** | 84.53% | +5.60%p |
| Test mAP50-95 | **42.50%** | 35.88% | +6.62%p |
| Precision / Recall | **90.82% / 85.54%** | 83.58% / 79.68% | +7.24%p / +5.86%p |
| `tape` AP50 | 100.00% | 100.00% | 0.00%p |
| `bolt` AP50 | **71.53%** | 67.16% | +4.37%p |
| `hole` AP50 | **98.85%** | 86.44% | +12.41%p |
| Val mAP50 (80장) | **86.87%** | 85.36% | +1.51%p |
| 노트북 CPU 추론 시간 | 20.30 ms (~49 FPS) | 16.62 ms (~60 FPS) | +3.68 ms |

실험 결과 파일 · [416 입력](docs/pipe_721_416_summary.json) · [512 입력](docs/pipe_721_512_summary.json)

시험 이미지 39장에서 측정한 결과이므로 다른 배관 재질이나 조명에서도 같은 성능을 보장하지 않는다. 정상 덕트 배경(`s0_normal`)에서 금속 용접선이나 LED 반사에 의한 오탐은 없었고, Test 세트 클래스별 정분류율은 `tape 100%`, `bolt 94%`, `hole 97%`였다.

<table align="center">
  <tr>
    <th align="center">Test 혼동행렬 (정규화)</th>
    <th align="center">Test 예측 결과 예시</th>
  </tr>
  <tr>
    <td align="center" valign="middle">
      <img width="380" alt="Test Confusion Matrix" src="docs/confusion_matrix_normalized.png" />
    </td>
    <td align="center" valign="middle">
      <img width="380" alt="Test Predictions" src="docs/val_batch0_pred.jpg" />
    </td>
  </tr>
</table>

### 추론 결과에 따른 동작 규칙 및 안전 제어

실기 웹 조종 모드에서는 오탐으로 로봇이 배관 안에서 갑자기 멈추는 상황을 막기 위해 **검출 표시와 안전 정지를 분리**해 설계했다.

- **결함 검출 표시**: 설정한 신뢰도 임계값(기본 `0.35`, 웹 슬라이더 `0.15~0.80`) 이상으로 검출되면 영상 위에 `bolt`(파랑), `hole`(초록), `tape`(주황) 상자와 신뢰도, 주황색 경고 HUD를 띄운다. 점검자는 이 화면과 ToF 전방 거리를 보고 감속·정지를 판단한다.
- **IPC 발행**: 매 추론마다 신뢰도가 가장 높은 검출 결과 1건(`kind = cls + 1`, 미검출 시 `0`, `confidence`, `bbox[4]`)을 48바이트 `Detection` 구조체로 `libpipeipc.so` 공유 메모리에 기록해 외부 C 제어기와 연동할 수 있게 했다.
- **즉시 정지 및 워치독**: `Space`를 누르면 `cam_abort` 이벤트를 걸고 구동 모터 속도 0 + 토크 해제(`hw_stop_dxl`)와 서보 PWM 차단(`hw_pca_all_off`)을 동시에 실행한다. 또한 주행 명령이 `0.65초` 넘게 끊기면 모터를, 가변 휠 조그 명령이 `0.45초` 넘게 끊기면 서보를 워치독 스레드가 자동으로 멈춘다.
- **과열 시 추론 중단**: 3초마다 Pi 5 CPU 온도를 읽어 `80.0 °C` 이상이면 YOLO 추론을 자동으로 꺼서 열 스로틀링이나 강제 종료를 막는다.

### Raspberry Pi 5 실측 FPS 및 응답 시간

| 측정 조건 | 평균 추론 시간 | 초당 추론 속도 | 비고 |
|---|---:|---:|---|
| 초기 목표 | 300 ms 이하 | 5 FPS 이상 | 원격 점검 기준 |
| Pi 5 NCNN 단독 | **55.1 ms** | **18.1 FPS** | 추론 시간 기준 환산값 |
| Pi 5 웹 조종 + 스트리밍 통합 | **68.4 ms** | **14.6 FPS** | MJPEG + C 제어 동시 실행 |
| 장시간 운용 (열 안정화 적용) | 68.4 ms (주기 0.20 s) | 상한 ~5 FPS | `Y` 키 토글, 온도 69.2 °C → 60.0 °C (유휴 57.9 °C / 5.22 V) |

웹 화면의 FPS는 추론 한 번에 걸린 시간으로 계산한 값이다. 예를 들어 68.4 ms라면 1,000 ÷ 68.4 ≈ 14.6 FPS다. 실제 운용 시에는 추론 사이에 대기 시간을 두므로 결과 갱신은 초당 약 5회(1 ÷ 0.20)로 제한된다. 카메라의 영상 입력은 15 FPS로 설정한다.

<a name="control"></a>

## 4. 멀티태스킹과 동기화

### 멀티프로세스와 멀티스레드 구성

카메라 캡처, YOLO 추론(~68 ms), 웹 스트리밍, 모터·센서 폴링의 주기가 제각각이라 단일 루프로 돌리면 추론 중에 조종 입력이나 비상 정지가 밀린다. 이를 막기 위해 카메라 캡처를 자식 프로세스로 분리하고 Python에서는 작업별 스레드와 요청별 스레드를 사용한다.

- `rpicam-vid` (자식 프로세스): IMX708 카메라 캡처와 MJPEG 인코딩(`800×600 @ 15 FPS`, `--rotation 180`)을 별도 프로세스로 분리해 Python GIL 영향을 받지 않게 했다.
- `CameraStreamer._run` 스레드: `rpicam-vid`의 stdout 파이프에서 JPEG 경계(`SOI`/`EOI`)를 읽어 최신 프레임을 버퍼에 갱신한다.
- `YoloDetector._run` 스레드: 최신 프레임을 복사해 YOLO11n(NCNN) 추론을 돌리고, 검출 상자 갱신 및 `libpipeipc.so` 발행을 맡는다.
- `ThreadingHTTPServer`: `/api/drive`, `/api/cam`, `/api/yolo`, `/api/status` 같은 짧은 제어 요청과 계속 열려 있는 `/stream.mjpg` 스트림을 요청별 스레드로 동시에 처리한다.
- `RobotController._watchdog_loop` 스레드: 50 ms 주기로 주행(0.65 s)·조그(0.45 s) 워치독을 체크하고, ToF(0.2 s), AX-12+/IMU(0.7 s), Pi 온도·전압(3.0 s)을 주기적으로 읽는다.
- `RobotController._cam_worker` 스레드: 가변 휠 슬라이더 이동은 약 16초 이상 걸리므로 별도 작업 스레드로 돌려 이동 중에도 웹 응답과 `Space` 비상 정지를 바로 받는다.
- `DataRecorder._run` 스레드: `R` 키 수집 시 0.5초 간격으로 JPEG와 `meta.csv`를 디스크에 기록해 파일 I/O 지연이 제어에 영향을 주지 않게 했다.

### 프로세스 간 통신 (IPC)

1. **익명 파이프 (`Pipe`)**: `py/web_teleop.py`의 `CameraStreamer._run()`에서 `subprocess.Popen(..., stdout=subprocess.PIPE)`로 `rpicam-vid`를 띄워 MJPEG 바이트 스트림을 실시간으로 받는다.
2. **POSIX 공유 메모리 + 네임드 세마포어**: `c/ipc.c`(`build/libpipeipc.so`)에서 `/pipebot_<uid>_ai_v1` 공유 메모리와 `/pipebot_<uid>_sem_v1` 세마포어를 사용해 최신 검출 결과 1건(`Detection` 48바이트: `frame`, `captured_ms`, `kind`, `simulated`, `confidence`, `bbox[4]`)을 비블로킹(`sem_trywait`)으로 발행·스냅샷 복사한다. Python에서는 `CIpcPublisher.publish()`가 `ctypes`로 `ipc_publish()`를 호출한다.

### 공유 자원 동기화

- C 계층 `g_dxl_mtx` (`pthread_mutex_t`, `c/hw_api.c`): `/dev/ttyUSB0` AX-12+ 버스는 반이중(Half-Duplex)이라 웹 요청 스레드의 속도 명령(`hw_drive`)과 워치독 스레드의 전압·온도·속도 조회(`hw_read_telem`)가 겹치면 패킷이 깨진다. 모든 Dynamixel 송수신을 이 뮤텍스로 직렬화했다.
- C 계층 `g_i2c_mtx` (`pthread_mutex_t`, `c/hw_api.c`): `/dev/i2c-1` 버스 하나에 PCA9685, VL53L1X, MPU6050이 같이 물려 있다. 서보 PWM 쓰기(`hw_pca_set_us`)와 센서 읽기(`poll_tof_locked`, `read_imu_roll_locked`) 간 버스 충돌을 이 뮤텍스로 막았다.
- C 계층 `sem_t` (`c/ipc.c`): 48바이트 `Detection` 구조체를 쓰고 읽는 도중 데이터가 반만 섞이는 현상을 막기 위해 `sem_trywait()`로 잠근 뒤 복사한다.
- Python 계층 Lock/Condition/Event (`py/web_teleop.py`): 프레임 버퍼(`CameraStreamer.lock` + `Condition`), YOLO 결과·설정(`YoloDetector.lock`), 주행·캠 상태(`dxl_lock`, `cam_lock`, `cam_abort` Event)를 보호한다.

### 핵심 코드

<details>
<summary>I2C 버스 잠금과 서보 PWM 출력</summary>

[hw_pca_set_us 구현](c/hw_api.c)

```c
int hw_pca_set_us(int ch, int us) {
    if (ch < 0 || ch > 15) return -1;
    int ticks = (int)lround((double)us * 4096.0 / 20000.0);
    if (ticks < 0) ticks = 0;
    if (ticks > 4095) ticks = 4095;
    uint8_t buf[5] = {
        (uint8_t)(0x06 + 4 * ch), 0, 0,
        (uint8_t)(ticks & 0xFF), (uint8_t)((ticks >> 8) & 0x0F)
    };
    pthread_mutex_lock(&g_i2c_mtx);
    bool ok = g_pca_ok && i2c_write_bytes(PCA_ADDR, buf, 5);
    pthread_mutex_unlock(&g_i2c_mtx);
    return ok ? 0 : -1;
}
```

</details>

<details>
<summary>공유 메모리에 검출 결과 기록</summary>

[ipc_publish 구현](c/ipc.c)

```c
API int ipc_publish(const Detection *v) {
    char m[64], s[64];
    names(m, s);
    int f = shm_open(m, O_RDWR, 0);
    if (f < 0) return -1;
    struct stat st;
    if (fstat(f, &st) < 0 || st.st_size != (off_t)sizeof *v) {
        close(f);
        return -1;
    }
    sem_t *g = sem_open(s, 0);
    Detection *dst = mmap(NULL, sizeof *dst, PROT_WRITE | PROT_READ, MAP_SHARED, f, 0);
    int result = -1;
    if (g != SEM_FAILED && dst != MAP_FAILED && sem_trywait(g) == 0) {
        *dst = *v;
        sem_post(g);
        result = 0;
    }
    if (dst != MAP_FAILED) munmap(dst, sizeof *dst);
    if (g != SEM_FAILED) sem_close(g);
    close(f);
    return result;
}
```

</details>

<a name="setup"></a>

## 5. 빌드 및 실행 방법

### 5-1. 실행 전 환경 설정 (Raspberry Pi 5)

I2C 활성화 및 시리얼·I2C·카메라 권한 부여 후 재로그인한다.

```sh
sudo raspi-config nonint do_i2c 0
sudo usermod -aG dialout,i2c,video $USER
# 재로그인 후 장치 연결 확인
ls -l /dev/ttyUSB0 /dev/i2c-1
i2cdetect -y 1   # 0x29(VL53L1X), 0x40(PCA9685), 0x68(MPU6050) 확인
```

빌드 도구와 ROBOTIS DynamixelSDK C를 설치한다(최초 1회).

```sh
sudo apt update && sudo apt install -y build-essential git i2c-tools python3-venv
git clone --depth 1 https://github.com/ROBOTIS-GIT/DynamixelSDK.git ../DynamixelSDK
make -C ../DynamixelSDK/c/build/linux_sbc
sudo make -C ../DynamixelSDK/c/build/linux_sbc install
sudo ldconfig
```

Python 가상환경을 만들고 패키지를 설치한다. 서보 캘리브레이션 파일(`cam_cal.json`)은 없으면 실측 기본값이 자동 적용되며, 수정이 필요하면 예시 파일을 복사해 쓴다.

```sh
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
cp cam_cal.json.example cam_cal.json
```

### 5-2. AI 모델 파일 준비

학습된 가중치 `models/pipe_512.pt` (5.2 MB)는 저장소에 들어 있다. Pi 5에서 NCNN 가속을 쓰려면 최초 1회 아래 명령으로 변환한다. `py/web_teleop.py`는 `models/pipe_512_ncnn_model`이 있으면 먼저 불러오고, 없으면 `models/pipe_512.pt`로 실행한다.

```sh
source .venv/bin/activate
yolo export model=models/pipe_512.pt format=ncnn imgsz=512
```

### 5-3. 빌드 및 실행

```sh
# C 공유 라이브러리 빌드 (build/libpipehw.so, build/libpipeipc.so)
make hardware

# 웹 조종 + Pi 5 온보드 YOLO 서버 실행 (포트 8080)
source .venv/bin/activate
python3 -u py/web_teleop.py 8080
```

### 5-4. 하드웨어 연결 및 실행 순서

1. 테더 24.1 V 인가 전 DC-DC 3계통 출력(12.0 V, 5.20 V, 5.0 V)이 정상인지 먼저 확인한다.
2. U2D2(`/dev/ttyUSB0`), I2C-1 센서·PCA9685, IMX708 카메라 케이블을 연결하고 전원을 켠다.
3. `make hardware` 후 `python3 -u py/web_teleop.py 8080`을 실행해 콘솔에 `[libpipehw] init done: dxl=1 pca=1 imu=1 tof=1`과 `[YOLO] ready: pipe_512_ncnn_model (ncnn)`이 뜨는지 확인한다.
4. 같은 Wi-Fi에 연결된 노트북 브라우저에서 `http://<Pi_IP>:8080`에 접속한다.
5. 배관 입구에서 정지한 상태로 `E`/`Q`나 슬라이더로 바퀴를 배관 벽에 맞게 펼친 뒤 주행하며 `Y` 키로 결함 검출을 켠다.

| 키 / UI | 동작 |
|---|---|
| `W` / `S` / `A` / `D` | 전진 / 후진 / 좌회전 / 우회전 (속도 1~4단계: 300 / 500 / 700 / 900) |
| `E` / `Q` (길게 누름), 슬라이더 | 가변 휠 확장 / 수축 (0~100% 비율 싱크 이동) |
| `Space` | 비상 정지 (주행 모터 + 캠 서보 즉시 차단) |
| `Y`, 신뢰도 슬라이더 | YOLO 추론 ON/OFF, 신뢰도 임계값(0.15~0.80, 기본 0.35) 조절 |
| `R` / `C` | 학습 데이터 연속 수집(이미지 + `meta.csv`) / 1장 저장 |

---

<a name="files"></a>

## 6. 저장소 구조

| 경로 | 주요 내용 |
|---|---|
| [c/](c/) | 모터와 센서 제어, 공유 메모리 통신, 플랫폼 정의 |
| [py/web_teleop.py](py/web_teleop.py) | 카메라, 웹 조종 서버, AI 추론, 워치독, 데이터 수집 |
| [scripts/](scripts/) | 데이터 전처리, 라벨링, 분할, 모델 학습 |
| [models/pipe_512.pt](models/pipe_512.pt) | 학습된 YOLO11n 가중치 |
| [docs/](docs/) | 구성도, 성능 비교 JSON, 혼동행렬, 검출 예시 |
| [demo/](demo/) | 시연 영상 원본 |
| [Makefile](Makefile) · [requirements.txt](requirements.txt) | C 빌드 설정과 Python 의존성 |
| [cam_cal.json.example](cam_cal.json.example) | 좌우 휠 확장·수축 시간과 초기 위치 예시 |

<a name="lessons"></a>

## 7. 개발 과정과 한계

### 개발 중 겪은 문제와 해결 과정

- **초기 4륜 설계의 공간 제약**: 처음에는 독립 구동 4륜으로 설계했으나 지름 200 mm T자 분기관에서 회전 여유가 나오지 않고 배선도 복잡해졌다. 상·하 보조바퀴가 차체를 받치는 가변 2륜 구조로 바꾸고, 보유한 AX-12+ 2개와 12 V 상시 점등 LED로 단순화했다.
- **휠 확장 시 USB 이더넷 단절**: 휠을 95%까지 펼친 직후 USB 이더넷 연결이 끊기는 문제가 있었다. 당시 Pi 5 전압 기록은 `5.20~5.23 V`였으나 단절 원인은 확정하지 못했다. 입구가 열린 직선 배관 시험에서는 Wi-Fi 핫스팟 기반 웹 조종으로 전환해 단절 문제를 우회했다.
- **웹 조종과 YOLO 동시 실행 시 CPU 발열**: 추론을 최대 속도로 계속 돌리자 Pi 5 CPU 온도가 `69.2 °C`까지 올라갔다. 필요할 때만 `Y` 키로 추론을 켜고 프레임 간 휴식(`0.20초`, 상한 ~5 FPS)과 `80 °C` 이상 자동 추론 중지를 넣은 뒤 CPU 온도가 `60.0 °C`(유휴 `57.9 °C / 5.22 V`)로 안정됐다.
- **좌우 휠 확장 속도와 직진 편차**: 완전 확장 시간이 왼쪽 `14.35초`, 오른쪽 `16.16초`로 `1.81초` 차이가 났다. `cam_cal.json`에 실측 시간을 넣어 비율대로 구동 시간을 나눠 주는 방식(예: 50% 확장 시 좌 7.18초 / 우 8.08초)과 IMU Roll 확인을 적용했다. 주행 모터도 좌우 출력 비를 `1.08:1.00`으로 보정해 직진 속도 오차를 `1.3%`까지 줄였다.
- **I2C 버스 충돌**: PCA9685 서보 제어와 ToF·IMU 센서 읽기가 `/dev/i2c-1`을 같이 쓰면서 간섭이 생길 수 있었다. 모든 I2C 접근을 C `libpipehw.so`로 합치고 `g_i2c_mtx` 뮤텍스와 `I2C_RDWR` 재시도로 묶어 충돌 없이 동작하게 했다.
- **작은 구멍(`hole`) 검출 성능과 데이터 누수**: `416` 입력에서는 작은 구멍의 AP50이 `86.44%`에 그쳤고, 연속 주행 프레임을 무작위로 나누면 성능이 부풀려질 우려가 있었다. 정지 중복 25장을 빼고 세션별 블록 층화 `7:2:1` 분할을 적용한 뒤 입력을 `512`로 올려 `hole` AP50을 `98.85% (+12.41%p)`, 전체 Test mAP50을 `90.13%`까지 끌어올렸다.

### 현재 버전의 한계와 개선 사항

- **곡관·장거리 배관 검증 부족**: 이번 실기 시험은 φ200 직선 금속 덕트 위주로 진행했다. 긴 배관이나 굴곡 구간에서는 Wi-Fi 신호가 약해질 수 있어 실제 통신 가능 거리를 추가로 측정하고 유선·릴레이 방안을 검토해야 한다.
- **웹 조종 모드의 수동 정지 구조**: 현재 웹 조종 모드에서는 결함이 잡히면 화면에 경고만 띄우고 공유 메모리에 발행하며, 감속·정지는 조종자가 판단한다. 공유 메모리 수신 측에서 연속 결함이나 근접 장애물(ToF) 발생 시 자동으로 감속·정지하는 안전 정책까지 실기 주행에 통합하는 것이 향후 과제다.
- **데이터 다양성과 유선 테더**: 실제 노후 배관의 균열·부식·습기 데이터가 더 필요하고, 24.1 V 유선 테더가 길어질수록 주행 저항이 생기므로 추후 배터리 내장이나 경량 케이블 구성을 검토할 필요가 있다.

<a name="team"></a>

## 8. 팀원 및 역할

| 이름 (역할) | 담당 분야 | 세부 업무 |
|---|---|---|
| 양윤종 (팀장) | 프로젝트 총괄 및 HW 제작 | 프로젝트 관리, 가변 2륜 기구 설계·제작, 3계통 DC-DC 전원 회로 구성 및 배선 |
| 구현규 (팀원) | 임베디드 SW 개발 | C11 기반 AX-12+·PCA9685·ToF·IMU 제어(`libpipehw.so`), 멀티스레드 동기화 및 POSIX IPC 구현 |
| 박진성 (팀원) | 온디바이스 AI 개발 | 배관 데이터셋 수집·전처리·분할 파이프라인 구축, YOLO11n 학습·비교 실험, NCNN 변환 및 추론 최적화 |
| 김현구 (팀원) | 웹 서비스 개발 및 문서화 | 웹 원격 조종 UI, MJPEG 스트리밍, YOLO 검출 결과 시각화, 발표 자료 및 보고서 정리 |

---

## 참고 자료

- [ROBOTIS AX-12A/AX-12+ 제어 테이블](https://emanual.robotis.com/docs/en/dxl/ax/ax-12a/)
- [ROBOTIS DYNAMIXEL C SDK 설치 안내](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/library_setup/c/)
- [Ultralytics Raspberry Pi + NCNN 가이드](https://docs.ultralytics.com/guides/raspberry-pi/)
- [Raspberry Pi 5 사양](https://www.raspberrypi.com/products/raspberry-pi-5/)
- [NXP PCA9685 데이터시트](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf)

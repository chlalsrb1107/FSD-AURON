<div align="center">

# FSD · Full Semester Driving

### S32K144 기반 실물 연동 수동·자동주행 시뮬레이터

**2026 · 경북대학교 전자공학부 · 마이크로프로세서설계실험**

`S32K144` · `Embedded C` · `Python` · `Bluetooth UART` · `DYNAMIXEL`

[프로젝트 개요](#프로젝트-개요) · [실제 시연](#실제-시연) · [시스템 구조](#시스템-구조) · [실행 방법](#실행-방법) · [검증 결과](#검증-결과)

<img src="docs/images/prototype-overview.jpg" alt="FSD 실제 시제품 — MCU 보드, 가상 주행 화면, 물리 조향 핸들" width="900">

<sub>실제 S32K144 제어보드와 AURON Dashboard, MX-28AT 조향 시스템을 연결한 완성 시제품</sub>

</div>

## 프로젝트 개요

**FSD(Full Semester Driving)**는 실제 핸들, 센서 및 액추에이터를 PC 기반 가상 도로와 양방향으로 연동하는 임베디드 시스템입니다. 수동주행에서는 물리적인 조작이 가상 차량에 반영되고, 자동주행에서는 가상 교통 상황을 바탕으로 생성한 제어 명령이 실제 하드웨어를 구동합니다.

| 주요 기능 | MANUAL | AUTO |
| :--- | :--- | :--- |
| **조향** | 실제 핸들의 위치로 가상 차량 제어 | PC 목표 조향값으로 실제 핸들 회전 |
| **가속·제동** | 가속·제동 스위치 | 전방 교통 상황 기반 목표 속도 |
| **돌발 상황** | 초음파 센서 입력에 사용자 대응 | 인접 차선 확인 후 회피 또는 감속 |
| **편의 기능** | 방향지시등, 와이퍼, 공조 조작 | 교통·강우·온도에 따라 자동 연동 |
| **계기판** | 속도, 모의 RPM, 거리, FND 및 LCD | 동일 정보 및 자동주행 상태 |

## 실제 시연

<table>
<tr>
<td width="50%" align="center"><img src="docs/images/manual-driving.jpeg" alt="수동주행 시연" width="100%"><br><b>MANUAL · 직접 조향</b><br>실제 핸들 입력을 가상 차량에 반영</td>
<td width="50%" align="center"><img src="docs/images/auto-steering.jpeg" alt="자동주행 시연" width="100%"><br><b>AUTO · 자동 조향</b><br>가상 교통 판단에 따라 핸들과 LED 제어</td>
</tr>
<tr>
<td align="center"><img src="docs/images/ultrasonic-event.jpeg" alt="초음파 입력과 충돌 경고 시연" width="100%"><br><b>센서 이벤트</b><br>실물 초음파 센서로 가상 앞차 급정지 생성</td>
<td align="center"><img src="docs/images/motor-instruments.jpeg" alt="모터 및 계기판 실물 구동" width="100%"><br><b>구동 및 표시</b><br>PWM 바퀴·RPM 바늘·FND 연동</td>
</tr>
<tr>
<td align="center"><img src="docs/images/turn-signal.jpeg" alt="방향지시등 실물 동작" width="100%"><br><b>방향지시등</b><br>스위치 및 LED 순차 점등</td>
<td align="center"><img src="docs/images/steering-power.jpg" alt="다이나믹셀 조향부 실물" width="100%"><br><b>조향 시스템</b><br>MX-28AT 및 별도 모터 구동 전원</td>
</tr>
</table>

> 모든 위 사진은 최종 보고서의 실제 시제품·시연 장면입니다. 초음파 충돌 경고 사진은 수동주행 대응 실패 상황을 시연한 것입니다.

## 시스템 구조

<div align="center">
<img src="docs/images/system-architecture.png" width="780" alt="FSD 전체 시스템 아키텍처">
</div>

| 구성 | 기술 및 역할 |
| :--- | :--- |
| MCU | NXP S32K144 EVB, Embedded C, S32 Design Studio |
| 입출력 | GPIO, ADC, FTM/PWM, LPIT, LPUART, 센서 및 LED/FND/OLED/LCD |
| 조향 | DYNAMIXEL MX-28AT, 위치 피드백 및 목표 위치 제어 |
| 통신 | HC-06 Bluetooth SPP, UART 9600 bps, 양방향 상태·제어 메시지 |
| PC | Python, Tkinter, pySerial, 가상 도로 및 교통 모델 |
| 자동주행 | 주변 차량 위치 기반 차선 유지·차선 변경·감속·정지 판단 |

**수동주행:** 실제 핸들·스위치 → MCU → Bluetooth → 화면의 가상 차량

**자동주행:** PC 교통 상황 판단 → Bluetooth → MCU → 실제 조향·물리 출력

## 핵심 구현

- **실시간 시리얼 인터페이스:** DRV, WX, CAB, RPM, MX 상태 프레임과 RUN, MANUAL, AUTO 제어 명령 처리.
- **주행 모델:** 가상 도로·차선·주변 차량, 횡방향 위치 및 충돌 판정.
- **센서 연동:** 초음파 센서 유효 거리 5 cm 미만에서 앞차 급정지 이벤트 생성.
- **환경 상태 제어:** 조도 ADC 1200/1450 및 상대습도 50%/46% 히스테리시스 적용.
- **액추에이터 제어:** 핸들 위치 피드백, PWM 바퀴·와이퍼, RPM 바늘 및 표시 장치 연동.
- **상태 및 통신 관리:** 조향 보정, 정차 상태 모드 전환, 데이터 유효성 검사 및 오래된 프레임 처리.

## 코드 구조

```text
FSD-AURON/
├── src/                    # MCU 애플리케이션 C 코드
│   ├── main.c             # 모드·주행 상태·타이머
│   ├── telemetry.c        # Bluetooth UART
│   ├── dxl_manual.c       # 조향 보정·위치 제어
│   ├── dxl_uart.c         # DYNAMIXEL 통신
│   └── kit_io.c           # 센서·주변장치
├── dashboard/              # PC 애플리케이션
│   ├── dashboard.py       # UI·통신·자동주행 판단
│   ├── drive_scene.py      # 교통·차선·충돌 모델
│   └── filming.py         # 오프라인 촬영 데모
├── tests/                  # 회귀 및 오프라인 주행 테스트
├── docs/images/            # 실제 시제품 및 시연 사진
└── requirements.txt
```

## 실행 방법

### PC Dashboard

Python 3.10 이상 및 Tkinter 환경에서 실행합니다.

```bash
python -m pip install -r requirements.txt
python dashboard/dashboard.py
```

보드 없이 모의 주행을 재현하려면:

```bash
python dashboard/dashboard.py --showcase
```

### S32K144 연결

NXP S32 Design Studio에서 S32K144 EVB 프로젝트를 구성하고 프로젝트의 C 소스를 적용합니다. NXP 제공 장치 헤더·시작 코드·링커 파일은 재배포 조건 확인 전까지 공개 저장소에 포함하지 않았으므로, 공식 툴체인 또는 원본 제출 프로젝트에서 확보해야 합니다.

HC-06을 PC에 페어링한 후 Dashboard에서 COM 포트를 선택하고 Connect → 조향 중앙/우측 보정 → 정차 상태에서 Mode를 전환합니다. 실제 배선 및 전원 구성은 원본 회로와 각 부품의 정격을 확인하세요.

## 검증 결과

<div align="center">

| Python 회귀 테스트 | 오프라인 주행 | 근접 이벤트 | 시뮬레이션 충돌 |
| :---: | :---: | :---: | :---: |
| **22 / 22 통과** | **60회 × 120초** | **560건** | **0건** |

</div>

2026-12-28 최종 제출 코드 기반 오프라인 재검증 결과입니다.

```bash
python -m unittest discover -s dashboard -p "test_*.py"
python tests/traffic_trials.py
```

[상세 검증 기록](docs/verification.md) · 실물 보드 및 Windows GCC 기반 MCU 호스트 테스트는 이번 재검증에서 재실행하지 않았습니다.

## 개발 과정 및 문제 해결

| 문제 | 해결 |
| :--- | :--- |
| 조도·습도 경계에서 화면 상태 반복 전환 | 진입·복귀 임계값을 분리한 히스테리시스 |
| 실습 키트 초음파·LCD 불량 | 센서 응답 → MCU 처리 → UART → PC 수신 순으로 확인 후 외장 모듈 적용 |
| 다이나믹셀 구동 전원 | 독립 모터 전원 및 공통 GND 구성 |
| 수동/자동 제어 간섭 | 모드·조향 보정·통신 유효성 및 정차 상태 기반 제어 |

---

<sub>학습용 모형 프로젝트입니다. 실제 도로에서 운행하는 자율주행 제품이 아니며 검증 수치는 지정된 가상 교통 시나리오에 한정됩니다. 제출 보고서·영상·개인 식별 정보·빌드 결과물 및 NXP 제공 SDK 파일은 공개 저장소에서 제외합니다. 프로젝트 코드에 별도의 공개 라이선스를 부여하지 않았습니다.</sub>


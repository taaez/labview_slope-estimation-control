# 경사 외란 보상 기반 3륜 차량 속도·위치 제어 (LabVIEW · myRIO)

NI myRIO-1900과 LabVIEW Real-Time으로 만든 3륜 차량 제어 프로젝트입니다. 경사 센서 없이 **가속도계와 엔코더를 칼만필터로 융합해 경사를 추정**하고, 그 값으로 **경사 피드포워드**를 걸어 20° 경사에서도 속도를 유지하고, 경사 위에서 정지 명령을 받으면 **그 자리에 버티도록** 했습니다.

동국대학교 컴퓨터응용제어(MEC4097) 개인 프로젝트이며, 차체 3D 프린팅부터 LabVIEW 구현, 모델 식별, 실차 실험까지 혼자 진행했습니다.

> VI 파일은 바이너리라서 GitHub에서 열리지 않습니다. 이 문서에서 VI별 블록 다이어그램 캡처와 함께 구조를 설명합니다.
> 설계 근거, 시뮬레이션 검증, 실험 비교, 문제 해결 과정은 [상세 설계·실험 기록](documentation/DETAILED_NOTES.md)에 정리했습니다.

<p align="center">
  <img src="documentation/images/rt_main_front_panel.png" width="900" alt="RT_main.vi 프런트 패널: 모드 버튼, Speed/Slope/Duty 차트, Params 클러스터">
  <br><sub>RT_main.vi 프런트 패널. 20° 경사 실차 실험 직후 화면</sub>
</p>

## 핵심 결과

| 항목 | 결과 |
| --- | --- |
| 20° 경사 진입 시 속도 저하 (목표 0.3 m/s) | 피드포워드 끔 0.125 m/s → 켬 0.065 m/s (**약 48% 감소**) |
| 20° 경사 위 정지 | Hold: 진입 위치에서 **+1.3~1.7 cm** 안에 정지 유지 / Stop: **21.3 cm** 밀려 내려감 |
| 경사 추정 | 가속도계 단독 각도는 주행 중 −15°~40° 요동, 칼만 추정은 0° → 20°로 매끄럽게 수렴 |
| 출력 포화 | 보정 후 20° 등판 중 최대 듀티 0.52, 상한 0.85에 걸리지 않음 |

## 사용 기술

- **LabVIEW Real-Time** (myRIO 타깃, 100 Hz 제어 루프)
- 구조: Flat Sequence, Case 구조 기반 상태 머신, Shift Register, Feedback Node, Formula Node, Type Def(Cluster, Enum), SubVI 모듈화
- 제어: 정상상태 칼만필터, 경사 피드포워드, PI + 안티와인드업(조건부 적분), Bumpless 전환, 위치 PD, 극배치 이득 설계
- 하드웨어: myRIO MXP(PWM, DIO, 엔코더), 내장 3축 가속도계, A4973 모터 드라이버

---

## 목차

1. [하드웨어](#1-하드웨어)
2. [제어 구조](#2-제어-구조)
3. [LabVIEW 소프트웨어 구조](#3-labview-소프트웨어-구조)
4. [VI별 상세](#4-vi별-상세)
5. [파라미터 결정 과정](#5-파라미터-결정-과정)
6. [실차 실험 결과](#6-실차-실험-결과)
7. [한계와 개선 방향](#7-한계와-개선-방향)
8. [저장소 구성과 실행 환경](#8-저장소-구성과-실행-환경)

---

## 1. 하드웨어

<p align="center">
  <img src="documentation/images/hardware_top.jpg" width="300" alt="차체 윗면: myRIO와 모터 어댑터 보드">
  <img src="documentation/images/hardware_side.jpg" width="300" alt="차체 측면: 구동륜 모터와 엔코더">
  <br><sub>왼쪽: 차체 윗면 (myRIO와 모터 어댑터 보드), 오른쪽: 차체 측면 (구동 모터와 엔코더)</sub>
</p>

| 항목 | 내용 |
| --- | --- |
| 제어기 | NI myRIO-1900 (LabVIEW Real-Time) |
| 모터 드라이버 | MXP A 포트 모터 어댑터 (A4973 드라이버) |
| 모터 | 12 V 엔코더 기어모터, 기어비 19.24 |
| 차체 | 3D 프린팅 3륜. 후방 중앙 구동륜 1개, 앞바퀴 2개. 직진만 함 |
| 센서 | 모터 엔코더(위치·속도), myRIO 내장 가속도계 X축(경사) |
| 경사판 | 3D 프린팅 거치대로 각도를 고정한 합판 (실험 각도 20°) |

| 신호 | myRIO 채널 | 용도 |
| --- | --- | --- |
| PWM | A/PWM0 (DIO8), 1 kHz | 모터 듀티 |
| DIR | A/DIO6 | 회전 방향 |
| ENC | A/ENC (DIO11, DIO12) | 위치 x_m, 속도 v_mps |
| 가속도계 | 내장 3축 (X축 사용) | 진행 방향 비력 f_x |

---

## 2. 제어 구조

<p align="center">
  <img src="documentation/images/control_structure.png" width="850" alt="전체 제어 블록 다이어그램">
  <br><sub>전체 제어 블록 다이어그램</sub>
</p>

| 모드 | 제어 | 용도 |
| --- | --- | --- |
| Stop | u = 0 | 초기 상태, 안전 정지, TRIP 해제 |
| OpenLoop | u = u_open | 개루프 스텝 시험으로 모델 식별 |
| Drive | 속도 PI + 경사 FF | 목표 속도 v_ref 추종 |
| Hold | 위치 PD + 경사 FF | Hold 진입 위치를 유지 |

---

## 3. LabVIEW 소프트웨어 구조

### 프로젝트 구성

<p align="center">
  <img src="documentation/images/project_explorer.png" width="550" alt="LabVIEW Project Explorer: myRIO 타깃 아래 Ctrl, Est, IO, Shared 폴더">
</p>

기능별로 SubVI를 나누고, myRIO 타깃 아래에 역할별 폴더(Ctrl, Est, IO, Shared)로 정리했습니다.

| VI | 역할 | 구현 방식 |
| --- | --- | --- |
| `RT_main.vi` | 최상위 실시간 루프, 모드 상태 머신 | Flat Sequence + While Loop + Case |
| `PI_AW.vi` | 속도 PI + 안티와인드업 + Bumpless 입력 | 그래픽 노드 |
| `Speed_Calc.vi` | 엔코더 카운트 → 위치, 속도 | 배열 FIFO + Feedback Node |
| `Slope_Est.vi` | 칼만필터 경사 추정 | Formula Node |
| `IO.vi` | PWM, 방향, 엔코더, 가속도계 입출력 | myRIO Express VI |
| `Params.ctl` | 모든 파라미터를 묶은 클러스터 | Type Def |
| `Mode.ctl` | 운전 모드 4개 | Type Def Enum |
| `test/Plant_sim.vi` | 가상 차량 (IO.vi와 같은 단자) | Formula Node |

---

## 4. VI별 상세

### 4.1 RT_main.vi: 최상위 실시간 루프

<p align="center">
  <img src="documentation/images/rt_main_block_diagram.png" width="950" alt="RT_main.vi 블록 다이어그램: Flat Sequence 3칸 안에 While Loop와 Mode Case 구조">
  <br><sub>RT_main.vi 블록 다이어그램 (myRIO 타깃). Mode Case는 Drive 프레임이 보이는 상태</sub>
</p>

**Flat Sequence 3칸으로 실행 순서를 보장합니다.**

| 칸 | 동작 | 이유 |
| --- | --- | --- |
| ① 초기화 | u = 0 출력, For Loop로 가속도계 50회 평균 → `acc_bias_auto` | 출력을 먼저 안전 상태로 만들고, 평지에서 가속도계 영점을 자동 보정 |
| ② 제어 루프 | While Loop, 10 ms 주기 | 본 제어 |
| ③ 종료 | u = 0 출력 | 루프가 끝나도 모터가 돌지 않도록 |

**While Loop 안의 주요 구성**

- **모드 선택 (상태 머신)**: STOP, OPEN, DRIVE, HOLD 버튼을 배열로 묶어 눌린 버튼 번호를 찾고 `Mode.ctl` Enum으로 바꿉니다. 아무 버튼도 안 눌렸으면 이전 모드를 유지합니다.
- **Shift Register 3개**

  | 이름 | 용도 |
  | --- | --- |
  | u_prev | 이번 주기에 IO.vi로 내보낼 출력, Bumpless 계산 |
  | mode_prev | 모드가 바뀐 순간 감지 (Reset, Hold 위치 기억) |
  | x_hold | Hold 진입 순간의 위치 |

- **x_hold 갱신**: 모드가 바뀌는 순간(mode ≠ mode_prev)에만 현재 위치 x_m을 저장하고, 나머지 주기에는 이전 값을 유지합니다.
- **TRIP 래치**: |v_mps| > v_max_mps(0.8 m/s)이면 출력을 0으로 끊고, Stop을 누를 때까지 유지합니다. 래치가 없으면 차단과 재가속이 반복됩니다.
- **loop_ms**: Tick Count 차이로 실제 루프 주기를 표시해 10 ms가 지켜지는지 확인합니다.

**Mode Case 구조의 Drive와 Hold 프레임**

<p align="center">
  <img src="documentation/images/rt_main_case_drive.png" width="380" alt="Mode Case Drive 프레임: PI_AW.vi 호출과 I_init 계산">
  <img src="documentation/images/rt_main_case_hold.png" width="380" alt="Mode Case Hold 프레임: 위치 PD와 피드포워드">
  <br><sub>왼쪽 Drive 프레임, 오른쪽 Hold 프레임</sub>
</p>

**Drive: 속도 제어는 PI_AW.vi가 전담하고, 케이스 안에서는 Bumpless용 I_init만 계산합니다.**

```
e      = v_ref − v_mps
I_init = u_prev − Kp·e − u_ff
```

모드가 바뀌는 순간 Reset이 켜지고 PI_AW.vi가 적분을 I_init으로 맞춥니다. 그러면 출력은 다음과 같습니다.

```
u = Kp·e + I_init + u_ff = u_prev
```

직전 듀티와 같은 값에서 출발하므로 모드 전환 순간 듀티가 튀지 않습니다(**Bumpless 전환**). I_init은 PI_AW.vi가 실행되기 **전에** 있어야 하므로, PI_AW 안의 e를 쓰지 않고 케이스 안에서 e를 따로 계산합니다(데이터 흐름 순환 방지).

**Hold: 위치 PD + 피드포워드를 케이스 안에서 직접 계산합니다.**

```
e_x = x_hold − x_m
u   = Kp_hold·e_x − Kd_hold·v_mps + u_ff     → In Range and Coerce (±u_max)
```

- D항은 오차를 미분하지 않고 이미 측정 중인 엔코더 속도를 씁니다.
- **적분항을 넣지 않았습니다.**
  - 경사 중력은 피드포워드가 바로 상쇄합니다. 20° Hold에서 정지 유지 듀티의 대부분(0.34)을 FF가 담당했습니다.
  - 기어박스 마찰이 큰 구동계에서 위치 적분은 정지 마찰을 넘을 때까지 쌓였다가 한 번에 튀는 스틱-슬립 헌팅을 일으킬 수 있습니다.
  - 위치는 속도의 적분이라 차량 자체에 적분 요소가 이미 있습니다. PI를 쓰면 감쇠가 부족한 3차 시스템이 되지만, PD는 2차 표준형으로 이득을 설계할 수 있습니다.
- 적분 상태가 없으니 SubVI로 분리하지 않았고, Anti-windup과 Bumpless도 필요 없습니다.
- Drive에서 Hold로 넘어가는 순간에는 e_x = 0이므로 u = −Kd_hold·v_mps + u_ff가 되어 즉시 제동이 걸립니다.

**Stop과 OpenLoop**: Stop은 u = 0, OpenLoop은 u = u_open을 그대로 내보냅니다. OpenLoop은 모델 식별용 스텝 시험에 썼습니다.

### 4.2 PI_AW.vi: 속도 PI 제어기 + 안티와인드업

<p align="center">
  <img src="documentation/images/pi_aw.png" width="750" alt="PI_AW.vi 블록 다이어그램">
</p>

| 입력 | 출력 |
| --- | --- |
| v_ref, v_meas, u_ff, I_init, Params, Reset | u, sat, I_out, e_out |

블록 다이어그램을 왼쪽에서 오른쪽 순서로 보면 이렇게 계산합니다.

| 순서 | 노드 | 의미 |
| --- | --- | --- |
| ① | v_ref − v_meas | 오차 e |
| ② | First Call? OR Reset → Select(I_init, 이전 I) | 처음 실행하거나 모드 전환 시 적분을 I_init으로 (Bumpless) |
| ③ | Kp·e + I + u_ff | PI 출력 + 피드포워드 |
| ④ | In Range and Coerce (±u_max) | 액추에이터 포화 제한, 걸리면 sat = True |
| ⑤ | allow = ¬sat OR (u·e < 0) | 안티와인드업 판단 |
| ⑥ | allow일 때만 I ← I + Ki·dt·e | 조건부 적분 |
| ⑦ | In Range and Coerce (±u_max) | 적분값 자체도 제한 |
| ⑧ | Feedback Node | 적분 상태를 다음 주기로 |

**안티와인드업(조건부 적분)**: 듀티가 u_max에 걸린 상태에서 적분을 계속 쌓으면, 포화가 풀리는 순간 과하게 쌓인 적분 때문에 차가 튀어나갑니다. 그래서 포화 중에는 **포화를 풀어 주는 방향(u·e < 0)일 때만** 적분합니다. 역계산(back-calculation) 방식보다 조정할 파라미터가 없어 단순합니다. 가상 모터 단위 시험에서 포화 해제 후 최대 속도가 안티와인드업 없이 목표의 2.3배(1.15 m/s), 있을 때 1.48배(0.74 m/s)였습니다.

### 4.3 Speed_Calc.vi: 엔코더 → 위치, 속도

<p align="center">
  <img src="documentation/images/speed_calc.png" width="500" alt="Speed_Calc.vi 블록 다이어그램">
</p>

| 입력 | 출력 |
| --- | --- |
| Count (I32), Params, Reset | x_m, v_mps |

1. **환산 계수**: m_pc = 2π·wheel_r_m / (enc_cpr · gear_ratio) ≈ 0.78 mm (카운트 1개당 이동 거리)
2. **위치**: Reset 순간의 카운트를 원점으로 기억(Feedback Node)하고, x_m = (Count − count0) · m_pc
3. **이동창 버퍼**: Build Array → 크기 비교 → Delete From Array → Feedback Node로 최근 N_win + 1개 카운트를 FIFO로 유지
4. **속도**: 가장 새 카운트와 가장 오래된 카운트의 차이로 계산

```
v_mps = (c_k − c_(k−N)) · m_pc / (N · dt),   N = N_win = 10, dt = 0.01 s
```

**왜 이동창인가**: 10 ms 동안 들어오는 카운트는 몇 개뿐이라 한 주기 차분은 속도가 계단처럼 튑니다. 창을 10주기로 늘리면 해상도가 10배 좋아집니다(0.0078 m/s). 대가는 창 길이 절반인 약 50 ms 지연이며, 이 지연은 PI 대역폭 상한을 정할 때 반영했습니다.

### 4.4 Slope_Est.vi: 칼만필터 경사 추정 (Formula Node)

<p align="center">
  <img src="documentation/images/slope_est.png" width="750" alt="Slope_Est.vi 블록 다이어그램: Formula Node 안의 칼만필터 코드">
</p>

| 입력 | 출력 |
| --- | --- |
| ax, ay, az (g), v_enc, Params, Reset | v_hat, s_hat, f_X, theta_deg, theta_static_deg |

**모델**: 상태는 속도 v와 경사 감속 s = g·sinθ이고, 경사는 천천히 변한다고 가정했습니다.

```
v(k+1) = v(k) + dt·(f_x − s(k))
s(k+1) = s(k)                    (random walk)
측정    y = v_enc
```

**Formula Node 코드**

```c
float64 a, vp, e, r, r2;
if (axis == 0) a = ax;
else if (axis == 1) a = ay;
else a = az;
fx = sgn * (a - bias) * 9.81;            /* 차체 진행방향 비력 [m/s^2] */
if (rst > 0.5) {                          /* 시작: 정지 상태로 가정 */
    vh = v_enc;
    sh = fx;
} else {
    vp = vh_prev + dt * (fx - sh_prev);   /* 예측 */
    e  = v_enc - vp;                      /* 엔코더와의 오차 */
    vh = vp + K1 * e;                     /* 속도 보정 */
    sh = sh_prev + K2 * e;                /* 경사항 g·sinθ 보정 */
}
r = sh / 9.81;  if (r > 1) r = 1;  if (r < -1) r = -1;
th_deg = asin(r) * 57.29578;
r2 = fx / 9.81; if (r2 > 1) r2 = 1; if (r2 < -1) r2 = -1;
th_st_deg = asin(r2) * 57.29578;          /* 정지 시에만 유효한 단순 각도 */
```

vh, sh는 Formula Node 밖의 Feedback Node로 다음 주기의 vh_prev, sh_prev가 됩니다.

**측정하지 않는 경사를 알아내는 원리**: 가속도계로 예측한 것보다 실제(엔코더)로 덜 빨라졌다면, 가속도계 계산에 빠진 무언가가 차를 잡아당기고 있다는 뜻입니다. 그 차이 e를 K2로 경사 추정에 옮깁니다. e < 0일 때 ŝ를 키워야 하므로 K2는 음수입니다.

**노면 저항이 경사로 새지 않는 이유**: 노면 저항은 실제 가속도를 줄이고, 가속도계도 그 감속을 그대로 재므로 예측과 측정이 함께 줄어 e가 생기지 않습니다. 노면 저항은 PI 적분이 처리합니다.

**칼만 이득**: Q = diag(2.5×10⁻⁷, 1×10⁻⁵), R = 1×10⁻⁴로 두고 이산 리카티 방정식을 반복해 정상상태 이득 K = [0.0897, −0.3017]을 얻었습니다. 시변 칼만필터도 약 1초 안에 이 값으로 수렴하므로, 매 주기 공분산을 계산하지 않는 **정상상태(고정 이득) 칼만필터**로 구현했습니다.

### 4.5 IO.vi: myRIO 입출력

캡처는 없지만 구성은 다음과 같습니다. `Plant_sim.vi`와 단자 모양(입력 u, Params / 출력 Count, ax, ay, az)이 같아서, RT_main에서 이 SubVI 하나만 바꿔 끼우면 시뮬레이션과 실차를 오갑니다.

```
u → ±u_max 제한 → |u| + u_dead (|u| > 0.001 일 때만) → 1 − duty (극성 반전) → PWM (1 kHz)
u < 0 XOR dir_invert → DIR
Encoder Counter → enc_invert면 Negate → Count
Accelerometer X, Y, Z → ax, ay, az
```

- **데드밴드 보상 u_dead**를 PI 안이 아니라 IO.vi 출력 직전에 둔 것은, 제어기 로직과 액추에이터 비선형 보정을 분리하기 위해서입니다.
- **1 − duty 반전**은 드라이버 ENABLE이 active-low이기 때문입니다([상세 기록 7장](documentation/DETAILED_NOTES.md#7-문제-해결-기록)).

### 4.6 Params.ctl, Mode.ctl: Type Def

<p align="center">
  <img src="documentation/images/params_ctl.png" width="700" alt="Params.ctl 클러스터: 기구, 모델, 속도 제어, 정지 유지, 추정, 안전 파라미터">
</p>

| 그룹 | 파라미터 | 의미 |
| --- | --- | --- |
| 기구 | wheel_r_m, gear_ratio, enc_cpr | 바퀴 반지름, 기어비, 모터축 1회전 카운트 |
| | dt_s, N_win | 제어 주기, 속도 이동창 길이 |
| 모델 | K_model, tau_s, alpha | 듀티당 정상속도, 시정수, FF 보정 계수 |
| 속도 제어 | Kp, Ki, u_max, u_dead, K_ff | PI 이득, 출력 상한, 데드밴드 보상, 경사 FF 계수 |
| 정지 유지 | Kp_hold, Kd_hold | 위치 PD 이득 |
| 추정 | acc_axis, acc_sign, acc_bias_g, kf_K1, kf_K2 | 가속도 축·부호·영점, 칼만 이득 |
| 안전 | v_max_mps | TRIP 속도 상한 |

`Mode.ctl`은 Stop, OpenLoop, Drive, Hold 네 값을 가진 Enum이고, RT_main의 Case 선택자로 씁니다.

---

## 5. 파라미터 결정 과정

값을 감으로 넣지 않고, **개루프 스텝 응답으로 차량 모델을 식별하고, 폐루프 특성방정식을 2차 표준형에 맞춰 이득을 계산한 뒤, 실차 시험으로 보정**하는 순서로 정했습니다.

| 단계 | 왜 | 어떻게 | 결과 |
| --- | --- | --- | --- |
| ① 기구·센서 실측 | 모든 환산과 보상의 기준 | 바퀴 10회전 카운트(기어비), 1 m 직진 카운트(반지름), 듀티를 0.02씩 올리고 내려 기동 경계 측정 | gear_ratio 19.24, r 0.0285 m, u_dead 0.13 |
| ② 스텝 응답 모델 식별 | 이득 계산에 모델이 필요 | OpenLoop로 듀티 0.20/0.25/0.30 계단 입력, 정상속도 최소제곱 직선, 63% 도달 시간 | K = 3.7, τ = 0.1 s, u0 ≈ 0.1 |
| ③ 2차 특성방정식 피팅 | 원하는 응답에서 이득을 역산 | 폐루프 특성방정식을 2차 표준형에 일치, ζ = 1, 지연 때문에 ω_n 제한 | Kp 0.16, Ki 1.73 |
| ④ 평지 튜닝 | 모델은 근사 | 한 번에 한 이득만 바꿔 비교 (Ki 1.7 vs 1.0, Kp_hold 2.7 vs 5.0) | Ki 1.7, Kp_hold 5.0, Kd_hold 0.45 |
| ⑤ 20° 경사 보정 | 평지(경부하) 모델이 경사(고부하)에서 안 맞음 | 모델값 K_ff로 등판 → 포화 관찰 → 실측 중력분 기준 재보정 | K_ff 0.027 → 0.1, u_max 0.6 → 0.85 |
| 칼만 이득 | 시행착오 대신 잡음 특성으로 | Q, R → 이산 리카티 방정식 | K1 0.09, K2 −0.30 |

### 5.1 스텝 응답으로 1차 모델 식별

듀티 u에 대한 속도 v를 1차 시스템으로 보고, 바닥·기구 마찰은 명령에서 일정량 u0를 빼는 잔여 데드밴드로 근사했습니다. (모터 자체 데드밴드 u_dead 0.13은 IO.vi가 이미 더해 주므로, u0는 그 위에 남는 저항분입니다.)

```
모델       τ·dv/dt + v = K·(u − u0)
스텝 응답   v(t) = v_ss·(1 − e^(−t/τ)),   v_ss = K·(u − u0)
```

- **K, u0**: 여러 u에서 정상속도 v_ss를 재서 직선 v_ss = K(u − u0)에 맞추면 기울기가 K, u축 절편이 u0입니다.
- **τ**: t = τ에서 v = 0.632·v_ss이므로 63% 도달 시간이 τ입니다.

<p align="center">
  <img src="documentation/images/exp_step_response.png" width="420" alt="개루프 스텝 시험 u=0.25">
  <br><sub>OpenLoop 스텝 시험 (u = 0.25). 빨강 v_mps, 아래 차트는 듀티 명령</sub>
</p>

**측정 데이터** (각 2회, 차트 눈금 판독 오차 ±0.02)

| u_open | v_ss 1회 | v_ss 2회 | 대표값 (m/s) | 63% 도달 칸 (10 ms) |
| --- | --- | --- | --- | --- |
| 0.15 | 0.25~0.38 (4회) | | 제외 | 22~25 |
| 0.20 | 0.33 | 0.38 | 0.35 | 13~15 |
| 0.25 | 0.53 | 0.55 | 0.54 | 13~15 |
| 0.30 | 0.73 | 0.71 | 0.72 | 13~15 |

u = 0.15는 출발·정지 경계라 정지 마찰과 운동 마찰 차이가 결과를 지배해 값이 크게 흩어져 적합에서 제외했습니다.

**계산**

```
K  = Σ(u−ū)(v−v̄) / Σ(u−ū)²
   = [(−0.05)(−0.187) + 0 + (0.05)(0.183)] / (2 × 0.05²)  ≈ 3.7  m/s per duty
u0 = ū − v̄/K = 0.25 − 0.537/3.7                          ≈ 0.105
```

구간별 기울기도 3.8(0.20→0.25), 3.6(0.25→0.30)으로 거의 같아 운전 범위에서 선형으로 볼 수 있었습니다.

τ는 측정 지연을 빼고 계산했습니다. v_mps는 최근 10칸 카운트 차분(이동창)이라 실제 속도보다 창 길이의 절반, 약 5칸(0.05 s) 늦습니다.

```
t_delay ≈ N_win·dt / 2 = 10 × 0.01 / 2 = 0.05 s (5칸)
τ ≈ (63% 도달 14칸 − 지연 5칸) × 0.01 s ≈ 0.1 s
```

**결과: K = 3.7, τ = 0.1 s, u0 ≈ 0.1.** 시뮬레이션에서 가정한 K = 2보다 커서, 이득은 시뮬레이션 값의 약 1/3~1/2로 줄었습니다.

### 5.2 2차 특성방정식 피팅으로 이득 계산 (극배치)

u0를 상수 외란으로 보면 플랜트는 G(s) = K/(τs + 1)입니다. PI 제어기 C(s) = Kp + Ki/s를 붙인 폐루프 특성방정식을 2차 표준형과 같다고 놓고 계수를 비교했습니다.

```
τ·s² + (1 + K·Kp)·s + K·Ki  =  τ·( s² + 2ζω_n·s + ω_n² )

⇒  Kp = (2ζω_n·τ − 1) / K ,   Ki = ω_n²·τ / K
```

**설계 사양 선택**
- **ζ = 1**: 오버슈트 없는 임계감쇠.
- **ω_n = 8 rad/s**: 측정 지연(이동창 0.05 s + 계산 1주기 0.01 s = 0.06 s) 때문에 대역폭을 제한. ω = 10에서 위상 손실이 0.06 × 10 = 0.6 rad(약 34°)로 커지므로 8~10 사이에서 보수적으로 골랐습니다.

| 이득 (K 3.7, τ 0.1, ζ 1) | ω_n = 8 | ω_n = 10 | 채택 |
| --- | --- | --- | --- |
| Kp | 0.16 | 0.27 | **0.16** |
| Ki | 1.73 | 2.70 | **1.7** |

**계산값 검증 (예상 운전점)**: 평지 v_ref 0.3에서 정상 듀티 = 0.3/3.7 + 0.1 ≈ 0.18로 예상했고, 실차 평지 Drive에서 약 0.2가 측정되어 모델과 일치했습니다. 평지 튜닝에서 Ki를 1.0으로 낮춰도 속도 흔들림이 줄지 않아(외란 원인), 경사 같은 꾸준한 외란을 빨리 메우는 Ki 1.7을 유지했습니다.

**Hold 위치 PD도 같은 방법.** u = Kp_hold·(x_hold − x) − Kd_hold·v + u_ff를 넣으면 위치 루프 특성방정식이 같은 2차 형태가 됩니다.

```
τ·s² + (1 + K·Kd_hold)·s + K·Kp_hold = 0

⇒  Kp_hold = ω_h²·τ / K ,   Kd_hold = (2ζω_h·τ − 1) / K
```

정지 상태에서는 위치 오차가 만드는 명령 Kp_hold·|e|가 잔여 데드밴드 u0보다 작으면 차가 움직이지 않으므로, 최대 정지 오차는 |e|max ≈ u0 / Kp_hold 입니다. ω_h = 10(Kp_hold 2.7)이면 약 3.7 cm이고, 실제로 2~3 cm 밀었을 때 복원되지 않아 계산과 일치했습니다. 그래서 Kp_hold를 5로 올리고, 같은 ζ = 1을 유지하도록 ω_h와 Kd_hold를 다시 계산했습니다.

```
ω_h = √(K·Kp_hold / τ) = √(3.7 × 5 / 0.1) ≈ 13.6 rad/s
Kd_hold = (2 × 1 × 13.6 × 0.1 − 1) / 3.7 ≈ 0.46  →  0.45
```

### 5.3 경사 피드포워드: 모델값과 실측 보정

경사 감속을 상쇄하는 조건 K·u_ff/τ = g·sinθ에서 모델 기반 계수는 K_ff = τ/K = 0.027입니다. 그러나 20° 첫 시험에서 듀티가 u_max 0.6까지 올라 포화되었습니다. K 3.7은 가벼운 부하에서 잰 듀티당 속도 기울기라, 무거운 부하(등판)에서 듀티당 힘은 더 작았기 때문입니다.

```
실측 중력분 Δu(20°) ≈ 0.4   (평지 0.2 → 20° 0.6 이상)
K_ff ≈ 0.4 / (9.81 × sin20°) ≈ 0.12  →  K_ff = 0.1,  u_max 0.6 → 0.85
```

<p align="center">
  <img src="documentation/images/exp_kff_model_saturation.png" width="420" alt="모델 기반 K_ff로 20° 등판 시 듀티 포화">
  <br><sub>모델값 K_ff = 0.027로 20° 등판: 듀티가 u_max 0.6에 막히고 속도가 출렁임</sub>
</p>

---

## 6. 실차 실험 결과

### 대표 시나리오: 평지 → 20° 경사 → Hold → Stop (FF 켬, K_ff = 0.1, v_ref = 0.3 m/s)

<p align="center">
  <img src="documentation/images/result_scenario_20deg.png" width="750" alt="대표 시나리오 Speed, Slope, Duty 차트">
</p>

| 구간 | 결과 |
| --- | --- |
| 평지 Drive | 0.3 m/s 정속 |
| 20° 진입 | 0.27 m/s까지 저하 후 회복, 듀티 0.2 → 0.52 (포화 없음) |
| Hold | 진입 위치 대비 +1.7 cm에서 정지 유지 (목표 ±2 cm) |
| Stop | 21.3 cm 밀려 내려감 |
| 경사 추정 | 0.5~0.7 s에 20° 수렴, 정지 시 수준기와 0.5° 이내 |

### 칼만 추정 vs 가속도계 단독 각도

<p align="center">
  <img src="documentation/images/result_kalman_vs_accel.png" width="450" alt="Slope 차트: 초록 가속도계 단독, 빨강 칼만 추정, 흰색 실제 각도">
</p>

- 초록(가속도계 단독 asin(f_x/g)): 주행 중 가속이 섞여 −15°~40° 요동. 제어에 쓸 수 없습니다.
- 빨강(칼만 추정): 0°에서 20°로 매끄럽게 수렴합니다.
- 흰색: 수준기로 잰 실제 각도(20°)

---

## 7. 한계와 개선 방향

- 칼만 경사 추정이 진입 후 약 0.5~1초 늦어서 주행 중 피드포워드 효과가 제한적이고, 적분과 겹쳐 회복 오버슈트가 커졌습니다. FF와 적분을 분리(디커플링)하는 것이 개선안입니다.
- 등판과 정지 유지에 필요한 FF 크기가 달라서 하나의 K_ff로 둘을 함께 맞출 수 없었습니다. Drive와 Hold의 K_ff를 나누는 것이 개선안입니다.
- 평지 Hold에서 손으로 밀면 원위치로 돌아오지 못합니다. 위치 오차에 의한 명령(3 cm에 0.15)이 정지 마찰(0.15~0.20)보다 작기 때문입니다.
- 경사판이 짧아 경사 위 정속 구간이 거의 없고, 판의 휨과 이음매, 선 끌림이 결과에 영향을 줬습니다. 조건별 시행 횟수도 2회로 적습니다.

---

## 8. 저장소 구성과 실행 환경

```
SlopeSpeedControl.lvproj      LabVIEW 프로젝트
RT_main.vi                    최상위 실시간 루프 (myRIO)
PI_AW.vi                      속도 PI + 안티와인드업
Speed_Calc.vi                 엔코더 → 위치, 속도
Slope_Est.vi                  칼만필터 경사 추정
IO.vi                         myRIO 입출력
Params.ctl, Mode.ctl          Type Def
Main.vi                       myRIO 템플릿 원본 (사용하지 않음)
test/                         Plant_sim, RT_main_sim, 단위 시험 VI, 개발 중간 단계 버전
documentation/DETAILED_NOTES.md 상세 설계·실험 기록
documentation/images/         README와 상세 기록의 그림
```

- LabVIEW 2021, LabVIEW Real-Time 모듈, NI myRIO 툴킷
- 하드웨어 없이 보려면 `test/RT_main_sim.vi`를 My Computer 타깃에서 실행하고, `theta_deg`로 가상 경사를 바꿔 볼 수 있습니다.

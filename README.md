# labview_slope-estimation-control

NI myRIO 기반 경사 추정 및 외란 대응 속도 제어 프로젝트이다. 가속도계로 경사각을 추정하고, 추정한 경사를 속도 제어에 반영해 경사로에서 생기는 외란에 대응한다. 가상 입출력으로 만든 플랜트 시뮬레이션(`test/Plant_sim.vi`)을 포함하고 있어 하드웨어 없이도 제어 로직을 실행해볼 수 있다.

![프런트패널](documentation/front_panel.png)

## 동작 모드

프런트패널의 버튼으로 네 가지 모드를 전환한다.

| 모드 | 설명 |
| --- | --- |
| STOP | 정지 |
| DRIVE | 목표 속도 `v_ref`를 따라 주행한다 |
| HOLD | 현재 위치를 유지한다 (`Kp_hold`, `Kd_hold` 사용) |
| OPEN | 제어 없이 지정한 듀티 `u_open`을 직접 출력한다 |

경사 추정 결과를 피드포워드로 쓸지는 `FF_on` 스위치로 정한다.

## 파일 구성

| 파일 | 역할 |
| --- | --- |
| `SlopeSpeedControl.lvproj` | LabVIEW 프로젝트 파일. 이 파일을 열어서 시작한다 |
| `Main.vi` | 프런트패널 (모드 버튼, 그래프, 파라미터 입력) |
| `RT_main.vi` | myRIO 메인 제어 루프. `IO`, `Slope_Est`, `Speed_Calc`, `PI_AW`를 호출한다 |
| `IO.vi` | 엔코더, 모터 등 입출력 처리 |
| `Slope_Est.vi` | 경사각 추정 |
| `Speed_Calc.vi` | 속도 계산 |
| `PI_AW.vi` | PI 제어기 (이름상 안티 와인드업 포함) |
| `Mode.ctl`, `Params.ctl` | 모드와 파라미터 타입 정의 |
| `test/Plant_sim.vi` | 가상 플랜트 (시뮬레이션용) |
| `test/RT_main_sim.vi` | `Plant_sim`을 연결해 돌리는 시뮬레이션용 메인 |
| `test/Test_slope.vi`, `Test_speed.vi`, `Test_PI.vi` | 기능별 단위 테스트 |
| `test/RT_main_stage1.vi`, `RT_main_stage2_beforeE.vi` | 개발 중간 단계 버전 |
| `documentation/` | myRIO 프로젝트 템플릿 문서와 프런트패널 캡처 |

## 실행 환경

- LabVIEW 2021 (프로젝트 파일 기준)
- LabVIEW Real-Time 모듈, NI myRIO 툴킷
- 하드웨어는 NI myRIO-1900 (프로젝트의 타깃 설정 기준)

## 실행 방법

1. `SlopeSpeedControl.lvproj`를 연다.
2. 하드웨어로 실행하려면 프로젝트에 myRIO 타깃을 연결한 뒤 `RT_main.vi`를 배포하고 `Main.vi`를 실행한다. 타깃 주소는 사용자 환경마다 다르므로 `.aliases` 파일은 저장소에 포함하지 않았다.
3. 하드웨어 없이 확인하려면 `test/RT_main_sim.vi`를 실행한다. 가상 플랜트가 입출력을 대신한다.

## 프런트패널 파라미터 (캡처 시점의 값)

| 이름 | 값 | 이름 | 값 |
| --- | --- | --- | --- |
| `wheel_r_m` | 0.0285 | `Kp` | 0.16 |
| `gear_ratio` | 19.24 | `Ki` | 1.7 |
| `enc_cpr` | 12 | `u_max` | 0.85 |
| `dt_s` | 0.01 | `u_dead` | 0.13 |
| `N_win` | 10 | `K_ff` | 0.1 |
| `K_model` | 3.7 | `Kp_hold` | 5 |
| `tau_s` | 0.1 | `Kd_hold` | 0.45 |
| `alpha` | 1 | `kf_K1` / `kf_K2` | 0.09 / -0.3 |
| `v_max_mps` | 0.8 | `acc_axis` / `acc_sign` / `acc_bias_g` | 0 / 1 / 0 |

값은 기체와 모터에 맞게 튜닝한 결과이므로 다른 장비에서는 다시 조정해야 한다.

## 참고

- VI 파일은 바이너리라서 GitHub에서 내용을 볼 수 없고, 병합 충돌이 나면 수동으로 해결하기 어렵다. 한 사람이 한 파일을 수정하는 방식을 권한다.
- LabVIEW 옵션에서 컴파일된 코드를 소스 파일과 분리해두면 불필요한 변경 표시가 줄어든다.

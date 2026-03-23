# Position trajectory: limit-based minimum-jerk — User manual

This document describes **only** the position trajectory layer (minimum-jerk profile with **velocity / optional acceleration limits**). It does **not** replace the main project [README.md](README.md) or [README_ko.md](README_ko.md).

---

## English

### Purpose

For robotics-style actuators, specifying an arbitrary **move duration** is often unrealistic: it implicitly fixes peak speed, acceleration, and jerk. This firmware instead exposes **kinematic limits** (primarily **maximum angular velocity**), and the planner **chooses a feasible move time** so that the executed reference respects those limits on the nine-segment jerk profile.

Design alignment (conceptual, not a code port):

- **ODrive-style idea:** trajectory modes are driven by **limits** (e.g. velocity / acceleration caps); see [ODrive control documentation](https://docs.odriverobotics.com/v/latest/manual/control.html) and the trapezoidal reference implementation [`trapTraj.cpp`](https://github.com/odriverobotics/ODrive/blob/master/Firmware/MotorControl/trapTraj.cpp). Here the **shape** remains a **minimum-jerk-style** segmented profile (not ODrive’s trapezoid in velocity).
- **Literature:** minimum-jerk point-to-point motion is standard (e.g. Flash & Hogan–type criteria; trajectory planning texts such as Biagiotti & Melchiorri). The implementation uses a **practical discrete-time** nine-interval piecewise-constant jerk schedule (ST-derived), including a **constant-speed segment** when the displacement is large enough.

### What the trajectory is

- **Planner (ASW):** [`MotorCtrl/ASW/Src/asw_trajectory.c`](MotorCtrl/ASW/Src/asw_trajectory.c) — `AswTrajectory_ConfigureMoveFromLimits()` searches the **shortest** allowed total time **on a fixed grid**.
- **Time quantization:** total move time is always **n × 9 × (position loop period)** for integer **n ≥ 1** (see `configure_move_quanta()`). With the default **1000 Hz** medium-frequency / position task ([`POSITION_LOOP_FREQUENCY_HZ`](MotorCtrl/Config/Inc/drive_parameters.h)), **T_s = 1 ms**, so the **smallest** total duration is **9 ms** (n = 1). Larger n lengthens the move in steps of **9 ms**.
- **Execution:** unchanged runtime stepping via `AswTrajectory_MoveExecution()`; RTE still calls this from the position regulation path.

### Application interface (`g_UserCmd`)

Relevant fields in [`MotorCtrl/Services/Inc/mc_app_hooks.h`](MotorCtrl/Services/Inc/mc_app_hooks.h):

| Field | Position mode meaning |
|--------|------------------------|
| `mode` | Set to `CMD_MODE_POSITION` (2). |
| `target` | Absolute mechanical position **rad** (motor angle). |
| `pos_max_vel_rad_s` | **Required** cap on peak **\|angular velocity\|** during the move (rad/s). Must be **> 0** for predictable behavior. If you set **≤ 0**, the hook falls back to [`PID_POSITION_DEFAULT_MAX_VEL_RAD_S`](MotorCtrl/Config/Inc/drive_parameters.h) (~85% of `MAX_APPLICATION_SPEED_RPM` converted to rad/s). |
| `pos_max_accel_rad_s2` | Optional cap on peak **\|angular acceleration\|** (rad/s²). If **≤ 0**, acceleration is **not** limited by the planner (only velocity). |
| `duration` | **Not used** for position moves (still used for **speed/torque ramps** in **milliseconds**). |
| `apply_cmd` | Pulse **1** to apply the new target while in **RUN**, same as before. |

Status:

- `pos_ctrl_ready == 1` when alignment is done and the position controller accepts a new command (`TC_READY_FOR_COMMAND` or `TC_TARGET_POSITION_REACHED`).
- During a move, status is **not** “ready” until the trajectory finishes.

### Motor control API

- **Limit-based (preferred for new code):** `MCI_ExecPositionCommandEx(handle, final_position_rad, v_max_rad_s, a_max_rad_s2)` — declared in [`mc_interface.h`](MotorCtrl/CDD/Inc/mc_interface.h), calls `TC_MoveCommandLimits()` → `AswTrajectory_ConfigureMoveFromLimits()`.
- **Legacy time-based:** `MCI_ExecPositionCommand(handle, final_position_rad, duration_s)` — if `duration > 0`, uses `TC_MoveCommand()` / `AswTrajectory_ConfigureMove()`; if `duration == 0`, **follow** mode (`TC_FollowCommand()`).
- **Encoder Z alignment** still uses a **fixed-duration** internal move (`Z_ALIGNMENT_DURATION` in [`trajectory_ctrl.h`](MotorCtrl/RTE/Inc/trajectory_ctrl.h)); that path is separate from user `g_UserCmd` position limits.

### Planner behavior and failure

- The planner increases the (quantized) total time until sampled peak **\|ω\|** (and, if enabled, **\|α\|**) stay under the limits, up to an upper bound of roughly **120 s** total move time (`ASW_TRAJ_T_MAX_S` in `asw_trajectory.c`).
- If **no** feasible time is found within that bound, `AswTrajectory_ConfigureMoveFromLimits()` returns **false**; the move is **not** started. Downstream code should treat that as “command rejected” (e.g. relax limits or reduce step size).

### Debugging / host verification

- Peak **\|ω\|** and **\|α\|** for a given profile can be recomputed with `AswTrajectory_ComputePeakMagnitudes()` (same step logic as the firmware integrator).
- A small **host** test: [`MotorCtrl/ASW/Test/test_asw_trajectory_peaks.c`](MotorCtrl/ASW/Test/test_asw_trajectory_peaks.c) — build instructions in [`MotorCtrl/ASW/Test/README.txt`](MotorCtrl/ASW/Test/README.txt).

### Related source files (quick index)

| Area | Files |
|------|--------|
| User command | `MotorCtrl/Services/Src/mc_app_hooks.c`, `mc_app_hooks.h` |
| MCI | `MotorCtrl/CDD/Src/mc_interface.c`, `mc_interface.h` |
| Trajectory glue | `MotorCtrl/RTE/Src/trajectory_ctrl.c`, `trajectory_ctrl.h` |
| Math / planning | `MotorCtrl/ASW/Src/asw_trajectory.c`, `asw_trajectory.h` |
| Default \(v_\mathrm{max}\) | `MotorCtrl/Config/Inc/drive_parameters.h` — `PID_POSITION_DEFAULT_MAX_VEL_RAD_S` |
| Demo | `MotorCtrl/Services/Src/demo_actuator_m1.c` (uses `pos_max_vel` from `DEMO_POS_TRAJ_REF_RPM` scaling) |

---

## 한국어 (Korean)

### 목적

로봇 관절/액추에이터에서는 **이동 시간(duration)** 을 사용자가 임의로 주는 방식이 현실적이지 않은 경우가 많습니다. 시간이 정해지면 그에 맞춰 **최대 속도·가속도·저크**가 암묵적으로 결정되기 때문입니다. 본 펌웨어는 **운동학적 한계(주로 최대 각속도)** 를 명시하고, 플래너가 **실행 가능한 이동 시간**을 자동으로 선택하여, 9구간 저크 궤적 상에서 그 한계를 넘지 않도록 합니다.

참고(개념 정렬, 코드 이식 아님):

- **ODrive:** 궤적은 **한계값 기반**(속도/가속도 상한 등)으로 다루는 것이 일반적입니다. [ODrive 제어 문서](https://docs.odriverobotics.com/v/latest/manual/control.html), 참고 구현 [`trapTraj.cpp`](https://github.com/odriverobotics/ODrive/blob/master/Firmware/MotorControl/trapTraj.cpp). 여기서는 **속도 형태가 사다리꼴(trap)** 이 아니라 **최소 저크에 가까운 구간형 프로파일**을 유지합니다.
- **문헌:** 최소 저크 점대점 궤적은 고전적 주제입니다(Flash & Hogan 계열, Biagiotti & Melchiorri 등). 구현은 ST 계열 **9구간 분할 일정 저크** 근사이며, 이동이 길면 **등속 구간**이 생깁니다.

### 궤적이 무엇인지

- **플래너(ASW):** [`MotorCtrl/ASW/Src/asw_trajectory.c`](MotorCtrl/ASW/Src/asw_trajectory.c)의 `AswTrajectory_ConfigureMoveFromLimits()`가 **고정 격자** 위에서 허용되는 **가장 짧은** 총 시간을 탐색합니다.
- **시간 양자화:** 총 이동 시간은 **n × 9 × (위치 루프 주기)** (정수 **n ≥ 1**, `configure_move_quanta()` 참고)입니다. 기본 **1000 Hz**([`POSITION_LOOP_FREQUENCY_HZ`](MotorCtrl/Config/Inc/drive_parameters.h))이면 **T_s = 1 ms**, **가장 짧은** 총 시간은 **9 ms**(n = 1)이며, n이 1 늘어날 때마다 **9 ms**씩 길어집니다.
- **실행:** 런타임은 기존과 같이 `AswTrajectory_MoveExecution()`으로 적분·구간 전환을 수행합니다.

### 애플리케이션 인터페이스 (`g_UserCmd`)

[`MotorCtrl/Services/Inc/mc_app_hooks.h`](MotorCtrl/Services/Inc/mc_app_hooks.h)에서 위치 모드와 관련된 필드:

| 필드 | 위치 모드 의미 |
|------|----------------|
| `mode` | `CMD_MODE_POSITION` (2) 로 설정. |
| `target` | 절대 기계각 **rad**(모터 측 각도). |
| `pos_max_vel_rad_s` | 이동 중 **\|각속도\|** 피크 상한 **(rad/s)**. **0보다 큰 값**을 권장. **0 이하**이면 [`PID_POSITION_DEFAULT_MAX_VEL_RAD_S`](MotorCtrl/Config/Inc/drive_parameters.h)(`MAX_APPLICATION_SPEED_RPM`의 약 85%를 rad/s로 변환)로 대체. |
| `pos_max_accel_rad_s2` | 선택적 **\|각가속도\|** 피크 상한 **(rad/s²)**. **0 이하**이면 플래너는 가속도를 제한하지 않고 **속도만** 제한. |
| `duration` | 위치 이동에는 **사용하지 않음**(속도/토크 램프는 여전히 **밀리초**). |
| `apply_cmd` | **RUN** 중 새 목표 적용 시 **1** 펄스(기존과 동일). |

상태:

- `pos_ctrl_ready == 1`: 정렬 완료 후 새 명령 수신 가능(`TC_READY_FOR_COMMAND` 또는 `TC_TARGET_POSITION_REACHED`).
- 이동 중에는 궤적이 끝날 때까지 **ready**가 아님.

### 모터 제어 API

- **한계 기반(신규 권장):** `MCI_ExecPositionCommandEx(핸들, 최종위치_rad, v_max_rad_s, a_max_rad_s2)` — [`mc_interface.h`](MotorCtrl/CDD/Inc/mc_interface.h), 내부에서 `TC_MoveCommandLimits()` → `AswTrajectory_ConfigureMoveFromLimits()`.
- **레거시 시간 기반:** `MCI_ExecPositionCommand(핸들, 최종위치_rad, duration_s)` — `duration > 0`이면 `TC_MoveCommand()` / `AswTrajectory_ConfigureMove()`, `duration == 0`이면 **팔로우** 모드 `TC_FollowCommand()`.
- **엔코더 Z 정렬**은 사용자 `g_UserCmd`와 별도로 **고정 시간** 내부 이동을 사용합니다(`trajectory_ctrl.h`의 `Z_ALIGNMENT_DURATION`).

### 플래너 동작 및 실패 시

- 플래너는 샘플링된 피크 **\|ω\|** (및 옵션 **\|α\|**)가 한계 이하가 될 때까지 (양자화된) 총 시간을 늘립니다. 상한은 약 **120 s**(`asw_trajectory.c`의 `ASW_TRAJ_T_MAX_S`).
- 그 안에서도 불가능하면 `AswTrajectory_ConfigureMoveFromLimits()`는 **false**를 반환하고 **이동은 시작되지 않습니다**. 상한 완화·변위 축소·한계 완화 등으로 대응해야 합니다.

### 디버그 / 호스트 검증

- `AswTrajectory_ComputePeakMagnitudes()`로 프로파일에 대한 피크 **\|ω\|**, **\|α\|** 재계산 가능(펌웨어 적분과 동일한 스텝 규칙).
- 호스트 테스트: [`MotorCtrl/ASW/Test/test_asw_trajectory_peaks.c`](MotorCtrl/ASW/Test/test_asw_trajectory_peaks.c), 빌드 방법 [`MotorCtrl/ASW/Test/README.txt`](MotorCtrl/ASW/Test/README.txt).

### 관련 소스 색인

| 구역 | 파일 |
|------|------|
| 사용자 명령 | `MotorCtrl/Services/Src/mc_app_hooks.c`, `mc_app_hooks.h` |
| MCI | `MotorCtrl/CDD/Src/mc_interface.c`, `mc_interface.h` |
| 궤적 연결 | `MotorCtrl/RTE/Src/trajectory_ctrl.c`, `trajectory_ctrl.h` |
| 수학/플랜 | `MotorCtrl/ASW/Src/asw_trajectory.c`, `asw_trajectory.h` |
| 기본 \(v_\mathrm{max}\) | `MotorCtrl/Config/Inc/drive_parameters.h` — `PID_POSITION_DEFAULT_MAX_VEL_RAD_S` |
| 데모 | `MotorCtrl/Services/Src/demo_actuator_m1.c` (`DEMO_POS_TRAJ_REF_RPM` 기반 `pos_max_vel`) |

---

*End of document.*

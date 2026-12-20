# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

6-DOF robot arm driven by 6 NEMA17 motors through TB6600 drivers and an ESP32 (ESP32-DEVKITC-32U, Arduino framework). Each joint has its own gearbox. The firmware is controlled by inverse kinematics (IK): the user gives a tool-point position (mm) and an approach direction, the firmware solves the six joint angles and moves all joints in sync. Forward kinematics (FK, DH modified) is used to report the pose and to check the IK result. There are no encoders or limit switches: position is open-loop, counted in steps.

## Repository layout

Git repository, branch `Forward_Kinematic`, main branch `main`. The PlatformIO project is in `Test/` (single env `esp32dev`, `monitor_speed = 921600`, must equal `SERIAL_BAUD` in `config.h`, no `lib_deps`).

- `Test/src/config.h`: pins, gearbox ratio, direction, joint limits per joint (`JOINTS[]`), global step timing.
- `Test/src/kinematics.h/.cpp`: link lengths (`DH_L0..DH_L3`, `DH_D0`), DH table, `forwardKinematics()` (FK) and `inverseKinematics()` (IK, closed form).
- `Test/src/motor.h/.cpp`: ENA lock, absolute position in steps (`long`), synchronized move (DDA), jog.
- `Test/src/main.cpp`: serial command parser and output.
- `Test/old_src/`: previous test code (motor1/motor2), not built. Do not edit.
- `DH.pdf`: source of the DH table and the simplified FK equations. Its link lengths are outdated (see below).
- `GiaoDien_FK_IK.html`: web serial UI (Chrome/Edge) for both FK and IK. FK panel: enter 6 joint angles, see the tool pose live, send `J`. Speed box `fkPct` (1-100 %, default 100 = the speed of `J`): at 100 % the page sends `J`; below that `sendFkMove` sends one `JV` line (peak speed and ramps), or `TB` / `TP` / `TR` when the firmware is too old to have `JV`. It applies to the FK panel moves (including "Về góc 0") and to "Chạy tới" and the sequence run of the saved points, not to IK, `M` or the trajectory. IK panel: enter X, Y, Z (mm) and Roll/Pitch/Yaw (deg, R = Rz(Yaw)·Ry(Pitch)·Rx(Roll)). It lists all solutions (up to 8, from `solveAllFromR`) and updates as you type; only solutions with every joint inside `JOINTS` are selectable, and the chosen one is sent as `J` (absolute angles), not `IK`. 3D preview (`state.preview`, functions `pv*`): moving an FK slider shows the target pose on the 3D model, ticking an IK solution plays the move from `state.cur` to the target (linear in joint space, all joints arrive together, duration from `moveMs`, same as the firmware DDA). Previewing never sends anything; only `pvSend()` sends the previewed angles as `J`. Any `Goc khop (do):` line from the firmware clears the preview, because the start pose has changed. Its JS math (between the `MATH:BEGIN` / `MATH:END` markers) must stay identical to `kinematics.cpp`: `inverseKinematics` mirrors the firmware (approach vector, roll from the current pose), while `solveAllFromR` / `listSolutions` use the full R from RPY and are a JS-only addition. Saved points ("Điểm đã lưu", functions `sv*`, stored in `localStorage` key `canhtay.points.v1`): the array order is the run order, changed with the ▲/▼ buttons or the order number. `pvSetSeq` previews the whole sequence (`src: 'SEQ'`, from `state.cur` through every point); "Chạy thử trên mô hình" plays it when no FK/IK preview is active, and saving a point selects it. `svRunAll` (after a confirm) sends the points one by one through `sendFkMove`, so the arm stops at each point; limits of all points are checked first, and any error or the emergency stop (`state.seqStop`) ends the sequence. Clicking a saved point opens the edit window (`#svEdit`, functions `ed*`): tool pose X/Y/Z/Roll/Pitch/Yaw and joint angles stay in sync (pose edits go through `listSolutions` and take the solution closest to the old angles), plus optional per-point fields `speed` (%, multiplied by `fkPct`), `acc` and `dec` (seconds to reach / leave the set speed, they set the peak acceleration = speed / time; the S-curve then adds the 0.25 s jerk rise, and short moves peak lower). Missing fields mean 100 / 0 / 0. They apply to the move that arrives at the point. The edit preview (`src: 'EDIT'`) therefore starts from the previous saved point (from `state.cur` for the first one) and cannot be sent. `mvPlan` / `mvAt` / `mvTime` (S-curve in lead-joint pulses: `sRamp` / `sRampPos` / `sRampTime`, the same formulas as `makeRamp` / `rampTime` / `planProfile` in `motor.cpp`; change both together) drive both the 3D preview and `sendFkMove(to, mv)`, which sends `J` only at 100 % with no ramps and otherwise one `JV` line (`moveLine`); with old firmware it sends `TB` / `TP` x up to 25 / `TR` from `mvSamples`. `mvPlan` never ramps faster than `FW_ACCEL_PPS2` or the firmware's per-joint caps (`FW_CAP`), also when acc / dec are 0, because the firmware clamps to the same values. The `JV` line carries the set speed `vSet` (before short moves lower the peak) and the peak accelerations `aA` / `aD`, and the firmware recomputes the same profile. After connecting, the page sends `INFO` (`syncFirmware` / `applyFirmware`) and takes `STEP_MS`, `FW_ACCEL_PPS2`, `FW_JERK_PPS3` (`giat`; missing = old firmware = trapezoid), `FW_CAP` (`v<i>` / `a<i>`) and the `TP` window from the firmware; the values in the page are only the defaults before connecting. Screen switching, scaling and the emergency stop live in the classic script, not in the three.js module, because the module does not run at all without internet. Per-joint limits (`jtLim`, `jt*` functions, key `canhtay.joints.v1`): click a joint name in the FK table to set its max speed (deg/s, default = the speed of `J`), acceleration and deceleration (deg/s², 0 = none). `mvPlan` applies them to every move (FK, IK, saved points, the edit window, previews), so preview and robot agree. `sendFkMove` uses `J` only at 100 %, no ramps and all joints at default. IK sends now go through `sendFkMove` at 100 % (the speed box does not apply to IK). "Về HOME (cảm biến)" (`btnHomeHall`, in "Điều khiển chung") sends `HOME d1 .. d5` after a confirm (search direction per joint from the five +/− selects in `#hdRow`, inside the small window `#hdPop` opened by the gear button `btnHdGear` at the top right of "Điều khiển chung" (functions `hd*`; closes with Đóng, Esc or a click outside; "Mặc định" restores `HOME_DIR_DEFAULT`), stored in `localStorage` key `canhtay.homedir.v1`, default `HOME_DIR_DEFAULT` = `HOME_DIR` in `config.h`; the user changes them to avoid obstacles), waits up to `HOME_TIMEOUT_MS` (5 min), and shows the firmware's `HOME ...` progress lines in `#lkMsg`; the emergency stop sends `S` as usual. It is not the "Về góc 0" button (`btnHome`), which sends J to all zeros. Section 3b (position-error compensation): pick a joint and press -5, +5, -10, +10, or a custom step (default 2). Each press sends `M<n> <deg>` (relative jog, already in the firmware); the limit is checked in the page first when the angle is known. Section 3c (gamepad): the page reads the gamepad with the standard mapping (axes 0-3, RB = deadman, LT/RT, D-pad). It sends `JG` once and then `V` about every 50 ms, deadzone 0.15, base 30 deg/s times the speed % (capped per joint). Stop sends `X` after the page has stopped sending `V` (the firmware ramps down, then exits); the emergency stop still sends `S`. Other commands are refused while jog mode is on. Chrome only sees the gamepad after a button press. The page also shows the sampled workspace (40 000 points within the joint limits). Trajectory panel (section 5, from 1.pdf 3.3.1): A-B-A, A-B-C-A (quintic on X, Y, Z, R, P, Y) and a horizontal circle (cubic on the sweep angle); plus Line (A-B, one way), Pline (open, 3-6 points), quadrilateral (A-B-C-D-A), regular hexagon (centre O + side R, horizontal) and Pick and Place (above A, A, above A, above B, B, above B, back; lift height and dwell are inputs; there is no gripper command). `TJ_TYPES` describes every type; the new ones use v = a = 0 (stop at each vertex) and keep their own points in `TJ_OWN`. Open types ignore the lap count. `tjConfig` rejects more than `TJ_FW_MAX` = 300 points (`TRAJ_MAX` in `main.cpp`), and changing the type lowers the sample count to fit. `planTrajectory` solves IK at every sample, keeps one continuous branch (max 30 deg per joint per sample), and `runTraj` sends `TB n`, then the `TP` lines through `runStream` (at most `fw.window` lines unanswered: 16 as reported by `INFO`, 2 for old firmware whose RX buffer is 256 bytes), then the move to the first point, then `TR`. The arm does not stop between samples and cannot go faster than `STEP_HALF_PERIOD_US` allows. "Quỹ đạo mẫu" (`sg*` functions, shape templates in `SG_SHAPES`) proposes 10 samples for the selected trajectory type; each one must pass `planTrajectory` with the entered settings, tool height >= `SG_ZMIN` (100 mm) and radius >= `SG_RMIN` (150 mm) along the whole path. Choosing one only fills the table (and the circle radius). The search blocks the page for up to 4 s, so `sgRefuse` forbids it while the robot moves (the emergency stop must stay responsive). `STEP_MS` and `PULSE_PER_DEG` in the page must match `config.h`. While a trajectory runs, `exec()` blocks all other commands. Test it in headless Edge (extract the math block and check the Verification cases); there is no Node.js on this machine.
- `Sơ đồ chân esp32.jpg`: pinout of the board. Use it when choosing pins.

`.vscode/c_cpp_properties.json` is generated by PlatformIO; do not edit it by hand.

## Commands

`pio` is not on PATH. Call it by its full path from `Test/`:

```powershell
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"
& $pio run                      # build
& $pio run -t upload            # flash
& $pio device monitor           # serial monitor (921600)
```

There are no unit tests (`Test/test/` holds only the PlatformIO README) and no linter. There is no host C++ compiler on this machine, so C++ can only be built with PlatformIO. Verify kinematics changes with a Python mirror of the C++ code in the scratchpad (not in the repo), using the round-trip test in "Verification".

## Hardware constants

- Motor: NEMA17, 200 full steps/rev (1.8 deg).
- Microstep (per joint, `microstep` in `JOINTS[]`, `micro` in the page, default 4): 4 on joints 1, 2, 4, 5, 6; 8 on joint 3. Each must match the DIP switches of its TB6600.
- ENA is shared. `LOW` = enabled / holding torque (`LOCK`). `HIGH` = free (`UNLOCK`). Keep this convention; it was tested on hardware.
- `STEP_HALF_PERIOD_US = 250` (0.5 ms per pulse, so the fastest joint runs at about 2 kHz) and `MOVE_ACCEL_PPS2 = 2000` (peak acceleration of the lead joint, pulses/s²). The user tuned and tested both on the arm with the old trapezoid. Repeat the repeatability test after changing them.
- `MOVE_JERK_PPS3 = 8000` (S-curve jerk, pulses/s³): the acceleration rises from 0 to its peak in `MOVE_ACCEL_PPS2 / MOVE_JERK_PPS3` = 0.25 s. When a lower acceleration applies (JV, per-joint caps), the jerk drops by the same ratio, so this rise time stays fixed. 0 = trapezoid. Used by `J` / `JV` / `M` / `IK` / `PP`, the jog mode and HOME; not by `TR` (the page already shapes the trajectory).
- Per-joint caps `vMaxDps` / `aMaxDps2` in `JOINTS[]` (deg/s, deg/s², integers, 0 = none): every move converts them to lead-joint units (times maxD / absD) and takes the minimum. Joint 3 is set to 25 / 25 (half the global rate at 40 pulses/deg), chosen for stability because J3 dropped under gravity when the forearm was horizontal. That drop was a holding-torque problem (TB6600 at 1.0 A), which these caps do not fix.
- `SERIAL_RX_BYTES = 2048`, `TP_WINDOW = 16` (reported by `INFO`). Keep `TP_WINDOW` x 65 bytes well below the buffer: an overflow drops characters silently.

Pins (`config.h`):

| Joint | PUL | DIR | Gear ratio (motor : joint) | Pulses per joint degree |
|---|---|---|---|---|
| 1 | 25 | 26 | 1:8    | 17.78 |
| 2 | 27 | 14 | 1:42   | 93.33 |
| 3 | 32 | 33 | 1:9 (microstep 8) | 40.00 |
| 4 | 4  | 16 | 1:8    | 17.78 |
| 5 | 17 | 18 | 1:5.78 | 12.84 |
| 6 | 19 | 21 | 1:1 | 2.22 |

ENA = GPIO 22 (shared). Pulses per degree = 200 x microstep x ratio / 360. Store it as a double. Do not round J5 to an integer.

Avoid GPIO 6-11 (flash), 34-39 (input-only), 0/2/12/15 (strapping), 1/3 (UART0). Confirm with the user before changing pins.

Exception (confirmed by the user): Hall sensors (KY-003) for HOME use GPIO 15 (J1), 2 (J2), 0 (J3), 5 (J4), 23 (J5). J1-J3 are strapping pins, kept on purpose: the magnet must not sit at a sensor during power-up or reset. Joint 6 has no home sensor, so its home is open-loop (set by `Z`).

## Joint limits (assumption)

Limits in `config.h` are applied to the commanded joint angle q (degrees). DH.pdf labels them as theta_i, but theta_2 = q_2 + 90 deg in the DH table, so the two are not the same. The values are:

| Joint | Min (deg) | Max (deg) |
|---|---|---|
| 1 | -170 | 170 |
| 2 | -90 | 60 |
| 3 | -80 | 225 |
| 4 | -180 | 180 |
| 5 | -135 | 135 |
| 6 | -360 | 360 |

Home (all q = 0) is inside every range. If the user confirms that the limits refer to theta_i, change the joint 2 limits. IK depends on these limits: a pose whose only solutions fall outside them is rejected.

## Kinematics

### DH table

Modified DH (Craig), table from DH.pdf, all lengths in mm:

| Row i | a(i-1) | alpha(i-1) (deg) | d_i | theta_i |
|---|---|---|---|---|
| 1 | 0 | 0 | L0 | q1 |
| 2 | 0 | 90 | 0 | q2 + 90 |
| 3 | L1 | 0 | -D0 | q3 |
| 4 | 0 | 90 | L2 | q4 |
| 5 | 0 | -90 | 0 | q5 |
| 6 | 0 | 90 | 0 | q6 |

Tool point: `P = p6 + L3 * z6` (frame 6 origin plus L3 along z6). z6 is the approach direction.

Measured values (use these, not the numbers in DH.pdf):

- L0 = 163.07, L1 = 305.58, L2 = 249.32, L3 = 74.7, D0 = 14 (mm)

DH.pdf uses L0 = 162, L1 = 280, L2 = 248, L3 = 71, D0 = 14. Those values are outdated.

At q = 0 the tool point is (X, Y, Z) = (L2 + L3, D0, L0 + L1) = (324.02, 14, 468.65) mm, and z6 = (1, 0, 0).

Frames 4, 5 and 6 share one origin, so the joints 4-6 form a spherical wrist centred on that origin (the wrist center W).

### Forward kinematics (firmware)

`forwardKinematics()` multiplies the six DH matrices directly. Do not use the simplified closed form from the PDF in firmware. In the PDF's simplified formulas, s2 and c2 are sin(q2) and cos(q2) of the raw angle, with no offset. That is the convention the IK uses too.

### Inverse kinematics (firmware)

`inverseKinematics(pos, approach, qCur, qOut)` is closed form. It takes the tool position P (mm) and the approach vector a = z6 (normalized inside). Steps:

1. Wrist center: `W = P - L3 * a`. Since joints 4-6 do not move the wrist center, W depends only on q1, q2, q3.
2. q1 (2 branches). With `r = L2*c23 - L1*s2` and `h = Wz - L0`: `Wx = r*c1 - D0*s1`, `Wy = r*s1 + D0*c1`, so `r = +-sqrt(Wx^2 + Wy^2 - D0^2)` and `q1 = atan2(Wy, Wx) - atan2(D0, r)`. This needs `Wx^2 + Wy^2 >= D0^2`.
3. q2, q3 (2 branches): a planar 2-link problem on (r, h) with `phi1 = q2 + 90` and `phi2 = q2 + q3`. Let `D = (r^2 + h^2 - L1^2 - L2^2) / (2 L1 L2)`, which needs `|D| <= 1`. Then `delta = q3 - 90 = +-acos(D)`, `phi1 = atan2(h, r) - atan2(L2 sin delta, L1 + L2 cos delta)`, `q2 = phi1 - 90`, `q3 = delta + 90`.
4. Wrist (2 branches): the modified DH gives `R36 = Rx(90) Rz(q4) Ry(q5) Rz(q6)`. Let `M = Rx(-90) * R03^T * R06 = Rz(q4) Ry(q5) Rz(q6)` (ZYZ Euler). With `s5 = +-sqrt(M13^2 + M23^2)` and `sg = sign(s5)`: `q5 = atan2(s5, M33)`, `q4 = atan2(sg*M23, sg*M13)`, `q6 = atan2(sg*M32, -sg*M31)`.
   Singularity: if `|s5| < 1e-6` (q5 = 0, the home pose), only q4 + q6 is determined. Use q5 = 0 (only if M33 > 0), keep q4 at the current value, and set `q6 = atan2(M21, M11) - q4`.
5. Roll about the approach axis: `R06 = [x6 y6 a]`. `x6` is the current x6 (column 1 of FK(qCur)) with its component along `a` removed and normalized. If that column is nearly parallel to `a` (`|x6_cur . a| > 0.99`), column 2 is used. `y6 = a x x6`. The firmware takes no roll input. Because the roll is inherited from the current pose, IK(FK(q)) returns q with no motion, and q6 changes continuously as the approach changes.
6. Up to 8 candidates. For each joint, take the copy of the angle (plus or minus 360) that lies inside its limit and is closest to the current angle. Drop candidates where any joint has no copy in range. Choose the candidate with the smallest `sum |q_new - q_cur|` (degrees).
7. Check: FK of the chosen q must match P within 0.05 mm, otherwise the command is rejected.

Default approach when the command gives none: `(0, 0, -1)` (tool pointing down).

Errors, with the reason returned by `IkResult`: bad approach (zero vector), point inside the dead zone `Wx^2+Wy^2 < D0^2`, out of reach (`|D| > 1`), no solution inside the joint limits, and FK check failed.

### Verification

Use a Python mirror of `kinematics.cpp` in the scratchpad (not in the repo). Test these, with the thresholds that were met when the code was written:

- Random q within limits, then `IK(FK(q).P, FK(q).z6, qcur = q)`: it must return q itself (every joint within 1e-4 deg, no motion). Position error below 1e-5 mm, z6 and full R errors below 1e-6. This is the main test.
- Same with a different current angle `qcur`: position error below 1e-5 mm and z6 below 1e-6 (the pose is reached, possibly by another branch).
- Home (q = 0) with approach (1,0,0) from the home pose: IK must return all zeros (no motion). Home with the default approach (0,0,-1) must reach the same tool point.
- q5 = 0 with q4 + q6 != 0, with `qcur = q`: IK must return q.
- Points with `Wx^2+Wy^2 < D0^2` and points out of reach must return the matching error.

Repeat this after any change to the kinematics.

## Serial protocol (921600 baud, one command per line)

The page tries 921600 and 115200 (`BAUDS`, `probeFirmware`) and remembers the last one, so going back to 115200 only needs `SERIAL_BAUD` and `monitor_speed`. A line may end with `*HH`, the CRC-8 (polynomial 0x07) of the text before `*`: the page always adds it (`wire`), typing by hand does not need it. A wrong code rejects the line and the trajectory being loaded. `S` and `V` are sent without it. The button "Kiểm tra đường truyền" (`linkTest`) loads 10 x 300 points at the current pose without `TR`, so the arm does not move.

Commands are case-insensitive. The firmware responds with Vietnamese text without diacritics. Every command ends with the line `Nhap lenh tiep theo:`.

| Command | Action |
|---|---|
| `IK x y z [ax ay az]` | Solve IK for the tool point (mm) with approach z6 = (ax, ay, az) (default 0 0 -1), then move all joints to the solution. Prints the target angles, then the pose after the move. Rejected with `Huy lenh IK: ...` if there is no solution. |
| `J q1 q2 q3 q4 q5 q6` | Move all 6 joints to absolute angles (deg). Rejected if any value is out of limits. Prints the pose after the move. |
| `JV v acc dec q1 .. q6` | Like `J`, with the peak speed (pulses/s) and the peak acceleration / deceleration (pulses/s²) of the lead joint's S-curve. Values above the `config.h` limits (or 0 for the ramps) are clamped to them, and so are the per-joint caps. |
| `INFO` | Print `INFO: cua_so=16 jv=1 nua_chu_ky_us=250 gia_toc=2000 giat=8000 ck=1 baud=921600 v1=0 a1=0 ... v3=25 a3=25 ...` (`giat` = jerk, `v<i>` / `a<i>` = per-joint caps). Integers only: the web UI parses `name=digits`. No motion. |
| `PA` / `PB` `[x y z [ax ay az]]` | Store the pick / place point (IK; no arguments = current pose) and the point above it. No motion. Lost at reset. |
| `PH mm` | Lift height above A and B (10-300, default 50). No motion. |
| `PP [dwell_ms]` | Run above A, A, dwell, above A, above B, B, dwell, above B (default dwell 300 ms). There is no gripper or sensor. |
| `M<1-6> <deg>` | Jog one joint by a signed angle (deg), e.g. `M3 15`, `M5 -10`. |
| `P` | Print joint angles, tool position X/Y/Z (mm), and rotation matrix R. No motion. |
| `Z` | Set current position as q = 0 for all joints. No motion. |
| `HOME [d1 .. d5]` | Home joints 1-5 one by one with the Hall sensors (HALL_PIN). `d` = search direction per joint (1 or -1, all five or none); none = `HOME_DIR` in `config.h`. Per joint: leave the magnet zone if inside (against `HOME_DIR`), move along `HOME_DIR` to the zone entry, keep going to the zone exit, go back to the centre (entry + exit) / 2 and set q = 0 there. Each phase has a step limit: `HOME_ZONE_MAX_DEG` for leaving / crossing the zone, the full joint range (qMax - qMin) for the search; qMin/qMax are not checked during HOME. Joint 6 has no sensor and does not move. Needs the drivers locked. Errors: `Huy lenh HOME: ...`. |
| `L` / `U` | Lock / unlock all 6 drivers (shared ENA). |
| `TB n` / `TP q1 .. q6 dt` / `TR` | Trajectory, sent as one batch: `TB n` starts receiving n points, each `TP` adds one point (`dt` = ms since the previous point, checked against joint limits), `TR` runs all points back to back with no stop between them. Needs the drivers locked. |
| `S` | Emergency stop. Stops a running `J` / `M` / `IK` / `TR` right after the current pulse (the serial input is polled inside the move; other input received during a move is discarded). Drivers stay locked and the position follows the pulses sent. Replies `Huy lenh: DUNG KHAN CAP ...` for `J` / `M` / `IK`, `Da dung sau k/n diem` for `TR`. |
| `JG` | Enter jog mode (velocity control, needs the drivers locked). Prints `Che do tay cam: san sang` and then nothing per command. Lines starting with `V` are the only ones used; other lines are ignored. Prints `Goc khop (do): ...` every 0.5 s. Each joint follows the requested speed with S-curve acceleration (peak `MOVE_ACCEL_PPS2` or the joint's cap, rise time as above), and slows down early enough to stop at qMin / qMax. Pulses come from a phase accumulator. `X` ramps every joint down to 0 and then exits (the page's "Dừng" button sends `X`); `S` exits at once (emergency). Both then print the pose and the prompt. Rejected with `Hay khoa driver truoc khi quay!` if unlocked. |
| `V v1 .. v6` | Only inside jog mode: joint speeds (deg/s, signed). The page sends this about every 50 ms. No reply. If no `V` arrives for 300 ms, all speeds ramp down to 0 but jog mode stays on. A joint at qMin/qMax stops at the limit without an error. Outside jog mode, `V` lines are ignored silently (no prompt). The firmware cap is 2000 steps/s (and the per-joint caps); the page still limits itself to 1000 steps/s (`JG_MAX_PPS`, J2 about 10.7 deg/s) and to `FW_CAP`, because old firmware had no ramp in jog mode. |

Numbers are checked strictly: a token that is not a finite number, or an extra number, rejects the command (it used to be read as 0).

Motion requires the drivers to be locked. `Z` must be used after the arm is moved by hand, because the firmware has no feedback.

The web UI (`GiaoDien_FK_IK.html`) parses these lines and stops a run when it sees one of: `Huy lenh`, `ngoai gioi han`, `Hay khoa`, `khong hop le`, `Can dung 6`. Every new error message must contain one of these phrases, and every status line the UI relies on must keep its exact text: `Goc khop (do): q1=... q6=...` (joint angles), `>>> LOCK` and `>>> UNLOCK`, and `Nhap lenh tiep theo` (end of command).

Motion model: `target = round(q * pulsesPerDeg)` in steps (computed from absolute angle, so no drift). All joints run in a DDA loop so they arrive together. Each loop period belongs to the lead joint; every other joint fires its pulse at its proportional time inside the period (`ddaPeriod` in `motor.cpp`, used by `J` / `JV` / `M` / `IK` / `PP` / `TR`), so its pulses are evenly spaced instead of jumping between one and two periods. The pulse times inside a period are computed with integer math (no `double` in the loop, because the ESP32 FPU is single precision). Every period starts at an absolute `micros()` time taken from the profile, so rounding does not add up. `ddaPeriod` returns once its pulses are done, and the caller computes the next period start while it waits. For `J` / `JV` / `M` / `IK` / `PP`, `planProfile` finds the highest peak speed whose S-curve up and down ramps fit in the move. The lead joint's pulse s fires when the profile reaches s + 0.5 pulses (`profileTime`, closed form per phase plus a 4-step Newton in phase 3). `TR` runs each segment at constant speed with the same absolute timing. HOME ramps from the slow speed up to the fast one while searching, then back down while crossing the magnet zone (edges are counted in pulses, so speed does not change them). The DDA loop is blocking: during a move only `S` is acted on, checked once per lead period (the first period of an S-curve move lasts about 30 ms).

## Conventions

- Comments in C++ are in Vietnamese without diacritics, matching the existing code.
- Serial text is in Vietnamese without diacritics.
- The existing commands `J`, `M`, `P`, `Z`, `L`, `U` keep their names and output, because the web UI depends on them. New commands are added, not renamed.
- Do not add features beyond what was asked. Ask before changing pins or ENA logic.
- Do not commit unless the user asks.

## Status

- The firmware builds with PlatformIO (ESP32 dev), including the IK command. The IK math has been checked with the Python mirror (see Verification), not on the arm.
- `J` / `PP` with the ramp (250 us, 2000 pulses/s²) were tested on the arm by the user, with a low repeatability error. `JV`, `INFO`, the larger RX buffer and the strict number parsing were only built and checked against a simulated ESP32, not on the arm. Before trusting motion, test one joint at a time with a small angle (e.g. `M6 10`) and check the direction, then adjust `dirPositiveLevel` in `config.h` if needed.
- After the single-joint tests: send `P` to read the pose, then `IK 324.02 14 468.65 1 0 0` from home. Expected: no motion (all q stay 0). Then a pointing-down move, `IK 324 14 469`, which is a large wrist move (q5 about -111 deg, q6 about +90 deg; the Python mirror gives q2 -17.3, q3 38.1 for the target 324.02 14 468.65 with approach 0 0 -1), so keep the arm clear first.
- The joint limits and the measured lengths are assumptions until the user confirms them.
- Jog mode (`JG` / `V`) was added at the user's request (direction 2 of the gamepad question). Not yet tested on the arm: test one joint first, at a low speed %.
- The S-curve (all moves, jog and HOME), the per-joint caps, the integer DDA and the absolute timing were added at the user's request (priority: accuracy and stability over speed). They were built and checked with a Python float32 mirror of the pulse generator: pulse times within 0.6 us of the ideal profile, windowed acceleration within the caps, and `mvPlan` in headless Edge gives the same durations. Not yet tested on the arm: redo the single-joint tests and the repeatability test.

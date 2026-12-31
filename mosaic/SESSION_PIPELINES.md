# Session pipelines: calibration and run

Two MOSAIC pipelines share one model file (`stiffness_projection.json`):

- `session_calibration.json`: once per person (and after hardware changes). MOSAIC starts each trial of the
  perturbation program (12 fast steps of 15 mm), records sensors, robot, load cell and IMUs,
  identifies the hand stiffness per trial and fits the model. Sensor input since 2026-12-04: both pairs, the biceps
  delay and the forearm delay joined (`input:lag`, `features:0;3`), for the two-drive hand model (model file format
  4: the biceps pair drives the arm muscles, the forearm pair the forearm muscles and the wrist).
  The fit writes the model file. Since 2026-12-15 the calibration runs with `model:none` (no fit, the trials are
  identified, checked and saved) and the projection chain after Sierotowicz and Castellini 2023 runs live next to it
  (blocks Posture to JointFromRobot below; `mosaic/blocks/README.md`, projection chain).
- `session_run.json`: every teleoperation session. MOSAIC reads the sensors and IMUs, sets the session reference
  (relaxed phase and index direction of this mounting), computes the hand stiffness with the fitted model and sends
  it to the slave.

They are separate because they drive the robot with different programs (perturbation program vs. teleoperation
slave), which must never run at the same time.

## Blocks

| Block | Type | Built-in | Role |
|---|---|---|---|
| Board | UDPClient | yes | the board's packets over Wi-Fi (sweep firmware since 2026-12-01), port 4210, `uint16`: 100 samples x [GPIO36, GPIO39, GPIO32, GPIO33] per packet (new pair on GPIO36/39, clip B on GPIO32/33; mounting frozen 2026-12-04: new pair + vibrator on the biceps, clip B + vibrator on the forearm), about 33-41 packets/s (3300-4100 samples/s per channel); recorded raw |
| BicepsDelay | CrossCorrelation | yes | the same reader for the biceps pair (new pair, `Channels:1:0` = GPIO39 first): delay between its two mics in samples, per packet. If the pairs are ever mounted the other way round (clip B on the biceps), swap the `Channels:` of BicepsDelay and ForearmDelay |
| ForearmDelay | CrossCorrelation | yes | the sensor reader, identical to the bench test (`Lags:-36:36`: delays of either sign, since 12-04; the biceps delay of 12-03 went from -16 samples relaxed to +5 at max, and `Lags:1:36` only saw the positive side; buffer 1000, windows LowPass 3, HighPass 70, MovMedian 5, `Channels:3:2` = GPIO33 first): delay between the two mics of the forearm pair (clip B) in samples, per packet |
| Sensors | Joiner | yes | [biceps lag, rate, 0, forearm lag, rate, 0], timed by BicepsDelay; the sensor input of Calibration (`esp32:Sensors`, `features:0;3`) and Stiffness |
| Vibrator | Trigger | yes | the vibrator card: `on:1`, `off:0`; select one and press Start capture (after the card's 3 s countdown). The card's Stop capture, also its automatic one after 5 s, changes nothing |
| VibratorSwitch | VibratorSwitch | custom (since 12-04) | sends exactly `start` / `stop` to the board, 192.168.0.50:50601, and prints the board's reply (`vibrator ON (board replied "ok on")`); asks for the state every 2 s and prints it when it changes outside MOSAIC (BOOT button, launcher), without undoing it; sends `stop` when the pipeline is closed or reloaded and when MOSAIC exits; recorded ([selected, board]). It replaces the built-in CommandSender, whose texts such as `ALL1on` the firmware ignores (it switches only on the exact words on/off/start/stop). The firmware has no time limit: the vibrator runs until it gets the stop. Other ways to switch: `on` / `off` in the launcher's control pane, `printf start >/dev/udp/192.168.0.50/50601` / `printf stop >/dev/udp/192.168.0.50/50601`, the BOOT button |
| IMU3Reading, IMU42Reading | UDPClient | yes | the two IMU nodes on the lab router; they stream only for about 20 s after the last start command, so the launcher's window `imu` repeats `ROT3on ROT42on ALL3on ALL42on` to 192.168.0.255:11000 every 5 s (see Network): IMU 3 = upper arm, port 11003; IMU 42 = forearm, port 11042 (strapped near the elbow, on the back of the forearm along the ulna); 52-byte packets, 13 floats, the first four the quaternion w, x, y, z |
| UpperArmQuat, ForearmQuat | Projector | yes | `0;1;2;3`: the quaternion of each IMU |
| IMU | Joiner | yes | the 8 values [upper arm w, x, y, z, forearm w, x, y, z], timed by the upper-arm IMU (~146 Hz); recorded. The blocks use only the vertical in each IMU's axes: upper-arm angle and elbow angle, no compass, no IMU calibration. While an IMU lies too flat to read (less than 34% of gravity in its bending plane, e.g. the arm rolled about its length with the elbow nearly straight) the last posture is kept |
| LoadCell | Gsv8Serial | custom | K6D80 + GSV-8DS amplifier over USB (`/dev/serial/by-id/usb-ME-Messsysteme_GmbH_GSV-8_Communication_21456055-if00`, serial 21456055): 200 Hz, six-axis mode, 8 floats per reading [Fx, Fy, Fz N, Mx, My, Mz Nm, 2 unused], untared (zero and tool weight are handled in software); the block changes no amplifier setting; recorded |
| Effort | Trigger | yes | operator state of the trial: empty (-1), relaxed (0), medium (0.5), max (1). Start capture starts the trial on the robot; the fit runs by itself after the first max trial, later trials validate the model |
| Robot | UDPClient | yes | sends the Effort code to the perturbation program (port 50900), receives its state (port 50910) |
| Calibration | PerturbationCalibration | custom | `force:loadcell;-1`, `loadcell_frame:0;0;0`, `loadcell_origin:0;0;0.07` (7 cm below the flange, read from a photo, to be measured; 0 until 2026-12-23): force and moment of each step from the load cell (sensor axes -> flange axes by roll;pitch;yaw in deg, sign -1 = the sensor reports the hand's force on the handle, as in the 11-25 press test); the robot spring's force is kept per step for the load cell check; per step: dx, dF; per trial: identified K and the mean IMU posture (`posture:imu;90;90`; 90/90 is only the reference posture written to the model file) (the trial ends when the robot's trial ends); fit after the first max trial: quality check (GOOD / WEAK / REDO), relaxed reference, direction, scale and index window per pair, model parameters, writes the model file; validation trials after it: predicted vs measured K, validation verdict (PASS / FAIL / REPEAT VALIDATION). Param `handle_offset:0;0;-0.12`: middle of the fist 12 cm below the robot flange (the handle is 26 cm long, the hand holds its upper part; the calibrations agree, fitted lever 4-12 cm) |
| Posture | ArmPosture | custom (12-15) | the two IMU quaternions (IMU) -> upper-arm and elbow angle (compass-free, same method as above) -> the MoBL-ARMS segment frames in the robot base frame; session posture 90/90 until the IMUs send; recorded (last two values: upper arm and elbow angle in deg) |
| Speed | WaveSpeed | custom (12-15) | the two delays (Sensors) -> wave speed per pair, v = 0.02 m x 4100 /s / abs(lag); a lag below 3 samples (vibrator off) keeps the last speed; recorded |
| Muscles | MuscleStiffness | custom (12-15) | k_i = 3 x 1060 x v^2 x PCSA_i / l_opt_i per muscle (MoBL-ARMS body model: BIClong, BICshort from the biceps pair; FCR, FCU, PL, FDSL, FDSR from the forearm pair); recorded |
| Geometry | MuscleGeometry | custom (12-15) | posture -> muscle Jacobian (moment arms of each muscle about the shoulder and elbow axes) |
| Joints | JointStiffness | custom (12-15) | K_joint = J_m^T diag(k) J_m, 6 x 6 (shoulder and elbow, 3 axes each), Nm/rad; recorded |
| Arm | ArmJacobian | custom (12-15) | posture -> hand point and arm Jacobian (6 x 6) |
| JointFromRobot | RobotToJoint | custom (12-15) | per finished calibration trial: the robot-identified hand stiffness (translational and rotational 3 x 3) -> K_q = J_arm^T K6 J_arm at the posture at the end of the trial, the same joint axes as Joints; recorded ([trial, code, 36 values]); the empty handle is skipped |
| Delays | Projector | yes | the two delays in one plot (first line biceps, second forearm), to see the effort during a trial |
| WristPosture, WristMuscles, WristGeometry, WristJoints, WristArm | ArmPosture, MuscleStiffness, MuscleGeometry, JointStiffness, ArmJacobian | custom (12-22) | the same chain with a wrist joint: body model `body_model_mobl_arms_wrist.json` (hand segment, 11 forearm flexors about the wrist), one stiffness scale per pair |
| Prediction | HandStiffness | custom (12-22) | hand stiffness from the wrist chain, passive joint stiffness, elbow support (`support:0` = arm not supported) and grip on the handle: [Kt, Kr, kxx, kyy, kzz, krx, kry, krz]; after each trial it prints predicted next to measured. `lever:0.18` = middle of the fist 18 cm below the flange (read from a photo, to be measured; not in the model before 2026-12-23). Parameters fitted on the 26 hand trials of 12-21 and 12-22 and then frozen; `scale:auto` = one number per session on the sensor part, set after the first empty, relaxed, medium, max, printed as SCALE; recorded |
| Session | Trigger | yes | run: relaxed (0) and tense (1) captures set the reference and direction of this mounting |
| Stiffness | StiffnessProjection | custom | both delays (Sensors) + posture (IMU, else session posture) -> hand stiffness; the input layout (lag, sample rate, feature indices) comes from the model file |
| Commands | Projector | yes | selects the two commands (elements 10, 11): the operator's translational and rotational stiffness from the hand model (6x6 hand stiffness at the handle, each 3x3 block reduced to one number) with its relaxed..max span mapped linearly onto the slave's range, 500-1000 N/m (300-700 until 2026-12-08) and 20-40 Nm/rad (slave gain 40-80, of which half acts). The valid flag (element 9) is not sent yet: the slave on the tele-impedance-sensors branch accepts exactly 2 doubles |
| ToSlave | UDPClient | yes | the two stiffness commands to the slave, port 4500 |
| ToMonitor | UDPClient | yes | full output to port 50510 (watch_stiffness.py) |

## Outside MOSAIC (commanded from MOSAIC over UDP)

| Program | Why outside | Link |
|---|---|---|
| USB bridge `python3 sensors.py` | only for the old lock-in firmware over USB | NOT used with the sweep firmware (the board sends over Wi-Fi to MOSAIC directly); `run/session.sh` no longer starts it (12-04) |
| Perturbation program `./perturbation` (robot 169.254.105.210 and MOSAIC mode built in) | libfranka 1 kHz real-time control | runs one trial of 12 translation steps (15 mm in 0.15 s, K_r = 1000 N/m) and 6 rotation steps (20 deg in 0.6 s, 10 Nm/rad), about 43 s, per Effort start, prints each step, streams its state with the step phase |
| Teleoperation slave (tele-impedance-sensors branch, with energy tank) | libfranka 1 kHz real-time control | reads the two stiffness commands on port 4500 (exactly 16 bytes; other packets are ignored) |

## Ports

| Port | From -> to | Content |
|---|---|---|
| 4210 | board -> MOSAIC | 800-byte packets, 100 x 4 uint16 (mV): new pair GPIO36/39 (biceps), clip B GPIO32/33 (forearm) |
| 50601 | VibratorSwitch block / launcher control pane / `vib.py` -> board | text, vibrator on/off (on, off, start, stop); the board replies `ok on` / `ok off` to the sender |
| 11003 | IMU 3 (upper arm) -> broadcast 192.168.0.255 | 52 bytes, 13 floats: quaternion w, x, y, z, then acc, gyro, mag |
| 11042 | IMU 42 (forearm) -> broadcast 192.168.0.255 | as 11003 |
| 50900 | MOSAIC -> perturbation program | 1 double, Effort code: starts a trial (-1 empty, 0 relaxed, 0..1 effort; 9 ignored) |
| 50910 | perturbation program -> MOSAIC | 100 Hz, 22 doubles: t, x, y, z, x_d, y_d, z_d, F_ext x, y, z, q_w, q_x, q_y, q_z, K_r, phase (0 idle, 1 rest, 2 ramp up, 3 hold, 4 ramp down), trial number (0 between trials), desired rotation offset x, y, z (rad), rotational K_r (Nm/rad), step kind (0 shift, 1 turn) |
| 4500 | MOSAIC -> slave | 2 doubles: translational stiffness command (N/m), rotational stiffness command (Nm/rad); stiffness_sender.py sends the same |
| 50510 | MOSAIC -> monitor | 12 doubles, full stiffness output |

## Network (robot PC, 2026-12-07)

- Board: router build of the sweep firmware, on the lab router's Wi-Fi `TP-Link_A998` with the fixed address
  192.168.0.50; commands on port 50601, packets on port 4210 to the computer that sent its last command (the
  launcher's status check and VibratorSwitch's status query every 2 s make that this PC). The laptop build stays on
  the hotspot `sadeghsurface` (board 192.168.137.50, packets to 192.168.137.1).
- Robot PC: on the router through the motherboard port `enp0s31f6` (NetworkManager profile `router`: DHCP, never the
  default route, so the internet stays on eduroam; 192.168.0.103 on 2026-12-07). Not through a USB network adapter:
  its driver (r8152) hangs under the real-time kernel and freezes the whole network, so it is blocked there
  (`/etc/modprobe.d/no-r8152-on-rt.conf`). The 4-port card: `enp3s0f0` robot, `enp3s0f1` VIRTUOSE.
- IMUs: broadcast their 52-byte packets to 192.168.0.255 (IMU 3 on 11003, IMU 42 on 11042), but only for about 20 s
  after the last start command (`ROT3on ROT42on ALL3on ALL42on` to 192.168.0.255:11000; measured 2026-12-07:
  repeated every 5 s, 44 s without a gap at about 141 packets/s each). The launcher repeats it in window `imu`.
  Without the launcher, in a spare terminal:
  `while true; do python3 -c "import socket; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.setsockopt(socket.SOL_SOCKET,socket.SO_BROADCAST,1); [s.sendto(m.encode(),('192.168.0.255',11000)) for m in ('ROT3on','ROT42on','ALL3on','ALL42on')]"; sleep 5; done`
- `run/session.sh`: done 2026-12-04, network 2026-12-07. It checks that this PC has a 192.168.0.x address and that
  the board answers on 50601 (vibrator off before the start), checks port 4210 and the IMU ports 11003, 11042,
  repeats the IMU start command, and switches the vibrator over UDP (`on` / `off` in the control pane; `stop` at the
  end, confirmed by the board's reply).
- Both pairs: done 2026-12-04 (BicepsDelay + Sensors Joiner, `features:0;3`); first run on the robot PC still to do.

## Folders (robot PC)

Everything sits in the thesis folder `~/Mohammadsadegh_Shoushtaridehshal_Master_Thesis`:
`fr3-hand-stiffness-perturbation/` (this repository), `mosaic-2.0/` (MOSAIC with the blocks installed, see
`mosaic/blocks/README.md`), `mosaic_models/` (model file), `mosaic_logs/` (logs). The pipelines in this folder already
use these paths. Build the robot program once (and after it changes), in the repository folder:
`g++ -std=c++17 -O2 -Wall -Wextra perturbation.cpp -I/usr/include/eigen3 -o perturbation -lfranka -pthread`.

## Launcher (robot PC)

`run/calibration.sh` and `run/teleop.sh` (from any folder; `run/teleop.sh --logger <label>` also starts
`teleop_logger.py` with sudo) do the steps below from one terminal:

1. Checks, each printed as ok / warn / FAIL; any FAIL stops the start. Both repositories on their GitHub branch
   without local edits (offers `git reset --hard`), `perturbation` / `slave_ti` / `master_ti` built from the current
   sources and MOSAIC built with every block of `mosaic/blocks/` (links and builds them as the VS Code task does), robot
   reachable, this PC on the lab router's network (192.168.0.x), the board answering on port 50601 with its vibrator off,
   UDP ports free, no program of an earlier session still running;
   teleoperation also the model file (format, date) and the verdicts of the last calibration.
2. One tmux session `thesis` with a pane per program (click a pane to type in it), every pane logged to
   `<thesis>/sessions/<date_time>_<kind>/`, which also gets the git commits (`session.md`), the robot and sensor logs,
   the model file before and after, and the MOSAIC logs written during the session. The window `imu` repeats the IMU
   start command every 5 s for the whole session (the IMUs stop streaming about 20 s after the last one).
3. The control pane (top left) lists the steps of the session. `q` + Enter there ends it: robot programs stopped
   (Ctrl+C; a program still waiting for the Enter before its home move is ended with TERM, never with an Enter),
   vibrator off (`stop` over UDP, confirmed by the board's reply; otherwise a red warning to press BOOT), MOSAIC closed,
   `summary.txt` with the calibration verdicts printed. The same shutdown runs on Ctrl+C in the control pane, when the
   tmux session is closed, and with `run/stop.sh` from any terminal. The vibrator is switched on MOSAIC's Vibrator
   card (VibratorSwitch block) or with `on` / `off` + Enter in the control pane.

Still by hand: Desk (unlock, FCI), the emergency stop, the Enter before each home move, MOSAIC's File -> Open and its
cards. `--dry-run` runs the checks only; `--test` runs the panes and the shutdown with stand-in programs on a PC without
robot and board. Without tmux, or if a check cannot be fixed, the steps below still work by hand.

## Calibration session, step by step

Before the session, on the laptop: the bench signal check and the guided test (`signal_check.py`, `guided_test.py`)
both end with a verdict; calibrate only after the guided test prints `VERDICT: BOTH PASS`.

The board (192.168.0.50) and the IMUs are on the lab router; the board sends its packets over Wi-Fi to the computer
that sent its last command (port 4210), straight to MOSAIC, and the IMUs stream while their start command is repeated
(see Network); the emergency stop is within reach. Three terminals; in terminals 1 and 2 first
`cd ~/Mohammadsadegh_Shoushtaridehshal_Master_Thesis/fr3-hand-stiffness-perturbation`:

1. Terminal 1: the IMU start command loop from the Network section (without it the IMUs stop after about 20 s).
   From any other terminal, if MOSAIC is not running, `printf start >/dev/udp/192.168.0.50/50601` / `printf stop >/dev/udp/192.168.0.50/50601` switch
   the vibrator (the BOOT button on the board also toggles it). The firmware has no time limit.
2. Terminal 2: `./perturbation`. Hands off the handle, press Enter: the robot moves to the home pose and holds the
   handle. The program prints `Ready` and then only takes `q`.
3. Terminal 3: `cd ~/Mohammadsadegh_Shoushtaridehshal_Master_Thesis/mosaic-2.0/MOSAIC && dotnet run --project MOSAIC.Desktop`.
   In MOSAIC: File -> Open ->
   `~/Mohammadsadegh_Shoushtaridehshal_Master_Thesis/fr3-hand-stiffness-perturbation/mosaic/session_calibration.json`.
4. Vibrator card: select `on`, Start capture (vibrator on). After the card's 3 s countdown Terminal 3 prints
   `[VibratorSwitch] vibrator ON (board replied "ok on")`.
5. One trial per operator state, in this order: empty, relaxed, medium, max.
   - empty: nobody touches the handle. Others: the operator holds the handle in the session posture (upper arm
     horizontal pointing forward, forearm vertical up, elbow 90 deg; `posture:fixed;90;90`) and keeps the state (relaxed, or co-contraction medium / maximal) for the whole trial
     without reacting to the steps; trunk against the backrest (best strapped to the chair); the elbow rests on a
     support at the height of the posture, so the shoulder does not carry the arm, and the hand holds the handle
     without pressing on it. Without the support (2026-11-19) the operator pressed 8-26 N on the handle, more in
     some trials than in others, and the sensor phases did not follow the stiffness; with it, 4-11 N, and the mean
     index followed the overall stiffness (r = 0.91 over 6 trials). For max, reach full contraction before Start
     capture and hold it.
   - Effort card: select the state, press Start capture. The robot starts at once: Terminal 2 prints
     `[TRIAL n] <state>: 12 steps of 15 mm and 6 turns of 20 deg, about 43 s` and then `step 1/18: +x` ...
     `step 18/18` (turns are named `+rx` ...).
   - The trial ends by itself after the 18th step: Terminal 2 prints `[TRIAL n] done.`, Terminal 3 prints
     `trial n (...) done: 12 cycles, K diag ... N/m, 6 turns, K_rot diag ... Nm/rad, phase biceps ..., triceps ...`. The Effort card stops
     its capture by itself after a few seconds (its capture duration); that does not end the trial.
   - Rest about a minute between trials.
   - Load cell (`force:loadcell`, since 2026-12-15: dF and dM come from the K6D80 between flange and handle, not from
     the robot's spring or its wrench estimate). After each trial with the hand Terminal 3 prints `load cell check,
     trial n: mounting .. deg from the robot spring's push directions; push force robot spring / load cell ..; turn
     moment robot spring / load cell ..`. Expected after the relaxed trial: about 0 deg and ratios near 1 (the robot
     spring's force is K_r (x_d - x); a ratio away from 1 is what the load cell corrects). If it prints `the load
     cell mounting in session_calibration.json is wrong: set force:loadcell;<sign> and loadcell_frame:<r>;<p>;<y>`,
     stop: put these values into the Calibration Params of `mosaic/session_calibration.json` (an edit on the robot
     PC is lost at the next `git reset --hard`: put the same values into the repository), reopen it and start again from the empty trial. A wrong mounting
     also makes the verdict REDO. `loadcell_origin:x;y;z`: the sensor's measuring origin in the flange frame (m,
     default 0;0;0; it moves the moments to the flange, a few cm change the turn moments by about 1 %). If the load
     cell sends nothing for 0.2 s, Terminal 3 prints it and those samples are left out.
   With `model:none` (since 12-15) step 6 stops after the check: `VERDICT: GOOD - both pairs separate relaxed from
   max and the effort rose: the trials are usable` and `model none: trials identified and saved, no model fitted`;
   the model file is not touched, there are no validation trials. Comparing Joints (sensor side) with JointFromRobot
   (robot side) per trial is done offline.
6. The fit runs by itself when the max trial is done: Terminal 3 prints `full effort trial done: checking the trials
   and fitting the model`, then the check of the trials:
   - `CHECK biceps (clip A): ...`, `CHECK triceps (clip B): ...`: share of packets with a phase in each trial (needs
     80 %), relaxed -> max phase change against the scatter within a trial (needs 2.0x), medium between relaxed and
     max; `CHECK effort: ...`: robot-measured overall stiffness of relaxed, medium, max (max needs 1.5x relaxed).
   - `VERDICT: GOOD` (go on with the validation trials), `WEAK` (a medium trial out of order: repeat it, or go by the
     validation) or `REDO` (with the clip and what to do; the model file is still written, do not use it: reopen
     `session_calibration.json` and repeat the calibration). Backtest on the sessions of 11-17 to 11-25: GOOD only for
     the two sessions whose model worked (11-19 17:26 and 11-23 14:05 UTC).
   Then the relaxed reference, the direction of each pair, the index scale and window, the hand model fit
   (`fit: a0 ..., b ..., s_w ..., c_r ...`, then per trial the measured vs modelled translational and rotational
   stiffness as the robot measures them), `model written to ...`, and the two commands (`translation command:
   operator ... N/m (projection at sigma .../... and .../...) mapped onto 500-1000 N/m; rotation command: ...`). The
   model is the two-drive hand model of `projection/hand_model.py` (model file format 4: biceps index -> arm muscles,
   forearm index -> forearm muscles and wrist; option `model:groups` gives the older group model with straight
   command lines).
   Then validation trials, as above: relaxed, medium, max. Terminal 3 prints `validation trial n (...)`: the two indices,
   the translational and rotational stiffness measured vs what the model says the robot would measure, the two slave
   commands from the phases and from the robot's measurement, and the 3x3 model vs measured (session file,
   `validation`).
   Once a relaxed and a max validation trial exist, `VALIDATION CHECK: ...` (slave command predicted from the phases
   vs mapped from the robot's measurement; rotation listed too, not part of the verdict) and `VALIDATION: PASS` (open `session_run.json`), `FAIL` (repeat the
   calibration) or `REPEAT VALIDATION` (the robot measured no stiffening at max: repeat the validation trials).
   PASS needs: robot max at least 1.5x relaxed, predicted max at least half the slave range above relaxed, and both
   predictions within a quarter of the range of the measured ones. Both results are in the session file (`check`,
   `validation_check`).
7. Vibrator card: select `off`, Start capture (vibrator off; Terminal 3: `vibrator off (board replied "ok off")`; closing
   MOSAIC also sends the stop). Terminal 2: q and Enter.

Where the results go (`<thesis>` = `~/Mohammadsadegh_Shoushtaridehshal_Master_Thesis`):

| Written by | File | Content |
|---|---|---|
| Calibration block (MOSAIC) | `<thesis>/mosaic_models/stiffness_projection.json` (previous one kept as `.bak`) | fitted model, read by the run pipeline |
| Calibration block (MOSAIC) | `<thesis>/mosaic_logs/calibration/calibration_<date_time>.json` | per trial: each step (dx_d, dx, dF; load cell mode also the robot spring's `robot` and the load cell's own `sensor` differences), K, the load cell check result, mean phases, phase scatter and packets; after fit: the model and the check verdict; after validation: the validation verdict |
| MOSAIC blocks with a Path | `<thesis>/mosaic_logs/calibration/*.csv` | MOSAIC's own recording of the Board (raw packets), Robot, IMU and LoadCell streams; since 12-15 also Posture, Speed, Muscles, Joints (sensor side) and JointFromRobot (robot side, one row per trial) |
| `./perturbation` | `<thesis>/fr3-hand-stiffness-perturbation/perturbation_logs/<date_time>/robot.csv`, `trials.csv` | raw robot data at 1 kHz, trial start and end |

## Teleoperation session, step by step

1. Terminal 1: the IMU start command loop from the Network section (vibrator by hand without MOSAIC, from any other terminal: `printf start >/dev/udp/192.168.0.50/50601` / `printf stop >/dev/udp/192.168.0.50/50601`).
2. Teleoperation slave and master as usual (the slave reads the two stiffness commands on port 4500 once that input is
   added; until then watch the output with
   `python3 ~/Mohammadsadegh_Shoushtaridehshal_Master_Thesis/mosaic_models/watch_stiffness.py`).
3. Terminal 3: MOSAIC as above, File -> Open -> `.../fr3-hand-stiffness-perturbation/mosaic/session_run.json`. Vibrator card: select `on`, Start capture.
4. Session card: select relaxed, Start capture, operator relaxes for 5 s, Stop capture.
5. Session card: select tense, Start capture, operator co-contracts for 5 s, Stop capture. Terminal 3 prints the
   phase change and the direction of each pair; the model file is updated.
6. Teleoperate. At the end: Vibrator card: select `off`, Start capture (closing MOSAIC also sends the stop).

Repeat steps 4-5 after the sensors were taken off and put back on.

## Status

Done and checked without the robot (`mosaic/blocks/test/`): both custom blocks; both pipelines in MOSAIC against a
simulated operator, board and IMUs, with the real perturbation program built against a libfranka stub that simulates
the handle and the hand (`test/robot_stub`); the launcher's vibrator commands over UDP and the VibratorSwitch block (in `MosaicPipelineRunner`, with a Trigger
card) against a fake board with the firmware's command rules (12-04). Not yet
tested on the robot. To add: the slave's input for the two stiffness commands on port 4500. Placeholders to fill when the hardware is
there: IMU node address (format: the IMU quaternions as sent, x along the bone towards the hand, -y forward; only the vertical is used), load-cell connection, frame and sign.

# MOSAIC blocks for the elastography stiffness chain

Two blocks run the projection model inside MOSAIC: the two-pair hand model of `projection/hand_model.py` (model
file format 4 since 2026-12-04, biceps and inner-forearm pairs with a drive per muscle group and wrist joint; format 3
files, one drive from the biceps and triceps pairs, still load) or the group model of `projection/stiffness_model.py`
(format 2):

- `StiffnessProjection`: elastography features (+ IMU posture) in, hand stiffness for the robot out, at the rate of
  the sensor packets (5 Hz). Sets the session reference (relaxed phase, index direction) from a Trigger card.
- `PerturbationCalibration`: identifies the hand stiffness per trial from the perturbation program's state stream,
  records the elastography phases, and on "fit" fits the model and writes the model file that `StiffnessProjection`
  reads.

Pipelines that use them: `mosaic/session_calibration.json` and `mosaic/session_run.json`, described step by step in
`mosaic/SESSION_PIPELINES.md`.

| File | Content |
|---|---|
| `ArmModel.cs` | port of `projection/arm_model.py`: posture -> J, J_m, muscle Hessians (25 MoBL-ARMS lines), hand Jacobian (6x7, with the three wrist joints) |
| `HandModel.cs` | port of `projection/hand_model.py`: two indices -> drives -> joint stiffness (arm + wrist) -> 6x6 hand stiffness, reductions, what the robot measures |
| `StiffnessProjectionModel.cs` | model file, index, K_c = (J K_j^-1 J^T)^-1 (format 2) or the hand model (formats 3 and 4), session reference; no MOSAIC dependency |
| `StiffnessFit.cs` | K = dF dx^T (dx dx^T)^-1, the bounded least-squares fit of `StiffnessModel.fit` and the 4-parameter fit of `HandModel.fit` |
| `PerturbationCalibrationCore.cs` | trials, cycles, fit and model file of the calibration; no MOSAIC dependency |
| `StiffnessProjection.cs`, `PerturbationCalibration.cs` | the MOSAIC blocks around them |
| `Gsv8Reader.cs` | splits the GSV-8 load-cell amplifier's serial byte stream into frames (format of ME-Systeme's gsv86lib, MIT); no MOSAIC dependency |
| `Gsv8Serial.cs` | MOSAIC block for the GSV-8 over USB on Linux or Windows, without the vendor DLL: Params [port]; publishes each frame (six-axis mode: Fx, Fy, Fz N, Mx, My, Mz Nm, 2 unused) at the amplifier's rate; sends only "start transmission", changes no amplifier setting |
| `VibratorLink.cs` | UDP link to the board's vibrator switch (sweep firmware): sends start / stop / status, retries, returns the state of the board's reply (`ok on` / `ok off`); no MOSAIC dependency |
| `VibratorSwitch.cs` | MOSAIC block: vibrator on/off from a Trigger card (`on:1`, `off:0`) with the exact words the firmware takes; built-in CommandSender sends `ALL1on`, which the firmware ignores (since 2026-12-04) |

## Model file

`stiffness_projection.json`, format `stiffness_projection/4` (written by `PerturbationCalibration` with the default
`model:hand`, or by `HandModel.save` in `projection/hand_model.py`): the hand model. `pairs`: biceps, forearm. Each
muscle group and wrist joint has a drive d = w_biceps sigma_biceps + w_forearm sigma_forearm (`input`, `joint_input`;
all four muscle groups follow the biceps pair, wrist flexion and deviation the forearm pair, forearm rotation both,
half each); muscle levels ratio_g (a0 + b d_g) for the four muscle groups (ratios 1, 1, 1, 0.6) give the 4x4 arm
joint stiffness; the wrist (forearm twist, flexion,
deviation) has s_w times the passive stiffness of Formica 2012 plus c_r d_j; the 6x6 hand stiffness at the handle centre is (J6 K_q^-1 J6^T)^-1 in the robot base frame. Each 3x3 block is
reduced to one number (`reduction`: mean of the diagonal, or cube root of the determinant) and the relaxed..max span
of these numbers is mapped onto the slave's two ranges (`commands`). The file also holds the handle offset from the
flange and the robot holds used in the fit (the fit compares with what the robot measures at its flange with the other
degrees of freedom held by its springs).

Format `stiffness_projection/2` (written by `PerturbationCalibration` with `model:groups`, or by
`projection/mosaic_export.export_v2`): fitted group parameters, arm lengths, session posture, and the index definition
(kind, drive frequency, relaxed phase, direction and scale of each pair). The block evaluates the arm geometry itself,
at the session posture or at the posture from the IMUs. Format `stiffness_projection/1` (geometry stored at the
session posture, direction -1 for both pairs; `projection/fit_model_from_perturbation.py`) is still read, without the
IMU posture.

## Projection chain after Sierotowicz and Castellini 2023 (since 2026-12-15)

The new projection is a chain of small blocks instead of one model block (the blocks above stay until it replaces
them). Muscle stiffness comes from the shear wave speed alone, the muscle Jacobian from the BodyRig posture and the
muscle paths of a body model, and the chain stops in joint space; the robot's hand stiffness is taken to the same
joint space for comparison (eq. 8 of the paper, joints with three revolute axes along the world axes):

```
Sensors (CrossCorrelation Joiner) -> WaveSpeed -> MuscleStiffness --\
IMUs -> ArmPosture -----------------> MuscleGeometry ---------------> JointStiffness   K_joint = J_mus^T diag(k) J_mus
                  \-----------------> ArmJacobian -> RobotToJoint                      K_q = J_arm^T K6 J_arm
```

| File | Block | In | Out |
|---|---|---|---|
| `ImuJoin.cs` | `ImuJoin` | the two IMU quaternions; `timer:UpperArmQuat`, `timeout_s:0.25` | both quaternions joined (as MOSAIC's Joiner), nothing while one IMU has been silent longer than the timeout (no stale forearm with a new upper arm); a console line when an IMU goes quiet and comes back |
| `ArmPosture.cs` | `ArmPosture` | the two IMU quaternions; body model file, `posture:90;90` until the IMUs run | posture in the BodyRig format, compass-free (gravity only, the 12-02 method), MoBL frames in the robot base frame (MuscleGeometry `torso:90;0;180`) |
| `WaveSpeed.cs` | `WaveSpeed` | lags (samples) of the pairs, `features:0;3` | v = spacing * rate / abs(lag), m/s; lags below `lag_min` (3) keep the last speed |
| `MuscleStiffness.cs` | `MuscleStiffness` | v per pair; body model file | k_i = scale * rho * v^2 * PCSA_i / l_opt_i, N/m |
| `MuscleGeometry.cs` | `MuscleGeometry` | BodyRig; body model file, `segments`, `torso` | J_mus (M x 6), moment arm of each muscle about each joint axis |
| `JointStiffness.cs` | `JointStiffness` | k and J_mus | K_joint (6 x 6, GH x y z, EL x y z) |
| `ArmJacobian.cs` | `ArmJacobian` | BodyRig; `hand` offset | hand point and J_arm (6 x 6), rank 5 |
| `RobotToJoint.cs` | `RobotToJoint` | J_arm; hand stiffness file (kt, kr or k6), 36-value input, or each PerturbationCalibration trial (kt and kr, empty handle skipped) | [trial, code, K_q (6 x 6)] |
| `HandStiffness.cs` | `HandStiffness` | v, K_joint (9 x 9) and J_arm (6 x 9) of the chain with a wrist, calibration trials; `passive`, `support`, `grip`, `hold`, `lever` (flange down to the fist, m: the robot turns and measures the flange, so the stiffness at the fist is taken there first), `scale` (number or `auto`: one number per session from the first empty, relaxed, medium, max) | hand stiffness as the robot measures it, [Kt, Kr, kxx, kyy, kzz, krx, kry, krz]; prints predicted and measured after each trial |
| `BodyModel.cs`, `BlockParams.cs` | | body model file reader, Params and matrix helpers | |

With a wrist (since 12-22): `ArmPosture` with `hand:x;y;z` adds the hand as a third segment, `MuscleStiffness` takes one
`scale` per pair, and `projection/body_model_mobl_arms_wrist.json` (`projection/make_wrist_model.py`) has the hand segment, the
joint WR and all forearm flexors.

The body model file (`body_model/1`) is written by `projection/make_body_model.py` from MoBL-ARMS
(`MoBL_ARMS_module2_4_allmuscles.osim`): `projection/body_model_mobl_arms.json` has the biceps pair (BIClong,
BICshort) and the forearm pair (FCR, FCU, PL, FDSL, FDSR; the flexors that start below the elbow cross only the
wrist, which is not modelled, and are left out), PCSA and optimal fibre length from Holzbaur et al. 2005, path points
in the torso, humerus and ulna frames of the reference pose (arm hanging). `ArmPosture` builds the posture in these
frames from gravity alone; the compass heading of the IMU nodes is not used (on 12-15 it jumped by up to 141 deg
between the two IMUs after free movement). MOSAIC's BodyRig can feed the chain instead (profile links = the file's
`links`, DH offsets = each IMU in its segment's frame), but it uses the compass headings.

In `session_calibration.json` (since 12-15) the chain runs live during the calibration, with
`PerturbationCalibration` on `model:none`; its trial output now carries the rotational 3 x 3 as well
([trial, code, cycles, kt (6 values), kr (6 values)]).

Install: copy the nine files to `MOSAIC/MOSAIC/Models/Elastography/` and add to the `switch` of `BlockFactory.Create`
(`run/session.sh` does both on the robot PC: `run/register_blocks.py` adds the entries next to VibratorSwitch):

```csharp
"wavespeed" => (typeof(Models.Elastography.WaveSpeed), () => Models.Elastography.WaveSpeed.ConfigureInput(sp, m)),
"musclestiffness" => (typeof(Models.Elastography.MuscleStiffness), () => Models.Elastography.MuscleStiffness.ConfigureInput(sp, m)),
"musclegeometry" => (typeof(Models.Elastography.MuscleGeometry), () => Models.Elastography.MuscleGeometry.ConfigureInput(sp, m)),
"jointstiffness" => (typeof(Models.Elastography.JointStiffness), () => Models.Elastography.JointStiffness.ConfigureInput(sp, m)),
"armjacobian" => (typeof(Models.Elastography.ArmJacobian), () => Models.Elastography.ArmJacobian.ConfigureInput(sp, m)),
"robottojoint" => (typeof(Models.Elastography.RobotToJoint), () => Models.Elastography.RobotToJoint.ConfigureInput(sp, m)),
"armposture" => (typeof(Models.Elastography.ArmPosture), () => Models.Elastography.ArmPosture.ConfigureInput(sp, m)),
"imujoin" => (typeof(Models.Elastography.ImuJoin), () => Models.Elastography.ImuJoin.ConfigureInput(sp, m)),
```

## Install into MOSAIC (robot PC)

1. Copy the eleven `.cs` files above (or `ln -sf` them, as on the robot PC; `Gsv8Reader.cs` and `Gsv8Serial.cs` are new since 2026-12-02, `VibratorLink.cs` and `VibratorSwitch.cs` since 2026-12-04) to `MOSAIC/MOSAIC/Models/Elastography/` (`HandModel.cs` is new since
   2026-11-26; replace the others).
2. In `MOSAIC/MOSAIC/Components/Factory/BlockFactory.cs`, in the `switch` of `Create`, next to the other entries:
   ```csharp
   "stiffnessprojection"
       => (typeof(Models.Elastography.StiffnessProjection),
           () => Models.Elastography.StiffnessProjection.ConfigureInput(sp, m)),
   "perturbationcalibration"
       => (typeof(Models.Elastography.PerturbationCalibration),
           () => Models.Elastography.PerturbationCalibration.ConfigureInput(sp, m)),
   "gsv8serial"
       => (typeof(Models.Elastography.Gsv8Serial),
           () => Models.Elastography.Gsv8Serial.ConfigureInput(sp, m)),
   "vibratorswitch"
       => (typeof(Models.Elastography.VibratorSwitch),
           () => Models.Elastography.VibratorSwitch.ConfigureInput(sp, m)),
   ```
   (Older MOSAIC versions without the tuple form: `"stiffnessprojection" => Models.Elastography.StiffnessProjection.ConfigureInput(sp, m),`
   and the same for `perturbationcalibration`.) The blocks do not call `InitDumper`; the factory of the current
   MOSAIC does that for every block with a `Path`.
3. Build: `dotnet build MOSAIC.Desktop/MOSAIC.Desktop.csproj` in the `MOSAIC` folder.

## Inputs and outputs

`StiffnessProjection` (Params: model file, `imu:<block>`, `session:<block>`):

| Input | Content |
|---|---|
| features | index input `cossin` (model file `index.input`, default): 12 doubles of `esp32_robot_stiffness` ([8, 9] cos/sin of clip A = biceps, [10, 11] clip B = triceps; mounting of 11-17). Index input `lag` (since 2026-12-01): MOSAIC CrossCorrelation summaries [lag in samples, rate / lag, 0], one per pair (two joined by a Joiner: biceps first, forearm second, `features:0;3`); the delay is used as the phase it gives at `drive_hz`, 360 drive_hz lag / sample_rate_hz, window fixed at -180..180 deg; `index.features` holds one index per pair, -1 = not read |
| IMU | 8 values: the quaternions (w, x, y, z) of the upper-arm and forearm IMUs as the nodes send them, each IMU strapped with its x axis along the bone towards the hand and its -y axis facing forward. Only the vertical in each IMU's axes is used: upper-arm angle and elbow angle in the plane facing the robot (no compass); while an IMU lies too flat to read (less than 34% of gravity in its bending plane) the last posture is kept |
| Session | Trigger with `relaxed:0`, `tense:1`: start/stop capture sets the relaxed reference / the index direction |

Output, 12 doubles: K_xx, K_yy, K_zz, K_xy, K_xz, K_yz (N/m, robot base frame; formats 3 and 4: the translational
block of the 6x6 hand stiffness), K volume (cube root of det K), sigma biceps, sigma of the second pair (forearm;
triceps in formats 1-3) (0 = relaxed, 1 = strongest
calibration trial, capped at 1.5), valid (0 = packet without a usable phase: values of the last valid packet),
translational command (N/m) and rotational command (Nm/rad) from the `commands` of the model file. Formats 3 and 4:
the reduced translational and rotational block of the hand model at the two indices, their span human_low..human_high (the
model at the relaxed and at the max calibration trials) mapped linearly onto the slave's range (min..max: 500-1000
N/m, 20-40 Nm/rad) and held at the ends. Format 2: the operator's overall stiffness c0 + c1 * mean sigma (a line
fitted by the calibration to the mean of the diagonal of its trials), mapped the same way. Model files from before the span mapping
(no human_low/high, written by the calibration blocks before 2026-11-21) still load: their span is taken as mean
sigma 0..1 (relaxed reference..strongest calibration trial) and their command goes to the slave's range.

`PerturbationCalibration` (Params: model file to write, then `key:value` options, see the header of
`PerturbationCalibration.cs`): inputs ESP32 features, Robot state (17 doubles from `perturbation.cpp`, with the push
phase and trial number that define the cycles and the end of a trial), LoadCell, IMU and the Effort trigger (codes -1
empty, 0 relaxed, 0..1 effort; 9 fits again). The fit runs by itself after the first trial at code 1; later trials are validation trials (predicted vs measured stiffness). A Stimulus block can drive the cycles instead (`plan:` input). Output per trial: trial, code, cycles, K entries; after the fit: -1, 9, trials, then a0, b, s_w, c_r (hand model)
or (a, b) per group (group model). The trials, the robot holds seen in each step, and the fit are also written to
`calibration_<date_time>.json` in the block's `Path`. Options of the hand model: `model:hand|groups`,
`reduction:mean|volume`, `handle_offset:x;y;z` (handle centre - flange, m, base frame), `ridge:0.3`. Force source
`force:robot|wrench|loadcell[;sign]`; the session pipeline uses `force:loadcell;-1` with `loadcell_frame:r;p;y` (deg,
sensor axes -> flange axes) and `loadcell_origin:x;y;z` (m, flange frame): translation dF and rotation dM (moved to
the flange) from the load cell, and after each trial with the hand a check of the mounting against the robot
spring's forces (REDO with the measured frame and sign if it is more than 15 deg off).

`VibratorSwitch` (Params: board address, command port; options `poll_s:2`, `timeout_ms:300`, `tries:5`): input a
Trigger card, `"Vibrator": {"Type": "Trigger", "Params": ["on:1", "off:0"]}`. Start capture with `on` sends `start`,
with `off` sends `stop`, each repeated until the board replies (at most `tries` x `timeout_ms`); the card's Stop
capture (also its automatic one after the capture duration) changes nothing. Every `poll_s` it asks the board for its
state (`status`, which switches nothing). It never switches the vibrator by itself: if the board reports another
state than the one selected (BOOT button, the launcher's `on` / `off`, a reset), it prints that and takes it. On
disposal (pipeline closed or reloaded, MOSAIC window closed) and on process exit it sends `stop` and prints whether
the board confirmed it. Output after every command and query: [selected, board], 1 on, 0 off, -1 none / no reply;
recorded with a `Path`.

## Checks

All run without the robot. On the development laptop the C# projects are built with the Windows .NET SDK.

- `test/`: `python make_reference.py <dir>`, then `dotnet run -- <dir> speed2 phase v2 window v3 v3vol`: the
  projection against `projection/mosaic_export.py` packet by packet (format 1 to 1e-12; formats 2 and 3, geometry
  evaluated in C# and in Python, to 1e-3).
- `test/lag/`: `dotnet run`: the lag input (conversion, vectors without a delay, calibration fit with the delay
  rising and falling with effort, model file, run: sigma, no wrap, held vector, commands), one pair read
  (`single`).
- `test/twopair/`: `dotnet run`: both sensor pairs as mounted since 2026-12-04 (biceps = element 0, forearm = element 3,
  `features:0;3`) on artificial data with a known answer: the artificial operator is the hand model with known
  parameters, the artificial robot streams the perturbation program's 22-value state (12 translation and 6 rotation
  steps per trial), the artificial delays follow the 12-04 arm run. Calibration (empty, relaxed, medium, max, then
  validation), model file, run; the commands over a 5 x 5 grid of biceps and forearm efforts must match the true
  operator's commands on 500-1000 N/m and 20-40 Nm/rad.
- `test/gsv8/`: `dotnet run`: `Gsv8Reader` on a made-up GSV-8 byte stream (noise, answer frame, broken frame, int16
  frame, random chunk sizes)
- `test/vibrator/`: `dotnet run`: `VibratorLink` against a fake board with the firmware's command rules (on, off,
  status, CommandSender texts ignored, BOOT press, silent board, no board yet, slow board with late replies).
  `VibratorSwitch` itself was run in `MosaicPipelineRunner` with a Trigger card against a fake board (2026-12-04):
  on, card stop without effect, off, on, BOOT press reported and not undone, stop confirmed on disposal.
- `test/arm/`: `python make_arm_reference.py <file>`, `dotnet run -- <file>`: `ArmModel` against `arm_model.py`
  (J, J_m and the hand Jacobian J6 to 1e-10, Hessians to 1e-6) at six postures, also through the quaternion
  posture.
- `test/fit/`: `python make_fit_reference.py <file> [<calibration_*.json> ...]`, `dotnet run -- <file> [-v]`: the
  fit against `StiffnessModel.fit` (parameters to 1e-6), the identification, the trial identification of the
  calibration with the force from the robot spring and from the FR3 wrench, the hand-model fit against
  `HandModel.fit`, and `PerturbationCalibrationCore.Replay` of each logged session against
  `projection/refit_calibration.py` on the same trials (-v prints the calibration log of the replay).
- `test/twopair/`: `dotnet run -- robot|loadcell|loadcell-wrong`: both sensor pairs on artificial data with a known
  operator, calibration (empty, relaxed, medium, max, validation) through the core, model file, run over a 5 x 5
  effort grid. `loadcell`: artificial load cell turned 90 deg, 3 cm below the flange, with offsets and the tool
  weight, robot 15 % softer than it reports: the fit must find the true operator. `loadcell-wrong`: mounting
  configured wrong: REDO with the true frame.
- `test/replay/`: `MosaicPipelineRunner` runs a pipeline JSON without the GUI and presses card buttons at given times.
- `test/hand_stiffness/`: `dotnet run -- <reference.json> <session_calibration.json> <body_model_mobl_arms_wrist.json>`: the wrist
  chain with the parameters of the session file against the Python model (`make_reference.py`), and the trial line.
- `test/projection/`: `dotnet run -- <body_model.json>`: the projection chain blocks with a stand-in for BaseBlock
  (`MosaicStub.cs`): WaveSpeed values, MuscleStiffness, MuscleGeometry against the finite-difference length change of
  every muscle path (J = -dl/dtheta), JointStiffness, ArmJacobian against the hand motion per joint rotation (rank 5),
  RobotToJoint; prints the moment arms at arm hanging, elbow 90 deg (biceps 4.6 cm about the elbow).
  `run_pipeline_check.sh <runner dll> <work dir>`: the same chain in MOSAIC (UDPClient, Projector, Joiner, BodyRig)
  fed by `send_fake_inputs.py`, every block log compared with numpy (`make_pipeline_check.py`).
- `test/session/run_session_test.sh` (outdated since the 12-04 board format; not updated): both session pipelines in MOSAIC against a simulated operator, board and IMUs
  with known model parameters, with `perturbation.cpp` built against the libfranka stub `test/robot_stub` (handle mass
  and hand spring) running the pushes (`make_scenario.py`, `simulate_session.py`); `check_session.py` compares the
  identified stiffness, the session reference, the fit (with `StiffnessModel.fit` on the same trials) and the live
  output (with `mosaic_export` on the same packets, at the session posture and at an IMU posture).

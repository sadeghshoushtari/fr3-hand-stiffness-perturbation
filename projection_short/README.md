# Projection model, short version

**Test version, branch `short-version`. The version in use is the block chain in `mosaic/blocks/`, until the author decides after the robot test of
7 January 2027.**

One MOSAIC block, `ProjectionModel.cs`, instead of the chain ArmPosture, WaveSpeed, MuscleStiffness, MuscleGeometry, JointStiffness, ArmJacobian,
HandStiffness (state of 23 December) with their helpers. Same calculation, same parameters. All constants are at the top of the file.

| File | |
|---|---|
| `ProjectionModel.cs` | the block |
| `body_model.json` | the 13 muscles (paths, PCSA, fibre length), copy of `projection/body_model_mobl_arms_wrist.json` |
| `session_calibration_short.json` | the calibration pipeline: this block instead of 13 |
| `session_run_short.json` | the teleoperation pipeline: this block, then the two commands to the slave (UDP 127.0.0.1:4500) |
| `test/run.sh` | comparison with the old chain: 40,000 random cases and the two sessions of 22 December |

## Use on the robot computer (not done yet)

1. Copy `ProjectionModel.cs` to `MOSAIC/MOSAIC/Models/Elastography/`, `python3 run/register_blocks.py <BlockFactory.cs> ProjectionModel`, build MOSAIC.
2. Calibration: `session_calibration_short.json`. After empty, relaxed, medium and max the block prints SCALE and relaxed..max and writes them to
   `mosaic_models/projection_session.json`. `body_model_mobl_arms_wrist.json` is already copied to `mosaic_models/` by `run/session.sh`.
3. Teleoperation: `session_run_short.json`. The block reads this file (it prints its date and scale; without the file it does not start).

Commands for the slave (output 8 and 9): relaxed arm = 500 N/m and 20 Nm/rad, maximum effort = 1000 N/m and 40 Nm/rad, linear in between and held
at the ends. Kt and Kr are mapped separately. `stiffness_sender.py` sends the same packet to the same port: run only one of the two, otherwise the
newest packet counts and the stiffness jumps between both.

## Differences from the old chain

- The commands for the slave: the old chain had none.
- No elbow support (it was set to 0) and no elbow-only chain (Posture ... JointFromRobot, only logged).
- For the scale, the posture and v^2 are averaged over a trial, as in the fit of the parameters. The old block averaged the matrices.
  Same scale in both recorded sessions (1.29, 0.57); it differs only if the posture changes a lot within a trial.
- The settings are constants in the file and no longer Params of the pipeline: after a change MOSAIC has to be built again.

"""End-to-end test of the projection chain inside MOSAIC with the wiring of mosaic/session_calibration.json.

  python3 make_e2e.py <work dir> <work dir, Windows path> <session_calibration.json> <body_model.json>

Writes into <work dir>:
  pipeline.json   session_calibration.json with only the hardware replaced: LoadCell, Robot, Effort, Vibrator and
                  VibratorSwitch removed; Calibration replaced by a UDPClient of the same name (port 52100, 15 doubles =
                  one PerturbationCalibration trial vector), so JointFromRobot sees trials as in the session; logs of
                  every chain block (also BicepsDelay, ForearmDelay, Geometry, Arm) into <work>/logs.
  board.bin       the board stream (uint16, 4 channels interleaved, 100 samples per packet, as the ESP32 sends it):
                  band-limited noise (60-250 Hz) per pair, the second channel of each pair delayed by a known, also
                  fractional, number of samples (exact delay in the frequency domain), plus independent noise.
  scenario.json   phases (duration, true lags, posture, IMU 42 on/off, IMU flat, vibrator on/off, trial vectors).
send_e2e.py (Windows Python) plays board.bin, the IMU quaternions and the trials in real time; check_e2e.py compares
the logs with an independent computation.
"""
import json
import os
import shutil
import sys

import numpy as np

FS = 3180.0          # board sample rate of session_calibration.json
PER_PACKET = 100
CAL_PORT = 52100     # outside the Windows-excluded UDP ranges

# (name, seconds, biceps lag, forearm lag, upper arm deg, elbow deg, imu42, forearm imu flat, vibrator, trial)
PHASES = [
    ("warmup", 2.0, 12.0, -8.0, 90, 90, True, False, True, None),
    ("fractional", 3.0, 12.4, -8.6, 90, 90, True, False, True,
     [1, 0, 12, 600, 500, 400, 10, 0, 5, 20, 25, 30, 1, 0, 2]),
    ("posture_60_90", 3.0, 20.0, -20.0, 60, 90, True, False, True,
     [2, 0.5, 12, 900, 700, 1200, 40, -20, 15, 25, 15, 18, 0, 2, 1]),
    ("sign_flip_90_45", 3.0, -12.0, 8.0, 90, 45, True, False, True, None),
    ("out_of_range", 3.0, 2.0, 40.0, 90, 90, True, False, True, None),
    ("vibrator_off", 3.0, None, None, 90, 90, True, False, False, None),
    ("imu42_dropout", 3.0, 10.0, -10.0, 60, 90, False, False, True, None),
    ("imu42_back_70_80", 3.0, 10.0, -10.0, 70, 80, True, False, True, None),
    ("forearm_imu_flat", 3.0, 10.0, -10.0, 70, 80, True, True, True, None),
]


def band_noise(n, rng, lo=60.0, hi=250.0):
    spec = np.zeros(n // 2 + 1, complex)
    f = np.fft.rfftfreq(n, 1 / FS)
    band = (f >= lo) & (f <= hi)
    spec[band] = rng.normal(size=band.sum()) + 1j * rng.normal(size=band.sum())
    return spec, f


def delayed(spec, f, n, lag):
    """Signal whose samples trail the reference by lag samples (fractional allowed)."""
    return np.fft.irfft(spec * np.exp(-2j * np.pi * f * lag / FS), n)


def main():
    work, win, session, body = sys.argv[1:5]
    os.makedirs(os.path.join(work, "logs"), exist_ok=True)
    shutil.copy(body, os.path.join(work, "body_model.json"))
    logs = win + "\\logs\\"
    pipe = json.load(open(session))
    for k in ("LoadCell", "Robot", "Effort", "Vibrator", "VibratorSwitch"):
        pipe.pop(k)
    pipe["Calibration"] = {"Type": "UDPClient", "DesiredRate": 100, "Params": [CAL_PORT, "double"]}
    for name, blk in pipe.items():
        blk["Params"] = [win + "\\body_model.json" if str(p).endswith("body_model_mobl_arms.json") else p
                         for p in blk.get("Params", [])]
        blk["Path"] = logs
    json.dump(pipe, open(os.path.join(work, "pipeline.json"), "w"), indent=1)

    rng = np.random.default_rng(1)
    chunks = []
    phases = []
    for name, sec, lb, lf, t, e, imu42, flat, vib, trial in PHASES:
        packets = int(round(sec * FS / PER_PACKET))
        n = packets * PER_PACKET
        x = np.zeros((n, 4))
        if vib:
            for (a, b, lag) in ((0, 1, lb), (2, 3, lf)):
                spec, f = band_noise(n, rng)
                ref = np.fft.irfft(spec, n)
                s = ref.std()
                x[:, a] = ref / s
                x[:, b] = delayed(spec, f, n, lag) / s
        x += 0.3 * rng.normal(size=x.shape)
        chunks.append(np.clip(2048 + 300 * x, 0, 4095).astype("<u2"))
        phases.append({"name": name, "seconds": sec, "packets": packets, "biceps_lag": lb, "forearm_lag": lf,
                       "upper_arm_deg": t, "elbow_deg": e, "imu42": imu42, "forearm_flat": flat, "vibrator": vib,
                       "trial": trial})
    np.concatenate(chunks).tofile(os.path.join(work, "board.bin"))
    json.dump({"fs": FS, "per_packet": PER_PACKET, "cal_port": CAL_PORT, "phases": phases},
              open(os.path.join(work, "scenario.json"), "w"), indent=1)
    print(f"wrote {work}: {sum(p['packets'] for p in phases)} board packets, {len(phases)} phases, "
          f"{sum(p['seconds'] for p in phases):.0f} s")


if __name__ == "__main__":
    main()

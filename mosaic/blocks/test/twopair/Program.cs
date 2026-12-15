using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using MOSAIC.Models.Elastography;

// dotnet run [robot | loadcell | loadcell-wrong]   (default robot)
// The projection with BOTH sensor pairs as mounted since 2026-12-04 (biceps pair -> BicepsDelay, element 0 of the
// Sensors vector; forearm pair -> ForearmDelay, element 3; features:0;3 as in session_calibration.json), on
// artificial data with a known answer:
//   artificial operator = the hand model itself with known parameters (TRUE_P, not the prior), at the session
//   posture 90/90, handle offset 0;0;-0.12 as in the pipeline, plus a small empty-handle stiffness;
//   artificial robot = the perturbation program's 22-value state: 12 translation steps (15 mm, robot 1000 N/m) and
//   6 rotation steps (20 deg, robot 10 Nm/rad) per trial, the handle moving as the hand and the robot springs give;
//   artificial sensors = delays (samples at 4100/s, +-1 sample noise) like the 12-04 arm run: biceps -16 relaxed ->
//   -10 at max, forearm +17 relaxed -> +4 at max, linear in each pair's own effort.
// Calibration: empty, relaxed, medium, max (both pairs together), automatic fit, then validation relaxed, medium, max.
// loadcell: force:loadcell as in session_calibration.json; the artificial load cell sits between flange and handle,
//   turned 90 deg about the flange axis, its origin 3 cm below the flange, with a bias and the tool's weight (0.62 kg,
//   13 cm), and the robot is softer than it reports (850 N/m, 8.5 Nm/rad against K_r 1000, 10): the fit must find the
//   true operator from the load cell. loadcell-wrong: the same with the mounting configured as 0;0;0: the check after
//   the relaxed trial must give REDO and the true loadcell_frame.
// Run: the model file read back as the run reads it; the commands over a grid of biceps and forearm efforts are
// compared with the true operator's commands (its relaxed..max span on 500-1000 N/m and 20-40 Nm/rad).
const double Fs = 4100.0;
string MODE = args.Length > 0 ? args[0] : "robot";
if (MODE is not ("robot" or "loadcell" or "loadcell-wrong"))
{
    Console.WriteLine("mode: robot, loadcell or loadcell-wrong");
    return 2;
}
bool LC = MODE != "robot";
double KR_ACT = LC ? 850.0 : 1000.0, KROT_ACT = LC ? 8.5 : 10.0;  // the robot's true springs (it reports 1000, 10)
double[,] RS = PerturbationCalibrationCore.FromRpy(0, 0, 90);   // true load cell axes -> flange axes
double[] PS = { 0, 0, 0.03 };                                    // true load cell origin, flange frame, m
double[] BIAS = { 0.62, 0.66, -3.65, 0.02, -0.01, 0.03 };        // sensor frame, N and Nm (11-25 offsets)
double[] COM = { 0, 0, 0.13 }; double TOOL_N = 0.62 * 9.81;      // tool below the load cell, flange frame
double[] TRUE_P = { 0.015, 0.35, 1.4, 14.0 };  // a0, b, s_w, c_r (prior 0.01, 0.25, 1, 10)
double[] OFFSET = { 0, 0, -0.12 };
double[,] K_EMPTY = { { 40, 5, 0 }, { 5, 35, 0 }, { 0, 0, 60 } };      // N/m
double[,] K_EMPTY_ROT = { { 0.3, 0, 0 }, { 0, 0.3, 0 }, { 0, 0, 0.2 } };  // Nm/rad
double BicepsLag(double u) => -16 + 6 * u;
double ForearmLag(double u) => 17 - 13 * u;

bool ok = true;
void Check(string name, bool pass, string detail)
{
    ok &= pass;
    Console.WriteLine($"{(pass ? "PASS" : "FAIL")}  {name}: {detail}");
}

var arm = new ArmModel(0.30, 0.25, 0.07);
var truth = new HandModel(arm, 90, 90, TRUE_P, "mean", OFFSET);
double[] Mv(double[,] m, double[] v) => Enumerable.Range(0, 3).Select(r => Enumerable.Range(0, 3).Sum(c => m[r, c] * v[c])).ToArray();
double[,] Plus(double[,] a, double[,] b, double s = 1)
{
    var o = new double[3, 3];
    for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) o[r, c] = a[r, c] + s * b[r, c];
    return o;
}
double[,] Diag(double v) => new double[,] { { v, 0, 0 }, { 0, v, 0 }, { 0, 0, v } };

string path = Path.Combine(Path.GetTempPath(), "twopair_check_model.json");
File.Delete(path);
var log = new List<string>();
var core = new PerturbationCalibrationCore(new PerturbationCalibrationCore.Options
{
    ModelPath = path, LogDir = Path.GetTempPath(), IndexInput = "lag", SampleRateHz = Fs,
    Features = new[] { new[] { 0 }, new[] { 3 } }, ArmLengths = new[] { 0.30, 0.25, 0.07 }, HandleOffsetM = OFFSET,
    ForceMode = LC ? "loadcell" : "robot",
    LoadCellRotation = MODE == "loadcell" ? RS : PerturbationCalibrationCore.FromRpy(0, 0, 0),
    LoadCellOriginM = PS,
}) { Log = m => log.Add(m) };
Console.WriteLine($"mode {MODE}");

double[] Cross(double[] a, double[] b) => new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
double[] MtV(double[,] m, double[] v) => Enumerable.Range(0, 3).Select(r => Enumerable.Range(0, 3).Sum(c => m[c, r] * v[c])).ToArray();
// load cell reading for the hand's force and moment about the flange (base frame) at handle orientation q: the force
// and moment applied to the handle (hand and tool weight) about the sensor origin, in the sensor's axes, plus bias
double[] Reading(double[] handF, double[] handM, double[] q)
{
    var ree = ArmModel.QuaternionToMatrix(q);
    var w = new[] { 0.0, 0, -TOOL_N };
    var f = handF.Zip(w, (a, b) => a + b).ToArray();
    var m = handM.Zip(Cross(Mv(ree, COM), w), (a, b) => a + b).ToArray();
    var ms = m.Zip(Cross(Mv(ree, PS), f), (a, b) => a - b).ToArray();  // about the sensor origin
    var fs = MtV(RS, MtV(ree, f)); var mss = MtV(RS, MtV(ree, ms));
    return new[] { fs[0] + BIAS[0], fs[1] + BIAS[1], fs[2] + BIAS[2], mss[0] + BIAS[3], mss[1] + BIAS[4], mss[2] + BIAS[5], 0, 0 };
}

var rng = new Random(7);
double t = 0;
int robotTrial = 0;
var x0 = new[] { 0.45, 0.0, 0.40 };
void Packet(double[] x, double[] xd, double[] f, double[] q, int phase, int trial, double[] rd, int kind) =>
    core.OnRobot(new[] { t, x[0], x[1], x[2], xd[0], xd[1], xd[2], f[0], f[1], f[2], q[0], q[1], q[2], q[3], 1000.0,
                         phase, trial, rd[0], rd[1], rd[2], 10.0, kind }, t);
double[] Quat(double[] v)
{
    double a = Math.Sqrt(v.Sum(e => e * e));
    if (a < 1e-12) return new[] { 1.0, 0, 0, 0 };
    double s = Math.Sin(a / 2) / a;
    return new[] { Math.Cos(a / 2), s * v[0], s * v[1], s * v[2] };
}
var zero3 = new double[3];

void Trial(double code, double uB, double uF)
{
    (double[,] T, double[,] R) k;
    if (code < -0.5)
        k = (K_EMPTY, K_EMPTY_ROT);
    else
    {
        var m = truth.Measured(new[] { uB, uF }) ?? throw new Exception("truth not positive definite");
        k = (Plus(m.T, K_EMPTY), Plus(m.R, K_EMPTY_ROT));
    }
    core.OnEffort(code);
    robotTrial++;
    double nextFeature = t;
    void Run(double dur, int phase, Func<double, (double[] x, double[] xd, double[] q, double[] rd)> state, int kind)
    {
        for (double e = 0; e < dur; e += 0.01, t += 0.01)  // 100 Hz, as the perturbation program streams
        {
            var s = state(Math.Min(e / dur, 1.0));
            var f = Mv(Diag(1000.0), s.xd.Zip(s.x, (a, b) => a - b).ToArray());
            if (LC)
            {
                // the hand's force and moment on the handle about the flange: -K dx, -K_rot dtheta (base frame)
                var d = s.x.Zip(x0, (a, b) => a - b).ToArray();
                var qv = s.q; double qa = 2 * Math.Acos(Math.Clamp(qv[0], -1, 1)), sn = Math.Sqrt(1 - qv[0] * qv[0]);
                var th0 = sn < 1e-12 ? new double[3] : new[] { qa * qv[1] / sn, qa * qv[2] / sn, qa * qv[3] / sn };
                var r = Reading(Mv(k.T, d).Select(v => -v).ToArray(), Mv(k.R, th0).Select(v => -v).ToArray(), s.q);
                core.OnLoadCell(r.Select(v => v + (rng.NextDouble() - 0.5) * 0.06).ToArray());
            }
            Packet(s.x, s.xd, f, s.q, phase, robotTrial, s.rd, kind);
            while (nextFeature <= t)
            {
                // Sensors vector of the pipeline: [biceps lag, rate, 0, forearm lag, rate, 0]
                core.OnFeatures(new[] { BicepsLag(uB) + rng.Next(-1, 2), 41.0, 0.0, ForearmLag(uF) + rng.Next(-1, 2), 41.0, 0.0 });
                nextFeature += 1.0 / 41.0;
            }
        }
    }
    var I = new[] { 1.0, 0, 0, 0 };
    // 12 translation steps: +-x, +-y, +-z, twice
    foreach (var (axis, sign) in new[] { (0, 1), (0, -1), (1, 1), (1, -1), (2, 1), (2, -1), (0, 1), (0, -1), (1, 1), (1, -1), (2, 1), (2, -1) })
    {
        var o = new double[3]; o[axis] = 0.015 * sign;
        var dx = Mv(StiffnessProjectionModel.Inverse3(Plus(k.T, Diag(KR_ACT)))!, Mv(Diag(KR_ACT), o));
        double[] Add(double[] a, double[] b, double s) => a.Zip(b, (p, r) => p + s * r).ToArray();
        Run(1.0, 1, _ => (x0, x0, I, zero3), 0);
        Run(0.15, 2, a => (Add(x0, dx, a), Add(x0, o, a), I, zero3), 0);
        Run(1.0, 3, _ => (Add(x0, dx, 1), Add(x0, o, 1), I, zero3), 0);
        Run(0.15, 4, a => (Add(x0, dx, 1 - a), Add(x0, o, 1 - a), I, zero3), 0);
    }
    // 6 rotation steps: +-x, +-y, +-z, 20 deg
    foreach (var (axis, sign) in new[] { (0, 1), (0, -1), (1, 1), (1, -1), (2, 1), (2, -1) })
    {
        var rd = new double[3]; rd[axis] = 20.0 * Math.PI / 180.0 * sign;
        var th = Mv(StiffnessProjectionModel.Inverse3(Plus(k.R, Diag(KROT_ACT)))!, Mv(Diag(KROT_ACT), rd));
        double[] Sc(double[] a, double s) => a.Select(v => v * s).ToArray();
        Run(1.0, 1, _ => (x0, x0, I, zero3), 1);
        Run(0.6, 2, a => (x0, x0, Quat(Sc(th, a)), Sc(rd, a)), 1);
        Run(1.0, 3, _ => (x0, x0, Quat(th), rd), 1);
        Run(0.6, 4, a => (x0, x0, Quat(Sc(th, 1 - a)), Sc(rd, 1 - a)), 1);
    }
    Run(0.5, 0, _ => (x0, x0, I, zero3), 0);  // trial over
    for (double e = 0; e < 0.5; e += 0.01, t += 0.01)
        Packet(x0, x0, zero3, I, 0, 0, zero3, 0);
    core.OnEffort(null);
}

foreach (var (code, uB, uF) in new[] { (-1.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.5, 0.5, 0.5), (1.0, 1.0, 1.0),  // calibration
                                        (0.0, 0.0, 0.0), (0.5, 0.5, 0.5), (1.0, 1.0, 1.0) })                    // validation
    Trial(code, uB, uF);

Console.WriteLine("--- calibration log (fit and validation)");
foreach (var line in log.Where(l => l.StartsWith("fit") || l.Contains("VERDICT") || l.StartsWith("check") || l.StartsWith("validation")))
    Console.WriteLine("      " + line);

if (MODE == "loadcell-wrong")
{
    var redo = log.FirstOrDefault(l => l.StartsWith("VERDICT"));
    var hint = log.FirstOrDefault(l => l.Contains("loadcell_frame:"));
    Check("mounting configured 0;0;0, true 0;0;90: verdict REDO", redo?.StartsWith("VERDICT: REDO") == true, redo ?? "no verdict");
    Check("the check gives the true mounting and sign", redo?.Contains("force:loadcell;-1 and loadcell_frame:0;0;90") == true && hint is not null, redo ?? "no verdict");
    foreach (var line in log.Where(l => l.StartsWith("load cell check")).Take(2))
        Console.WriteLine("      " + line);
    return ok ? 0 : 1;
}
foreach (var line in log.Where(l => l.StartsWith("load cell")).Take(3))
    Console.WriteLine("      " + line);
Check("model file written", File.Exists(path), path);
if (!File.Exists(path))
    return 1;
var m = new StiffnessProjectionModel(path);  // as the run reads it
var ix = m.Index;
Check("model file input: lag at 4100/s, biceps = element 0, forearm = element 3",
    ix.Input == "lag" && ix.SampleRateHz == Fs && ix.Features[0][0] == 0 && ix.Features[1][0] == 3,
    $"input {ix.Input}, {ix.SampleRateHz}/s, features {ix.Features[0][0]} and {ix.Features[1][0]}");
var tc = m.TranslationCommand!; var rc = m.RotationCommand!;
Check("slave ranges in the model file", tc.Min == 500 && tc.Max == 1000 && rc.Min == 20 && rc.Max == 40,
    $"translation {tc.Min}-{tc.Max} N/m, rotation {rc.Min}-{rc.Max} Nm/rad");
var fitP = m.Hand!.P;
Console.WriteLine($"      fitted a0 {fitP[0]:G3}, b {fitP[1]:G3}, s_w {fitP[2]:G3}, c_r {fitP[3]:G3}; true {string.Join(", ", TRUE_P)}");

double[] Run(double uB, double uF) => m.Step(new[] { BicepsLag(uB), 41.0, 0.0, ForearmLag(uF), 41.0, 0.0 });
// true commands: the true operator's reduced stiffness, its relaxed..max span on the slave ranges
var tLo = truth.Scalars(new[] { 0.0, 0.0 })!.Value; var tHi = truth.Scalars(new[] { 1.0, 1.0 })!.Value;
double TrueT(double uB, double uF) => 500 + 500 * Math.Clamp((truth.Scalars(new[] { uB, uF })!.Value.T - tLo.T) / (tHi.T - tLo.T), 0, 1);
double TrueR(double uB, double uF) => 20 + 20 * Math.Clamp((truth.Scalars(new[] { uB, uF })!.Value.R - tLo.R) / (tHi.R - tLo.R), 0, 1);

var rel = Run(0, 0); var mid = Run(0.5, 0.5); var max = Run(1, 1);
Check("sigmas relaxed / medium / max (biceps, forearm)",
    rel[7] < 0.05 && rel[8] < 0.05 && Math.Abs(mid[7] - 0.5) < 0.1 && Math.Abs(mid[8] - 0.5) < 0.1 && Math.Abs(max[7] - 1) < 0.05 && Math.Abs(max[8] - 1) < 0.05,
    $"{rel[7]:F2}/{rel[8]:F2}, {mid[7]:F2}/{mid[8]:F2}, {max[7]:F2}/{max[8]:F2}");
Check("commands relaxed -> 500 N/m, 20 Nm/rad; max -> 1000 N/m, 40 Nm/rad",
    Math.Abs(rel[10] - 500) < 10 && Math.Abs(rel[11] - 20) < 0.5 && Math.Abs(max[10] - 1000) < 10 && Math.Abs(max[11] - 40) < 0.5,
    $"relaxed {rel[10]:F0} N/m, {rel[11]:F1} Nm/rad; medium {mid[10]:F0}, {mid[11]:F1}; max {max[10]:F0}, {max[11]:F1}");

double worstT = 0, worstR = 0; bool monotone = true;
var levels = new[] { 0.0, 0.25, 0.5, 0.75, 1.0 };
Console.WriteLine("      grid: biceps effort (rows) x forearm effort (columns), command model / true");
foreach (var uB in levels)
{
    var cells = new List<string>();
    double prevT = -1, prevR = -1;
    foreach (var uF in levels)
    {
        var o = Run(uB, uF);
        worstT = Math.Max(worstT, Math.Abs(o[10] - TrueT(uB, uF)));
        worstR = Math.Max(worstR, Math.Abs(o[11] - TrueR(uB, uF)));
        monotone &= o[10] >= prevT - 1e-6 && o[11] >= prevR - 1e-6;
        prevT = o[10]; prevR = o[11];
        cells.Add($"{o[10],4:F0}/{TrueT(uB, uF),4:F0} {o[11],4:F1}/{TrueR(uB, uF),4:F1}");
    }
    Console.WriteLine($"      {uB:F2}: " + string.Join(" | ", cells));
}
foreach (var uF in levels)
{
    double prevT = -1, prevR = -1;
    foreach (var uB in levels)
    {
        var o = Run(uB, uF);
        monotone &= o[10] >= prevT - 1e-6 && o[11] >= prevR - 1e-6;
        prevT = o[10]; prevR = o[11];
    }
}
Check("commands follow the true operator over the 5 x 5 grid (within 5 % of each slave range)",
    worstT < 25 && worstR < 1.0, $"largest error {worstT:F1} N/m, {worstR:F2} Nm/rad");
Check("commands never fall when either pair's effort rises", monotone, monotone ? "monotone" : "not monotone");

var bOnly = Run(1, 0); var fOnly = Run(0, 1);
double Share(double v, double lo, double hi) => (v - lo) / (hi - lo);
double bt = Share(bOnly[10], 500, 1000), br = Share(bOnly[11], 20, 40), ft = Share(fOnly[10], 500, 1000), fr = Share(fOnly[11], 20, 40);
Check("biceps alone (arm co-contraction) moves the translational command more than the rotational one",
    bt > br, $"biceps max, forearm relaxed: translation {bt:P0} of its range, rotation {br:P0}");
Check("forearm alone (grip) moves the rotational command more than the translational one",
    fr > ft, $"forearm max, biceps relaxed: translation {ft:P0}, rotation {fr:P0}");

var beyond = Run(1.5, 1.5);
Check("beyond the max trial: held at 1000 N/m, 40 Nm/rad", Math.Abs(beyond[10] - 1000) < 1e-6 && Math.Abs(beyond[11] - 40) < 1e-6,
    $"{beyond[10]:F0} N/m, {beyond[11]:F1} Nm/rad");
var before = Run(0.5, 0.5);
var noBiceps = m.Step(new[] { 0.0, 0.0, 0.0, ForearmLag(1), 41.0, 0.0 });
Check("biceps pair without a delay: output held, valid 0", noBiceps[9] == 0 && noBiceps[10] == before[10] && noBiceps[11] == before[11],
    $"valid {noBiceps[9]}, commands {noBiceps[10]:F0} N/m, {noBiceps[11]:F1} Nm/rad (before {before[10]:F0}, {before[11]:F1})");
var back = Run(0.5, 0.5);
Check("valid again after the gap", back[9] == 1 && Math.Abs(back[10] - before[10]) < 1e-6, $"valid {back[9]}, {back[10]:F0} N/m");
return ok ? 0 : 1;

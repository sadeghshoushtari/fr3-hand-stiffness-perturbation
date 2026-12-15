using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using MOSAIC.Models.Elastography;

// dotnet run   (no arguments)
// Lag input of the projection (sensor reader = MOSAIC UDPClient -> CrossCorrelation, sweep firmware of 2026-12-01):
// 1. conversion of a delay in samples to the phase at the reference frequency, and the vectors without a delay;
// 2. calibration with the core: trials empty, relaxed, medium, max with a simulated hand and delay, fit, model file;
//    delay rising with effort (forearm 12-01: relaxed 7, max 18 samples), falling with effort, and crossing zero
//    (biceps 12-03 with Lags:-36:36: relaxed -16, max +5 samples);
// 3. the fitted model file read back and run: sigma 0 at relaxed, 1 at max, 0 beyond relaxed (no wrap), held vector
//    without a delay, commands rising with the delay.
// Only the second pair is read (features -1;0, single triceps), as with one CrossCorrelation block.
const double Fs = 4100.0, F = 45.0;
bool ok = true;
void Check(string name, bool pass, string detail)
{
    ok &= pass;
    Console.WriteLine($"{(pass ? "PASS" : "FAIL")}  {name}: {detail}");
}
double Ph(double lag) => 360.0 * F * lag / Fs;

// 1. conversion
var idx = new StiffnessProjectionModel.IndexDefinition
{
    Input = StiffnessProjectionModel.InputLag, SampleRateHz = Fs, DriveHz = F,
    Features = new[] { new[] { -1, -1 }, new[] { 0, -1 } },
};
var p7 = StiffnessProjectionModel.PhaseOf(idx, 1, new[] { 7.0, 50.0 / 7, 0 });
Check("lag 7 samples", p7 is double v7 && Math.Abs(v7 - 27.659) < 1e-3, $"{p7:F3} deg (expected 360 * 45 * 7 / 4100 = 27.659)");
var pNeg = StiffnessProjectionModel.PhaseOf(idx, 1, new[] { -16.0, 0, 0 });
Check("negative lag -16 samples", pNeg is double vn && Math.Abs(vn + 63.220) < 1e-3, $"{pNeg:F3} deg (expected -63.220)");
Check("lag 0 (no usable peak)", StiffnessProjectionModel.PhaseOf(idx, 1, new[] { 0.0, 0, 0 }) is null, "no phase");
Check("NaN lag", StiffnessProjectionModel.PhaseOf(idx, 1, new[] { double.NaN, 0, 0 }) is null, "no phase");
Check("pair not read (-1)", StiffnessProjectionModel.PhaseOf(idx, 0, new[] { 7.0, 0, 0 }) is null, "no phase");
Check("short vector", StiffnessProjectionModel.PhaseOf(new StiffnessProjectionModel.IndexDefinition
{
    Input = StiffnessProjectionModel.InputLag, Features = new[] { new[] { 3, -1 }, new[] { 4, -1 } },
}, 1, new[] { 7.0, 0, 0 }) is null, "no phase");
bool threw = false;
try { StiffnessProjectionModel.CheckInput("lag", "speed2", Fs); } catch (InvalidDataException) { threw = true; }
Check("lag with speed2 refused", threw, "InvalidDataException");

// 2. + 3. calibration and run, delay rising and falling with effort
foreach (var (label, lags) in new[]
         {
             ("delay rises with effort", new Dictionary<double, double> { [-1] = 7, [0] = 7, [0.5] = 12, [1] = 18 }),
             ("delay falls with effort", new Dictionary<double, double> { [-1] = 18, [0] = 18, [0.5] = 12, [1] = 7 }),
             // biceps pair of 12-03 (clip B, Channels:3:2, Lags:-36:36): -16 samples relaxed, +5 at max
             ("delay crosses zero with effort", new Dictionary<double, double> { [-1] = -16, [0] = -16, [0.5] = -5, [1] = 5 }),
         })
{
    Console.WriteLine($"--- {label}");
    string path = Path.Combine(Path.GetTempPath(), $"lagcheck_{label.Replace(' ', '_')}.json");
    File.Delete(path);
    var log = new List<string>();
    var core = new PerturbationCalibrationCore(new PerturbationCalibrationCore.Options
    {
        ModelPath = path, LogDir = Path.GetTempPath(), IndexInput = "lag", SampleRateHz = Fs,
        Features = new[] { new[] { -1 }, new[] { 0 } }, SingleIndex = "triceps",
    }) { Log = m => log.Add(m) };
    var rng = new Random(3);
    double t = 0;
    foreach (var code in new[] { -1.0, 0.0, 0.5, 1.0 })
    {
        double k = code < -0.5 ? 0.0 : 100.0 + 800.0 * code;  // hand stiffness rises with effort
        var kHand = new[,] { { k, 0.05 * k, 0 }, { 0.05 * k, 0.8 * k, 0 }, { 0, 0, 1.1 * k } };
        core.OnEffort(code);
        foreach (var (axis, sign) in new[] { (0, 1), (0, -1), (1, 1), (1, -1), (2, 1), (2, -1) })
            foreach (var (state, dur) in new[] { ("rest", 2.0), ("rise", 0.5), ("hold", 1.0), ("capture", 1.0), ("fall", 1.0) })
            {
                core.OnStimulus(state, t);
                for (double e = 0; e < dur; e += 0.001, t += 0.001)
                {
                    var o = new double[3];
                    if (state is "hold" or "capture") o[axis] = 0.015 * sign;
                    var a3 = new double[3, 3];
                    for (int r = 0; r < 3; r++)
                        for (int c = 0; c < 3; c++)
                            a3[r, c] = kHand[r, c] + (r == c ? 1000.0 : 0.0);
                    var inv = StiffnessProjectionModel.Inverse3(a3)!;
                    var dx = Enumerable.Range(0, 3).Select(r => Enumerable.Range(0, 3).Sum(c => inv[r, c] * 1000.0 * o[c])).ToArray();
                    var f = Enumerable.Range(0, 3).Select(r => Enumerable.Range(0, 3).Sum(c => kHand[r, c] * dx[c])).ToArray();
                    core.OnRobot(new[] { t, 0.45 + dx[0], dx[1], 0.4 + dx[2], 0.45 + o[0], o[1], 0.4 + o[2], f[0], f[1], f[2], 0, 1, 0, 0, 1000.0 }, t);
                    if ((int)Math.Round(t * 1000) % 24 == 0)  // CrossCorrelation summary at ~41 per s, +-1 sample
                        core.OnFeatures(new[] { lags[code] + rng.Next(-1, 2), 0.0, 0.0 });
                }
            }
        core.OnStimulus("rest", t);
        core.OnEffort(null);
    }
    var model = core.Fit();
    if (model is null)
    {
        Check("fit", false, string.Join(" | ", log.Where(m => m.StartsWith("fit"))));
        continue;
    }
    var m = new StiffnessProjectionModel(path);  // as the run reads it
    var ix = m.Index;
    double dirExpected = lags[1] > lags[0] ? 1.0 : -1.0;
    Check("model file input", ix.Input == "lag" && ix.SampleRateHz == Fs && ix.Features[1][0] == 0 && ix.Features[0][0] == -1,
        $"input {ix.Input}, {ix.SampleRateHz} samples/s, features biceps {ix.Features[0][0]}, triceps {ix.Features[1][0]}");
    Check("relaxed reference", Math.Abs(ix.RelaxedPhaseDeg[1] - Ph(lags[0])) < 0.5,
        $"{ix.RelaxedPhaseDeg[1]:F2} deg (lag {lags[0]} = {Ph(lags[0]):F2})");
    Check("direction", ix.Direction[1] == dirExpected, $"{ix.Direction[1]:+0;-0} (expected {dirExpected:+0;-0})");
    Check("scale", Math.Abs(ix.Scale[1] - Math.Abs(Ph(lags[1]) - Ph(lags[0]))) < 1.0,
        $"{ix.Scale[1]:F2} deg (|{Ph(lags[1]):F2} - {Ph(lags[0]):F2}| = {Math.Abs(Ph(lags[1]) - Ph(lags[0])):F2})");
    Check("window", ix.WindowHighDeg.All(w => w == StiffnessProjectionModel.LagWindowHighDeg), $"{ix.WindowHighDeg[0]}, {ix.WindowHighDeg[1]} deg");
    double[] Run(double lag) => m.Step(new[] { lag, 0.0, 0.0 });
    var rel = Run(lags[0]); var mid = Run(lags[0.5]); var max = Run(lags[1]);
    double beyond = Math.Clamp(lags[0] - (lags[1] - lags[0]), -36, 36);  // past relaxed, the other way (search -36..36)
    var past = Run(beyond);
    var held = Run(0.0);
    Check("sigma relaxed / medium / max", rel[8] < 0.05 && mid[8] > 0.2 && mid[8] < 0.8 && Math.Abs(max[8] - 1.0) < 0.05,
        $"{rel[8]:F3} / {mid[8]:F3} / {max[8]:F3}");
    Check("beyond relaxed, no wrap", past[8] == 0.0 && past[9] == 1.0, $"lag {beyond}: sigma {past[8]:F3}, valid {past[9]}");
    Check("no delay -> held", held[9] == 0.0 && held[8] == past[8], $"valid {held[9]}, sigma kept {held[8]:F3}");
    Check("same scale both pairs (single)", Math.Abs(ix.Scale[0] - ix.Scale[1]) < 1e-9, $"{ix.Scale[0]:F2} and {ix.Scale[1]:F2} deg");
    var range = StiffnessProjectionModel.SlaveTranslationRange;
    double span = range[1] - range[0];
    Check("commands relaxed -> max span", Math.Abs(rel[10] - range[0]) < 0.0375 * span && Math.Abs(max[10] - range[1]) < 0.0875 * span && rel[10] < mid[10] && mid[10] < max[10] && rel[11] < max[11],
        $"translation {rel[10]:F0} / {mid[10]:F0} / {max[10]:F0} N/m, rotation {rel[11]:F1} / {mid[11]:F1} / {max[11]:F1} Nm/rad");
    foreach (var line in log.Where(l => l.StartsWith("fit: index") || l.StartsWith("fit: triceps") || l.Contains("relaxed") && l.StartsWith("fit:")).Take(3))
        Console.WriteLine("      " + line);
}
return ok ? 0 : 1;

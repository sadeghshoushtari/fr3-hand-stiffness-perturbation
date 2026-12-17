using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using MOSAIC.Models.Elastography;

// dotnet run -- <session folder> <sign> <roll> <pitch> <yaw> <out dir>
// Feeds the session's Robot_udp.csv and LoadCell.csv (MOSAIC logs, filtered to the session's trials) in time order
// into PerturbationCalibrationCore (force:loadcell with the given mounting, model none) and starts each trial at its
// start in robot/trials.csv, as the Effort card did. Prints the log and each trial's stiffness.
var inv = CultureInfo.InvariantCulture;
string dir = args[0];
var opt = new PerturbationCalibrationCore.Options
{
    ForceMode = "loadcell", ForceSign = double.Parse(args[1], inv), ModelKind = "none",
    LoadCellRotation = PerturbationCalibrationCore.FromRpy(double.Parse(args[2], inv), double.Parse(args[3], inv),
        double.Parse(args[4], inv)),
    IndexInput = "lag", SampleRateHz = 3180, LogDir = args[5], ModelPath = Path.Combine(args[5], "model.json"),
};
var core = new PerturbationCalibrationCore(opt) { Log = m => Console.WriteLine("  " + m) };
var codes = new Dictionary<string, double> { ["empty"] = -1, ["relaxed"] = 0, ["medium"] = 0.5, ["max"] = 1 };
var trials = File.ReadAllLines(Path.Combine(dir, "robot/trials.csv")).Skip(1).Select(l => l.Split(','))
    .Select(p => (Start: double.Parse(p[4], inv), End: double.Parse(p[5], inv), Code: codes[p[1]])).ToList();
double t0 = trials[0].Start - 20, t1 = trials[^1].End + 20;

IEnumerable<(double T, int Kind, double[] V)> Read(string name, int kind)
{
    foreach (var line in File.ReadLines(Path.Combine(dir, "mosaic_logs/calibration", name)))
    {
        var p = line.Split(',');
        if (p.Length < 7 || !double.TryParse(p[0], NumberStyles.Float, inv, out var t) || t < t0 || t > t1)
            continue;
        double[] v;
        try { v = p.Skip(1).Select(x => double.Parse(x, inv)).ToArray(); }
        catch (FormatException) { continue; }
        yield return (t, kind, v);
    }
}

var events = Read("Robot_udp.csv", 0).Concat(Read("LoadCell.csv", 1)).OrderBy(e => e.T).ToList();
int next = 0;
foreach (var (t, kind, v) in events)
{
    while (next < trials.Count && trials[next].Start - 0.5 <= t)
        core.OnEffort(trials[next++].Code);
    if (kind == 0) core.OnRobot(v, t);
    else core.OnLoadCell(v);
}
core.OnEffort(PerturbationCalibrationCore.FitCode);  // closes the last trial, check, session file
Console.WriteLine("RESULT (empty handle not subtracted)");
foreach (var tr in core.Trials)
{
    string K(double[,]? k, string f) => k is null ? "none" : $"{k[0, 0].ToString(f, inv)} {k[1, 1].ToString(f, inv)} {k[2, 2].ToString(f, inv)}";
    Console.WriteLine($"trial {tr.Number} code {tr.Code}: {tr.Cycles.Count} cycles, K diag {K(tr.K, "F0")} N/m, "
                      + $"K_rot diag {K(tr.KRot, "F2")} Nm/rad");
}
Console.WriteLine($"mounting set in the run: {core.MountingAdopted ?? "none"}");

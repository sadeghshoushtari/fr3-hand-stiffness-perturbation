using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.RegularExpressions;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;
using MOSAIC.Models.Elastography;

// The short block against the chain of 23 December (7 blocks) with the Params of session_calibration.json.
//   dotnet run -- <session_calibration.json> <body_model.json> [<replay folder> ...]     (Imu.csv, Speed.csv, Trials.csv)
internal sealed class Source : BaseBlock
{
    public Source(string name) : base(name) { }
    protected override void OnReceive(object sender, object value) { }
}

internal sealed class OldChain
{
    private readonly ArmPosture _posture; private readonly WaveSpeed _speed; private readonly MuscleStiffness _muscles;
    private readonly MuscleGeometry _geometry; private readonly JointStiffness _joints; private readonly ArmJacobian _arm;
    private readonly HandStiffness _hand; private readonly Source _calibration = new("Calibration"), _raw = new("raw");
    public Vector<double>? Last => _hand.Last as Vector<double>;

    public OldChain(JsonElement session, string body, Func<DateTime> now, string scale)
    {
        JsonModel M(string n) => new() { Name = n, Params = session.GetProperty(n).GetProperty("Params").EnumerateArray().Select(e => e.GetString()!)
            .Select(s => s.EndsWith("_wrist.json") ? body : s.StartsWith("scale:auto") ? "scale:" + scale : s).Cast<object>().ToList() };
        _posture = ArmPosture.ConfigureInput(null!, M("WristPosture")); _speed = WaveSpeed.ConfigureInput(null!, M("Speed"));
        _muscles = MuscleStiffness.ConfigureInput(null!, M("WristMuscles")); _geometry = MuscleGeometry.ConfigureInput(null!, M("WristGeometry"));
        _joints = JointStiffness.ConfigureInput(null!, M("WristJoints")); _arm = ArmJacobian.ConfigureInput(null!, M("WristArm"));
        _hand = HandStiffness.ConfigureInput(null!, M("Prediction")); _hand.Now = now;
        _posture.Receive(_raw, Vector<double>.Build.Dense(1)); Posture();
    }
    private void Posture()
    {
        if (_posture.Last is null) return;
        _geometry.Receive(_posture, _posture.Last); _arm.Receive(_posture, _posture.Last);
        _joints.Receive(_geometry, _geometry.Last!); _hand.Receive(_arm, _arm.Last!);
        if (_joints.Last is not null) _hand.Receive(_joints, _joints.Last);
    }
    public void Imu(Vector<double> q) { _posture.Receive(_raw, q); Posture(); }
    public void Delays(Vector<double> x)
    {
        _speed.Receive(_raw, x);
        if (_speed.Last is null) return;
        _muscles.Receive(_speed, _speed.Last); _joints.Receive(_muscles, _muscles.Last!);
        if (_joints.Last is not null) _hand.Receive(_joints, _joints.Last);
        _hand.Receive(_speed, _speed.Last);
    }
    public void Trial(Vector<double> x) => _hand.Receive(_calibration, x);
}

internal static class Program
{
    private static readonly Source Sensors = new("Sensors"), Imu = new("IMU"), Calibration = new("Calibration");
    private static int _fails;
    private static void Check(string what, bool ok) { Console.WriteLine($"{(ok ? "PASS" : "FAIL")} {what}"); if (!ok) _fails++; }
    private static readonly string SessionFile = Path.Combine(Path.GetTempPath(), "projection_session_test.json");
    private static ProjectionModel New(string body, bool calibrate, Func<DateTime> now)
    {
        var inputs = calibrate ? new[] { "Sensors", "IMU", "Calibration" } : new[] { "Sensors", "IMU" };
        var m = ProjectionModel.ConfigureInput(null!, new JsonModel { Name = "Projection", Inputs = inputs, Params = new object[] { body, SessionFile } });
        (m.Inputs, m.Now) = (inputs, now);
        return m;
    }
    private static double Map(double k, double relaxed, double max, double low, double high) => Math.Min(high, Math.Max(low, low + (k - relaxed) * (high - low) / (max - relaxed)));
    private static string Capture(Action run)
    {
        var (log, console) = (new StringWriter(), Console.Out); Console.SetOut(log);
        try { run(); } finally { Console.SetOut(console); }
        return log.ToString();
    }

    private static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        var session = JsonDocument.Parse(File.ReadAllText(args[0])).RootElement;
        var rng = new Random(1);
        foreach (var scale in new[] { "1", "1.81" })
        {
            File.WriteAllText(SessionFile, "{\"Scale\":" + scale + ",\"KtRelaxed\":100,\"KtMax\":240,\"KrRelaxed\":5,\"KrMax\":20}");
            var (a, b) = ((OldChain)null!, New(args[1], scale == "1", () => DateTime.UnixEpoch));   // 1: not calibrated yet, 1.81: from the file
            double worstCommand = 0; int low = 0, high = 0;
            Capture(() => a = new OldChain(session, args[1], () => DateTime.UnixEpoch, scale));
            double worst = 0; int n = 0; var (min, max) = (Vector<double>.Build.Dense(8, 1e9), Vector<double>.Build.Dense(8));
            for (int i = 0; i < 20000; i++)
            {
                if (i % 3 == 1)
                {
                    var q = Vector<double>.Build.Dense(8, _ => rng.NextDouble() * 2 - 1);   // any orientation, also too flat ones
                    foreach (int k in new[] { 0, 4 }) q.SetSubVector(k, 4, q.SubVector(k, 4).Normalize(2) * (i % 50 == 1 ? 1.3 : 1));
                    a.Imu(q); b.Receive(Imu, q);
                }
                var x = Vector<double>.Build.Dense(6, _ => Math.Round(rng.NextDouble() * 90 - 45));  // also 0, +-1 and above 36
                a.Delays(x); b.Receive(Sensors, x);
                if ((a.Last is null) != (b.Last is null)) { Check("both silent until the first delay", false); break; }
                if (a.Last is null) continue;
                var all = (Vector<double>)b.Last!; var y = all.SubVector(0, 8); n++;
                double kt = scale == "1" ? 500 : Map(y[0], 100, 240, 500, 1000), kr = scale == "1" ? 20 : Map(y[1], 5, 20, 20, 40);
                worstCommand = Math.Max(worstCommand, Math.Abs(all[8] - kt) + Math.Abs(all[9] - kr)); low += all[8] == 500 ? 1 : 0; high += all[8] == 1000 ? 1 : 0;
                worst = Math.Max(worst, ((y - a.Last) / a.Last.PointwiseAbs().Maximum()).AbsoluteMaximum());
                (min, max) = (min.PointwiseMinimum(y), max.PointwiseMaximum(y));
            }
            Check($"{n} random cases, scale {scale}: largest relative difference {worst:E1} (Kt {min[0]:F0} to {max[0]:F0} N/m, Kr {min[1]:F1} to {max[1]:F1} Nm/rad)", worst < 1e-8);
            Check($"  commands as expected (error {worstCommand:E1}), held at 500 N/m in {low}, at 1000 N/m in {high} cases", worstCommand < 1e-9);
        }
        foreach (var folder in args.Skip(2)) Replay(session, args[1], folder);
        Console.WriteLine(_fails == 0 ? "ALL PASS" : $"{_fails} FAILED");
        return _fails;
    }

    /// <summary>A recorded session, message by message, through both versions.</summary>
    private static void Replay(JsonElement session, string body, string folder)
    {
        List<double[]> Csv(string f) => File.ReadLines(Path.Combine(folder, f)).Select(l => l.Split(',').Select(double.Parse).ToArray()).ToList();
        var now = DateTime.UnixEpoch; double worst = 0; int n = 0; string old = "", neu = ""; var lastImu = Vector<double>.Build.Dense(8); double worstRun = 0;
        OldChain a = null!; Capture(() => a = new OldChain(session, body, () => now, "auto")); File.Delete(SessionFile); var b = New(body, true, () => now); ProjectionModel? run = null; var trace = new List<string>();
        foreach (var (kind, r) in Csv("Imu.csv").Select(r => (0, r)).Concat(Csv("Speed.csv").Select(r => (1, r))).Concat(Csv("Trials.csv").Select(r => (2, r))).OrderBy(x => x.r[0]))
        {
            now = DateTime.UnixEpoch.AddSeconds(r[0]); var v = Vector<double>.Build.DenseOfArray(r[1..]);
            if (kind == 0) { a.Imu(v); b.Receive(Imu, v); run?.Receive(Imu, v); lastImu = v.Count >= 8 ? v : lastImu; }
            else if (kind == 2) { old += Capture(() => a.Trial(v)); neu += Capture(() => b.Receive(Calibration, v)); if (run is null && File.Exists(SessionFile)) { Console.WriteLine("  " + Capture(() => run = New(body, false, () => now)).Trim()); run!.Receive(Imu, lastImu); } }
            else
            {
                var x = Vector<double>.Build.Dense(6); (x[0], x[3]) = (0.02 * 3180 / v[0], 0.02 * 3180 / v[1]);  // the delays behind the logged speeds
                a.Delays(x); b.Receive(Sensors, x); run?.Receive(Sensors, x);
                if (a.Last is null) continue;
                var y = (Vector<double>)b.Last!; trace.Add($"{r[0]:F3},{y[0]:F1},{y[1]:F2},{y[8]:F1},{y[9]:F2}");
                if (run?.Last is Vector<double> z) worstRun = Math.Max(worstRun, (z - y).AbsoluteMaximum());
                n++; worst = Math.Max(worst, ((y.SubVector(0, 8) - a.Last) / a.Last.PointwiseAbs().Maximum()).AbsoluteMaximum());
            }
        }
        double[] Numbers(string l) => Regex.Matches(l, @"(?<=K[tr] )[\d.]+").Take(4).Select(m => double.Parse(m.Value)).ToArray();
        File.WriteAllLines(Path.Combine(folder, "commands_out.csv"), trace);
        double Scale(string t) => Regex.Match(t, @"SCALE.*?([\d.]+\d)") is { Success: true } m ? double.Parse(m.Groups[1].Value) : 1;
        var (lo, ln) = (old.Split('\n').Where(l => l.Contains("] trial ")).ToArray(), neu.Split('\n').Where(l => l.Contains("] trial ")).Chunk(2).Select(p => p[0] + p[1]).ToArray());
        Console.WriteLine($"--- {Path.GetFileName(folder)}: {n} outputs; old | new per trial: Kt, Kr of the model, Kt, Kr of the robot");
        for (int i = 0; i < Math.Min(lo.Length, ln.Length); i++) Console.WriteLine($"  {string.Join("  ", Numbers(lo[i]))}  |  {string.Join("  ", Numbers(ln[i]))}");
        foreach (var l in (old + neu).Split('\n').Where(l => l.Contains("scale", StringComparison.OrdinalIgnoreCase) && !l.Contains("] trial "))) Console.WriteLine("  " + l.Trim());
        Check($"same outputs, largest relative difference {worst:E1}", worst < 1e-8 && Scale(old) == Scale(neu));
        Check($"teleoperation block with the session file = calibration block after its calibration (largest difference {worstRun:E1})", run is not null && worstRun < 1e-9);
        Check("same trials, robot values equal, and the model values as well", lo.Length == ln.Length && lo.Zip(ln).All(p => { var (x, y) = (Numbers(p.First), Numbers(p.Second)); return x[2] == y[2] && x[3] == y[3] && x[0] == y[0] && x[1] == y[1]; }));
    }
}

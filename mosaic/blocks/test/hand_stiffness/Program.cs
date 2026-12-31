using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;
using MOSAIC.Models.Elastography;

// Wrist chain (WristPosture .. Prediction) with the Params of session_calibration.json against the Python model.
//   dotnet run -- <reference.json> <session_calibration.json> <body_model_mobl_arms_wrist.json> [replay folder]
// replay folder (a recorded calibration session): imu.csv (t, 8 quaternion values), speed.csv (t, 2), calibration.csv (the
// Calibration block's log); prints what the Prediction block would have printed in that session.
internal sealed class Source : BaseBlock
{
    public Source(string name) : base(name) { }
    protected override void OnReceive(object sender, object value) { }
}

internal static class Program
{
    private static int _fails;

    private static void Check(string what, bool ok, string detail = "")
    {
        Console.WriteLine($"{(ok ? "PASS" : "FAIL")} {what} {detail}");
        if (!ok) _fails++;
    }

    private static int Main(string[] args)
    {
        var session = JsonDocument.Parse(File.ReadAllText(args[1])).RootElement;
        JsonModel Model(string name, double? support) => new()
        {
            Name = name,
            Params = session.GetProperty(name).GetProperty("Params").EnumerateArray().Select(e => e.GetString()!)
                .Select(s => s.EndsWith("body_model_mobl_arms_wrist.json") ? args[2] : s)
                .Select(s => support is { } k && s.StartsWith("support:") ? FormattableString.Invariant($"support:{k}") : s)
                .Cast<object>().ToList(),
        };
        var sp = (IServiceProvider)null!;
        var posture = ArmPosture.ConfigureInput(sp, Model("WristPosture", null));
        var muscles = MuscleStiffness.ConfigureInput(sp, Model("WristMuscles", null));
        var geometry = MuscleGeometry.ConfigureInput(sp, Model("WristGeometry", null));
        var joints = JointStiffness.ConfigureInput(sp, Model("WristJoints", null));
        var arm = ArmJacobian.ConfigureInput(sp, Model("WristArm", null));
        var body = new BodyModel(args[2]);
        Vector<double> V(params double[] v) => Vector<double>.Build.DenseOfArray(v);
        Vector<double> Link(string s) => V(body.Links[s]);
        var hand = V(BlockParams.Nums(BlockParams.Get(BlockParams.Parse(Model("WristPosture", null).Params!), "hand", "")));
        var speed = new Source("Speed");
        var trial = new Source("Calibration");

        // the block without IMUs publishes the session posture with the hand segment
        posture.Receive(trial, V(0));
        var p0 = (Vector<double>)posture.Last!;
        Check("WristPosture has 3 segments + 2 angles", p0.Count == 23 && Math.Abs(p0[21] - 90) < 1e-9 && Math.Abs(p0[22] - 90) < 1e-9);

        double worst = 0;
        foreach (var c in JsonDocument.Parse(File.ReadAllText(args[0])).RootElement.EnumerateArray())
        {
            double N(string k) => c.GetProperty(k).GetDouble();
            var predict = HandStiffness.ConfigureInput(sp, Model("Prediction", N("support")));
            var rig = ArmPosture.Compute(N("ua") * Math.PI / 180, N("el") * Math.PI / 180, Link("upper_arm"), Link("forearm"), hand);
            var v = V(N("vb"), N("vf"));
            muscles.Receive(speed, v);
            geometry.Receive(posture, rig);
            arm.Receive(posture, rig);
            joints.Receive(muscles, muscles.Last!);
            joints.Receive(geometry, geometry.Last!);
            predict.Receive(speed, v);
            predict.Receive(joints, joints.Last!);
            predict.Receive(arm, arm.Last!);
            predict.Receive(speed, v);
            var o = (Vector<double>)predict.Last!;
            double[] R(string k) => c.GetProperty(k).EnumerateArray().Select(e => e.GetDouble()).ToArray();
            var (kt, kr) = (R("kt"), R("kr"));
            var want = new[] { (kt[0] + kt[4] + kt[8]) / 3, (kr[0] + kr[4] + kr[8]) / 3, kt[0], kt[4], kt[8], kr[0], kr[4], kr[8] };
            worst = Math.Max(worst, want.Select((w, i) => Math.Abs(o[i] / w - 1)).Max());
        }
        Check("Prediction = Python model, all cases", worst < 2e-3, $"(largest relative difference {worst:E1})");

        // trial line: empty handle subtracted, a republished trial is ignored
        var one = HandStiffness.ConfigureInput(sp, Model("Prediction", null));
        one.Receive(speed, V(5, 5));
        Check("nothing before joints and arm arrived", one.Last is null);
        one.Receive(joints, joints.Last!);
        one.Receive(arm, arm.Last!);
        for (int i = 0; i < 20; i++) one.Receive(speed, V(5, 5));
        var log = new StringWriter();
        var console = Console.Out;
        Console.SetOut(log);
        one.Receive(trial, V(1, -1, 18, 6, 0, 0, 0, 0, 0, 0.3, 0.3, 0, 0, 0, 0));
        one.Receive(trial, V(2, 0.5, 18, 106, 200, 300, 0, 0, 0, 9.3, 9.3, 0, 0, 0, 0));
        one.Receive(trial, V(2, 0.5, 18, 999, 999, 999, 0, 0, 0, 99, 99, 0, 0, 0, 0));
        one.Receive(trial, V(-1, 9, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1));
        Console.SetOut(console);
        var lines = log.ToString().Trim().Split('\n');
        Console.WriteLine("  " + lines[0].Trim());
        Check("trial line: once, empty handle subtracted", lines.Length == 1 && lines[0].Contains("trial 2 (effort 50 %)")
            && lines[0].Contains("measured Kt 200 N/m, Kr 6.0 Nm/rad"));
        ScaleTest(speed, trial, joints, arm, Model("Prediction", null), (Vector<double>)joints.Last!, (Vector<double>)arm.Last!);
        var again = HandStiffness.ConfigureInput(sp, new JsonModel { Name = "Prediction", Params = one.JsonParams });
        Check("Params survive saving", again.JsonParams!.SequenceEqual(one.JsonParams!));
        if (args.Length > 3)
            Replay(args[3], Model);
        Console.WriteLine(_fails == 0 ? "ALL PASS" : $"{_fails} FAILED");
        return _fails;
    }

    private static string Capture(Action run)
    {
        var (log, console) = (new StringWriter(), Console.Out);
        Console.SetOut(log);
        try { run(); } finally { Console.SetOut(console); }
        return log.ToString();
    }

    /// <summary>scale:auto on artificial trials made with a known scale; republished trials; trials after the set; bad sets.</summary>
    private static void ScaleTest(Source speed, Source trial, BaseBlock joints, BaseBlock arm, JsonModel model, Vector<double> kj, Vector<double> ja)
    {
        var p = BlockParams.Parse(model.Params!);
        double[] N(string k) => BlockParams.Nums(BlockParams.Get(p, k, ""));
        var (kEmpty, krEmpty) = (7.0, 0.3);
        // the joint stiffness of the sensors at v = 5 m/s is kj; it grows with v^2
        Vector<double> At(double v) => kj * (v * v / 25);
        Vector<double> Record(int number, double code, double v, double scale, double factor = 1)
        {
            var (kt, kr) = v == 0 ? (Matrix<double>.Build.Dense(3, 3), Matrix<double>.Build.Dense(3, 3))
                : HandStiffness.Compute(BlockParams.Mat(At(v), 9), BlockParams.Mat(ja.SubVector(3, 54), 9), v, N("passive"), 0, N("grip"), N("hold"), scale, N("lever")[0]);
            var o = Vector<double>.Build.Dense(15);
            (o[0], o[1], o[2]) = (number, code, 18);
            for (int i = 0; i < 3; i++) (o[3 + i], o[9 + i]) = (factor * kt[i, i] + kEmpty, factor * kr[i, i] + krEmpty);
            return o;
        }
        (HandStiffness Block, Action<double> Hold) New()
        {
            var block = HandStiffness.ConfigureInput(null!, model);
            var now = DateTime.UtcNow;
            block.Now = () => now;
            return (block, v =>
            {
                now += TimeSpan.FromSeconds(60);
                block.Receive(joints, At(v));
                block.Receive(arm, ja);
                for (int i = 0; i < 400; i++) { now += TimeSpan.FromSeconds(0.1); block.Receive(speed, Vector<double>.Build.DenseOfArray(new[] { 5, v })); }
            });
        }
        var speeds = new[] { 3.4, 10.6, 12.7 };
        var codes = new[] { 0, 0.5, 1 };
        foreach (double truth in new[] { 0.4, 1.0, 2.5 })
        {
            var (b, hold) = New();
            var text = Capture(() =>
            {
                b.Receive(trial, Record(1, -1, 0, 1));
                for (int i = 0; i < 3; i++) { hold(speeds[i]); b.Receive(trial, Record(2 + i, codes[i], speeds[i], truth)); }
                hold(8); b.Receive(trial, Record(5, 0.3, 8, truth));
            });
            var lines = text.Trim().Split('\n');
            double got = double.Parse(lines.Single(l => l.Contains("SCALE")).Split("session ")[1].Split(',')[0], System.Globalization.CultureInfo.InvariantCulture);
            Check($"scale {truth} recovered from relaxed, medium, max", Math.Abs(got / truth - 1) < 0.015, $"(found {got}) {lines[^1].Trim()}");
            Check("  next trial predicted with it", lines[^1].Contains("factor Kt 1.0") && lines[^1].Contains("Kr 1.0"));
        }
        {
            // measured values corrected (load cell mounting) before max: the scale uses the corrected ones; no second scale later
            var (b, hold) = New();
            var text = Capture(() =>
            {
                b.Receive(trial, Record(1, -1, 0, 1));
                for (int i = 0; i < 2; i++) { hold(speeds[i]); b.Receive(trial, Record(2 + i, codes[i], speeds[i], 2.5, 0.5)); }
                hold(speeds[2]);
                b.Receive(trial, Record(1, -1, 0, 1));
                for (int i = 0; i < 3; i++) b.Receive(trial, Record(2 + i, codes[i], speeds[i], 2.5));
                for (int i = 0; i < 3; i++) { hold(speeds[i]); b.Receive(trial, Record(5 + i, codes[i], speeds[i], 1)); }
            });
            var scale = text.Split('\n').Where(l => l.Contains("SCALE")).ToList();
            Check("corrected trials used, scale set once", scale.Count == 1 && Math.Abs(double.Parse(scale[0].Split("session ")[1].Split(',')[0], System.Globalization.CultureInfo.InvariantCulture) / 2.5 - 1) < 0.015, scale.FirstOrDefault()?.Trim() ?? "");
            Check("one line per hand trial", text.Split('\n').Count(l => l.Contains("] trial ")) == 6);
        }
        {
            var (b, hold) = New();
            var text = Capture(() => { for (int i = 0; i < 3; i++) { hold(speeds[i]); b.Receive(trial, Record(1 + i, codes[i], speeds[i], 2)); } });
            Check("no empty trial: no scale", text.Contains("no scale yet") && !text.Contains("SCALE"));
            (b, hold) = New();
            text = Capture(() =>
            {
                b.Receive(trial, Record(1, -1, 0, 1));
                for (int i = 0; i < 3; i++) { hold(speeds[i]); b.Receive(trial, Record(2 + i, codes[i], speeds[i], 1, 0.02)); }
            });
            Check("scale at the limit is refused", text.Contains("no usable scale") && !text.Contains("SCALE"));
        }
    }

    private static void Replay(string folder, Func<string, double?, JsonModel> model)
    {
        List<double[]> Csv(string f) => File.ReadLines(Path.Combine(folder, f)).Where(l => l.Length > 0 && char.IsDigit(l[0]))
            .Select(l => l.Split(',').Select(x => double.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray()).ToList();
        var sp = (IServiceProvider)null!;
        var posture = ArmPosture.ConfigureInput(sp, model("WristPosture", null));
        var muscles = MuscleStiffness.ConfigureInput(sp, model("WristMuscles", null));
        var geometry = MuscleGeometry.ConfigureInput(sp, model("WristGeometry", null));
        var joints = JointStiffness.ConfigureInput(sp, model("WristJoints", null));
        var arm = ArmJacobian.ConfigureInput(sp, model("WristArm", null));
        var predict = HandStiffness.ConfigureInput(sp, model("Prediction", null));
        var (imu, speed, trial) = (new Source("IMU"), new Source("Speed"), new Source("Calibration"));
        var now = DateTime.UnixEpoch;
        predict.Now = () => now;
        foreach (var (kind, row) in Csv("imu.csv").Select(r => (0, r)).Concat(Csv("speed.csv").Select(r => (1, r))).Concat(Csv("calibration.csv").Select(r => (2, r))).OrderBy(x => x.r[0]))
        {
            now = DateTime.UnixEpoch.AddSeconds(row[0]);
            var v = Vector<double>.Build.DenseOfArray(row[1..]);
            if (kind == 0)
            {
                posture.Receive(imu, v);
                if (posture.Last is null) continue;
                geometry.Receive(posture, posture.Last);
                arm.Receive(posture, posture.Last);
                joints.Receive(geometry, geometry.Last!);
                predict.Receive(arm, arm.Last!);
            }
            else if (kind == 1)
            {
                muscles.Receive(speed, v);
                joints.Receive(muscles, muscles.Last!);
                if (joints.Last is not null) predict.Receive(joints, joints.Last);
                predict.Receive(speed, v);
            }
            else predict.Receive(trial, v);
        }
    }
}

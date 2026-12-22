using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;
using MOSAIC.Models.Elastography;

// Wrist chain (WristPosture .. Prediction) with the Params of session_calibration.json against the Python model.
//   dotnet run -- <reference.json> <session_calibration.json> <body_model_mobl_arms_wrist.json>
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
        JsonModel Model(string name, double? support = null) => new()
        {
            Name = name,
            Params = session.GetProperty(name).GetProperty("Params").EnumerateArray().Select(e => e.GetString()!)
                .Select(s => s.EndsWith("body_model_mobl_arms_wrist.json") ? args[2] : s)
                .Select(s => support is { } k && s.StartsWith("support:") ? FormattableString.Invariant($"support:{k}") : s)
                .Cast<object>().ToList(),
        };
        var sp = (IServiceProvider)null!;
        var posture = ArmPosture.ConfigureInput(sp, Model("WristPosture"));
        var muscles = MuscleStiffness.ConfigureInput(sp, Model("WristMuscles"));
        var geometry = MuscleGeometry.ConfigureInput(sp, Model("WristGeometry"));
        var joints = JointStiffness.ConfigureInput(sp, Model("WristJoints"));
        var arm = ArmJacobian.ConfigureInput(sp, Model("WristArm"));
        var body = new BodyModel(args[2]);
        Vector<double> V(params double[] v) => Vector<double>.Build.DenseOfArray(v);
        Vector<double> Link(string s) => V(body.Links[s]);
        var hand = V(BlockParams.Nums(BlockParams.Get(BlockParams.Parse(Model("WristPosture").Params!), "hand", "")));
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
        var one = HandStiffness.ConfigureInput(sp, Model("Prediction"));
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
        var again = HandStiffness.ConfigureInput(sp, new JsonModel { Name = "Prediction", Params = one.JsonParams });
        Check("Params survive saving", again.JsonParams!.SequenceEqual(one.JsonParams!));
        Console.WriteLine(_fails == 0 ? "ALL PASS" : $"{_fails} FAILED");
        return _fails;
    }
}

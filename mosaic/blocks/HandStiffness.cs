using System;
using System.Collections.Generic;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Hand stiffness at the handle from the muscles' joint stiffness: K_q = K_joint + passive + J_e^T k_s J_e (elbow
/// support), C_hand = J_arm K_q^-1 J_arm^T + C_grip, and from it the translational and rotational stiffness as the
/// calibration robot measures them (it holds the other part with its own spring). Offline comparison of 2026-12-22.
/// </summary>
/// <example>
/// <code>
/// "Prediction": { "Type": "HandStiffness", "Inputs": [ "Speed", "WristJoints", "WristArm", "Calibration" ],
///                 "Params": [ "speed:Speed", "joints:WristJoints", "arm:WristArm", "trial:Calibration",
///                             "passive:26.7;1.65;0.531", "support:0", "grip:91.5;35.4;0.0986;0.052", "hold:1000;10",
///                             "lever:0.18", "scale:auto" ] }
/// </code>
/// Inputs: speed = WaveSpeed output (last value = forearm pair, m/s; sets the pace), joints = JointStiffness output
/// (3n x 3n), arm = ArmJacobian output [x_hand, J_arm (6 x 3n)], joints in the order shoulder, elbow, (wrist); trial
/// (optional) = PerturbationCalibration trials.
/// passive: joint stiffness besides the measured muscles, Nm/rad, one per joint (same on its 3 axes). support: spring
/// under the elbow, N/m (0 = arm not supported). grip: hand on the handle, along its axis a + b v^2 (N/m), about its
/// axis c + d v^2 (Nm/rad), v = forearm speed; handle axis = robot z. hold: robot spring during the trials, N/m; Nm/rad.
/// lever: distance from the flange down to the middle of the fist, m (default 0). The robot moves and measures the flange, so
/// a turn also shifts the hand: the stiffness at the fist is taken to the flange before the comparison (since 2026-12-23).
/// scale: one number for the session on everything that comes from the sensors (K_joint, b and d of the grip; the same as
/// v^2 times this number), default 1. auto: 1 until the first set empty, relaxed, medium, max is complete, then the value
/// that fits Kt and Kr of these hand trials best (squared log errors, equal weight); it stays for the rest of the session,
/// so the trials after it test the prediction.
/// Output: [Kt, Kr, kxx, kyy, kzz, krx, kry, krz] (Kt, Kr = mean of the three). After every trial with the hand it
/// prints the prediction (mean over the trial) next to the measured stiffness (empty handle subtracted) and the factor
/// between them (1 = equal).
/// </example>
public sealed class HandStiffness : BaseBlock
{
    private const double TrialSeconds = 43, TrialCycles = 18, ScaleLimit = 10;
    private readonly string _speed, _joints, _arm, _trial;
    private readonly double[] _passive, _grip, _hold;
    private readonly double _support, _lever;
    private readonly bool _auto;
    private readonly object _lock = new();
    private readonly List<(DateTime T, Vector<double> Kj, Vector<double> Ja, double V, double Kt, double Kr)> _recent = new();
    private readonly SortedDictionary<double, Trial> _trials = new();
    private Vector<double>? _kj, _ja;
    private double _scale;
    private bool _scaleSet;

    /// <summary>Code and measured stiffness as last published, and the means of the model's inputs over the trial.</summary>
    private sealed class Trial
    {
        public double Code, Kt, Kr, V;
        public Matrix<double>? Kj, J;
    }

    /// <summary>Clock of the trial window (the tests replay a recorded session).</summary>
    internal Func<DateTime> Now { get; set; } = () => DateTime.UtcNow;

    public HandStiffness(string name, double desiredRate, string speed, string joints, string arm, string trial,
        double[] passive, double support, double[] grip, double[] hold, double? scale = 1, double lever = 0) : base(name, desiredRate)
    {
        if (scale is <= 0)
            throw new ArgumentException($"[{name}] scale: a number > 0 or auto");
        (_auto, _scale) = (scale is null, scale ?? 1);
        if (grip.Length != 4 || hold.Length != 2 || passive.Length < 2 || passive.Any(p => p <= 0))
            throw new ArgumentException($"[{name}] needs passive:<one per joint, > 0>, grip:a;b;c;d, hold:N/m;Nm/rad");
        (_speed, _joints, _arm, _trial) = (speed, joints, arm, trial);
        if (lever is < 0 or > 0.5)
            throw new ArgumentException($"[{name}] lever: flange to fist in m, 0 .. 0.5");
        (_passive, _support, _grip, _hold, _lever) = (passive, support, grip, hold, lever);
        Console.WriteLine($"[{name}] {passive.Length} joints, elbow support "
                          + (support > 0 ? $"{support:F0} N/m" : "none: keep the elbow free")
                          + FormattableString.Invariant($", fist {100 * _lever:F0} cm below the flange")
                          + (_auto ? ", scale from the first empty, relaxed, medium, max" : FormattableString.Invariant($", scale {_scale:F2}")));
    }

    public static HandStiffness ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        var p = BlockParams.Parse(m.Params ?? Array.Empty<object>());
        double[] N(string key, string fallback) => BlockParams.Nums(BlockParams.Get(p, key, fallback));
        return new HandStiffness(m.Name ?? "HandStiffness", m.DesiredRate ?? 0, BlockParams.Get(p, "speed", "Speed"),
            BlockParams.Get(p, "joints", "Joints"), BlockParams.Get(p, "arm", "Arm"),
            BlockParams.Get(p, "trial", "Calibration"), N("passive", ""), BlockParams.Num(BlockParams.Get(p, "support", "0")),
            N("grip", ""), N("hold", "1000;10"),
            BlockParams.Get(p, "scale", "1") is var s && s.Trim() == "auto" ? null : BlockParams.Num(s),
            BlockParams.Num(BlockParams.Get(p, "lever", "0")));
    }

    public override int MinInputs => 3;
    public override int MaxInputs => 4;

    protected override string JsonTypeName => "HandStiffness";

    protected override IReadOnlyList<object>? GetJsonParams()
    {
        static string J(double[] v) => string.Join(";", v.Select(BlockParams.Text));
        return new List<object>
        {
            "speed:" + _speed, "joints:" + _joints, "arm:" + _arm, "trial:" + _trial, "passive:" + J(_passive),
            "support:" + BlockParams.Text(_support), "grip:" + J(_grip), "hold:" + J(_hold),
            "lever:" + BlockParams.Text(_lever), "scale:" + (_auto ? "auto" : BlockParams.Text(_scale)),
        };
    }

    /// <summary>[kt (3x3), kr (3x3)] as the robot measures them.</summary>
    public static (Matrix<double> Kt, Matrix<double> Kr) Compute(Matrix<double> kJoint, Matrix<double> j, double v,
        double[] passive, double support, double[] grip, double[] hold, double scale = 1, double lever = 0)
    {
        var kq = scale * kJoint;
        for (int i = 0; i < kq.RowCount; i++)
            kq[i, i] += passive[i / 3];
        if (support > 0)
        {
            // hand - elbow from the elbow columns of J_arm (e x r), hand - shoulder from the shoulder columns
            var elbow = Lever(j, 0) - Lever(j, 1);
            var je = Matrix<double>.Build.Dense(3, kq.RowCount);
            for (int a = 0; a < 3; a++)
                je.SetSubMatrix(0, 3, a, 1, ArmJacobian.Cross(Vector<double>.Build.Dense(3, i => i == a ? 1.0 : 0.0), elbow).ToColumnMatrix());
            kq += support * je.TransposeThisAndMultiply(je);
        }
        var c = j * kq.Solve(j.Transpose()) + 1e-9 * Matrix<double>.Build.DenseIdentity(6);
        c[2, 2] += 1 / (grip[0] + grip[1] * scale * v * v);
        c[5, 5] += 1 / (grip[2] + grip[3] * scale * v * v);
        var k = c.Inverse();
        k = (k + k.Transpose()) / 2;
        if (lever > 0)
        {
            // from the fist to the flange, lever above it (robot z): dx_fist = dx + dtheta x (0, 0, -lever)
            var t = Matrix<double>.Build.DenseIdentity(6);
            (t[0, 4], t[1, 3]) = (-lever, lever);
            k = t.TransposeThisAndMultiply(k) * t;
        }
        var (ktt, ktr, krr) = (k.SubMatrix(0, 3, 0, 3), k.SubMatrix(0, 3, 3, 3), k.SubMatrix(3, 3, 3, 3));
        var one = Matrix<double>.Build.DenseIdentity(3);
        return (ktt - ktr * (krr + hold[1] * one).Solve(ktr.Transpose()),
            krr - ktr.Transpose() * (ktt + hold[0] * one).Solve(ktr));
    }

    /// <summary>r (hand - joint n) from the joint's columns e x r of J_arm.</summary>
    private static Vector<double> Lever(Matrix<double> j, int n) =>
        Vector<double>.Build.DenseOfArray(new[] { -j[2, 3 * n + 1], j[2, 3 * n], -j[1, 3 * n] });

    protected override void OnReceive(object sender, object data)
    {
        if (data is not Vector<double> v)
            return;
        var source = (sender as BaseBlock)?.Name;
        Vector<double> kj, ja;
        double scale;
        lock (_lock)
        {
            if (source == _joints) { _kj = v; return; }
            if (source == _arm) { _ja = v; return; }
            if (source == _trial) { Compare(v); return; }
            if (source != _speed || v.Count == 0 || _kj is null || _ja is null)
                return;
            (kj, ja, scale) = (_kj, _ja, _scale);
        }
        int n = 3 * _passive.Length;
        if (kj.Count != n * n || ja.Count != 3 + 6 * n)
            return;
        var (kt, kr) = Compute(BlockParams.Mat(kj, n), BlockParams.Mat(ja.SubVector(3, 6 * n), n), v[^1], _passive, _support, _grip, _hold, scale, _lever);
        double t = kt.Trace() / 3, r = kr.Trace() / 3;
        lock (_lock)
        {
            var now = Now();
            _recent.Add((now, kj, ja, v[^1], t, r));
            _recent.RemoveAll(x => now - x.T > TimeSpan.FromSeconds(TrialSeconds + 5));
        }
        Publish(Vector<double>.Build.DenseOfArray(new[] { t, r, kt[0, 0], kt[1, 1], kt[2, 2], kr[0, 0], kr[1, 1], kr[2, 2] }));
    }

    /// <summary>Calibration trial [number, code, cycles, kxx, kyy, kzz, (3), krx, kry, krz, (3)], at its end; after a change of
    /// the load cell mounting all trials come again: their measured values are updated, not compared twice.</summary>
    private void Compare(Vector<double> v)
    {
        // number -1 = fit
        if (v.Count < 15 || v[0] < 0 || v[2] < 1)
            return;
        bool isNew = !_trials.TryGetValue(v[0], out var trial);
        if (isNew)
            _trials[v[0]] = trial = new Trial { Code = v[1] };
        (trial!.Kt, trial.Kr) = ((v[3] + v[4] + v[5]) / 3, (v[9] + v[10] + v[11]) / 3);
        if (!isNew || trial.Code < -0.5)
            return;
        var from = Now() - TimeSpan.FromSeconds(TrialSeconds * Math.Min(1, v[2] / TrialCycles));
        var rows = _recent.Where(x => x.T >= from).ToList();
        if (rows.Count == 0)
            return;
        int n = 3 * _passive.Length;
        trial.Kj = BlockParams.Mat(rows.Select(x => x.Kj).Aggregate((a, b) => a + b) / rows.Count, n);
        trial.J = BlockParams.Mat(rows.Select(x => x.Ja).Aggregate((a, b) => a + b).SubVector(3, 6 * n) / rows.Count, n);
        trial.V = Math.Sqrt(rows.Average(x => x.V * x.V));
        var (pt, pr, (kt, kr)) = (rows.Average(x => x.Kt), rows.Average(x => x.Kr), Measured(trial));
        Console.WriteLine(FormattableString.Invariant(
            $"[{Name}] trial {v[0]:F0} (effort {100 * v[1]:F0} %): predicted Kt {pt:F0} N/m, Kr {pr:F1} Nm/rad | measured Kt {kt:F0} N/m, Kr {kr:F1} Nm/rad")
            + (kt > 0 && kr > 0 ? FormattableString.Invariant($" | factor Kt {Factor(pt, kt):F2}, Kr {Factor(pr, kr):F2}") : ""));
        if (_auto && !_scaleSet && trial.Code > 1 - 1e-9)
            FitScale();
    }

    private static double Factor(double a, double b) => Math.Exp(Math.Abs(Math.Log(a / b)));

    /// <summary>Kt, Kr of a trial without the empty handle.</summary>
    private (double Kt, double Kr) Measured(Trial trial)
    {
        var empty = _trials.Values.Where(e => e.Code < -0.5).ToList();
        return empty.Count == 0 ? (trial.Kt, trial.Kr) : (trial.Kt - empty.Average(e => e.Kt), trial.Kr - empty.Average(e => e.Kr));
    }

    /// <summary>One scale from the hand trials so far, once: search over 1/10 .. 10 in steps of 2 %.</summary>
    private void FitScale()
    {
        var used = _trials.Where(x => x.Value.Kj is not null && Measured(x.Value) is { Kt: > 0, Kr: > 0 }).ToList();
        if (_trials.Values.All(e => e.Code > -0.5) || used.Select(x => x.Value.Code).Distinct().Count() < 3)
        {
            Console.WriteLine($"[{Name}] no scale yet: it needs empty, relaxed, medium and max, each stiffer than the empty handle; scale stays 1");
            return;
        }
        List<(double Kt, double Kr)> Errors(double scale) => used.Select(x =>
        {
            var (kt, kr) = Compute(x.Value.Kj!, x.Value.J!, x.Value.V, _passive, _support, _grip, _hold, scale, _lever);
            var m = Measured(x.Value);
            return (Math.Log(kt.Trace() / 3 / m.Kt), Math.Log(kr.Trace() / 3 / m.Kr));
        }).ToList();
        int steps = (int)Math.Round(Math.Log(ScaleLimit) / Math.Log(1.02));
        int best = Enumerable.Range(-steps, 2 * steps + 1).MinBy(i => Errors(Math.Pow(1.02, i)).Sum(e => e.Kt * e.Kt + e.Kr * e.Kr));
        if (Math.Abs(best) == steps)
        {
            Console.WriteLine($"[{Name}] no usable scale (at the limit {(best > 0 ? "10" : "0.1")}): check the sensors and the trials; scale stays 1");
            return;
        }
        (_scale, _scaleSet) = (Math.Pow(1.02, best), true);
        Console.WriteLine(FormattableString.Invariant(
            $"[{Name}] SCALE for this session {_scale:F2}, from trials {string.Join(", ", used.Select(x => x.Key))}. The trials after this one test it."));
    }
}

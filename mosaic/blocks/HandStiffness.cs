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
///                             "passive:7.33;2.48;1.24", "support:0", "grip:106;28.5;0.1;0.0753", "hold:1000;10" ] }
/// </code>
/// Inputs: speed = WaveSpeed output (last value = forearm pair, m/s; sets the pace), joints = JointStiffness output
/// (3n x 3n), arm = ArmJacobian output [x_hand, J_arm (6 x 3n)], joints in the order shoulder, elbow, (wrist); trial
/// (optional) = PerturbationCalibration trials.
/// passive: joint stiffness besides the measured muscles, Nm/rad, one per joint (same on its 3 axes). support: spring
/// under the elbow, N/m (0 = arm not supported). grip: hand on the handle, along its axis a + b v^2 (N/m), about its
/// axis c + d v^2 (Nm/rad), v = forearm speed; handle axis = robot z. hold: robot spring during the trials, N/m; Nm/rad.
/// Output: [Kt, Kr, kxx, kyy, kzz, krx, kry, krz] (Kt, Kr = mean of the three). After every trial with the hand it
/// prints the prediction (mean over the trial) next to the measured stiffness (empty handle subtracted).
/// </example>
public sealed class HandStiffness : BaseBlock
{
    private const double TrialSeconds = 43, TrialCycles = 18;
    private readonly string _speed, _joints, _arm, _trial;
    private readonly double[] _passive, _grip, _hold;
    private readonly double _support;
    private readonly object _lock = new();
    private readonly List<(DateTime T, double Kt, double Kr)> _recent = new();
    private readonly List<(double Kt, double Kr)> _empty = new();
    private Vector<double>? _kj, _ja;
    private double _lastTrial;

    public HandStiffness(string name, double desiredRate, string speed, string joints, string arm, string trial,
        double[] passive, double support, double[] grip, double[] hold) : base(name, desiredRate)
    {
        if (grip.Length != 4 || hold.Length != 2 || passive.Length < 2 || passive.Any(p => p <= 0))
            throw new ArgumentException($"[{name}] needs passive:<one per joint, > 0>, grip:a;b;c;d, hold:N/m;Nm/rad");
        (_speed, _joints, _arm, _trial) = (speed, joints, arm, trial);
        (_passive, _support, _grip, _hold) = (passive, support, grip, hold);
        Console.WriteLine($"[{name}] {passive.Length} joints, elbow support "
                          + (support > 0 ? $"{support:F0} N/m" : "none: keep the elbow free"));
    }

    public static HandStiffness ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        var p = BlockParams.Parse(m.Params ?? Array.Empty<object>());
        double[] N(string key, string fallback) => BlockParams.Nums(BlockParams.Get(p, key, fallback));
        return new HandStiffness(m.Name ?? "HandStiffness", m.DesiredRate ?? 0, BlockParams.Get(p, "speed", "Speed"),
            BlockParams.Get(p, "joints", "Joints"), BlockParams.Get(p, "arm", "Arm"),
            BlockParams.Get(p, "trial", "Calibration"), N("passive", ""), BlockParams.Num(BlockParams.Get(p, "support", "0")),
            N("grip", ""), N("hold", "1000;10"));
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
        };
    }

    /// <summary>[kt (3x3), kr (3x3)] as the robot measures them.</summary>
    public static (Matrix<double> Kt, Matrix<double> Kr) Compute(Matrix<double> kJoint, Matrix<double> j, double v,
        double[] passive, double support, double[] grip, double[] hold)
    {
        var kq = kJoint.Clone();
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
        c[2, 2] += 1 / (grip[0] + grip[1] * v * v);
        c[5, 5] += 1 / (grip[2] + grip[3] * v * v);
        var k = c.Inverse();
        k = (k + k.Transpose()) / 2;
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
        lock (_lock)
        {
            if (source == _joints) { _kj = v; return; }
            if (source == _arm) { _ja = v; return; }
            if (source == _trial) { Compare(v); return; }
            if (source != _speed || v.Count == 0 || _kj is null || _ja is null)
                return;
            (kj, ja) = (_kj, _ja);
        }
        int n = 3 * _passive.Length;
        if (kj.Count != n * n || ja.Count != 3 + 6 * n)
            return;
        var (kt, kr) = Compute(BlockParams.Mat(kj, n), BlockParams.Mat(ja.SubVector(3, 6 * n), n), v[^1], _passive, _support, _grip, _hold);
        double t = kt.Trace() / 3, r = kr.Trace() / 3;
        lock (_lock)
        {
            var now = DateTime.UtcNow;
            _recent.Add((now, t, r));
            _recent.RemoveAll(x => now - x.T > TimeSpan.FromSeconds(TrialSeconds + 5));
        }
        Publish(Vector<double>.Build.DenseOfArray(new[] { t, r, kt[0, 0], kt[1, 1], kt[2, 2], kr[0, 0], kr[1, 1], kr[2, 2] }));
    }

    /// <summary>Calibration trial [number, code, cycles, kxx, kyy, kzz, (3), krx, kry, krz, (3)], at its end.</summary>
    private void Compare(Vector<double> v)
    {
        // number -1 = fit; a trial the calibration identifies again is not compared twice
        if (v.Count < 15 || v[0] <= _lastTrial || v[2] < 1)
            return;
        _lastTrial = v[0];
        double kt = (v[3] + v[4] + v[5]) / 3, kr = (v[9] + v[10] + v[11]) / 3;
        if (v[1] < -0.5)
        {
            _empty.Add((kt, kr));
            return;
        }
        if (_empty.Count > 0)
            (kt, kr) = (kt - _empty.Average(e => e.Kt), kr - _empty.Average(e => e.Kr));
        var from = DateTime.UtcNow - TimeSpan.FromSeconds(TrialSeconds * Math.Min(1, v[2] / TrialCycles));
        var rows = _recent.Where(x => x.T >= from).ToList();
        if (rows.Count == 0)
            return;
        Console.WriteLine(FormattableString.Invariant(
            $"[{Name}] trial {v[0]:F0} (effort {100 * v[1]:F0} %): predicted Kt {rows.Average(x => x.Kt):F0} N/m, Kr {rows.Average(x => x.Kr):F1} Nm/rad | measured Kt {kt:F0} N/m, Kr {kr:F1} Nm/rad"));
    }
}

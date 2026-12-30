using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;
using Mat = MathNet.Numerics.LinearAlgebra.Matrix<double>;
using Vec = MathNet.Numerics.LinearAlgebra.Vector<double>;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Projection model: stiffness of the operator's hand from the delays of the two sensor pairs and the posture of the arm.
///   wave speed v = distance / delay  ->  muscles k = c rho v^2 PCSA / l0  ->  joints K_j = J_m^T diag(k) J_m + K_passive
///   ->  hand K_c = (J K_j^-1 J^T + C_grip)^-1  ->  Kt, Kr at the flange, as the robot measures them.
/// Inputs in this order: delays (samples), IMU quaternions (upper arm, forearm), trials of the perturbation.
///   With the trials it calibrates: scale of the muscle stiffness, and Kt, Kr of the relaxed and the tense arm -> session file.
///   Without them (teleoperation) it reads this file.
/// Params: body model file, session file. Output in N/m and Nm/rad: [Kt, Kr, kxx, kyy, kzz, krx, kry, krz, Kt_cmd, Kr_cmd];
///   the last two are the commands for the slave: relaxed..max of the operator on the range of the slave.
/// </summary>
public sealed class ProjectionModel : BaseBlock
{
    // Sensors. Order of the pairs everywhere: biceps, forearm
    private static readonly int[] DelayIndex = { 0, 3 };                     // place of the two delays in the input
    private const double SensorDistance = 0.02, SampleRate = 3180;           // m, 1/s
    private const double MinDelay = 3, MaxDelay = 36;                        // samples; shorter: not a wave, longer: cut
    private const int ImuValues = 8, TrialValues = 15;                       // length of the other two inputs
    // Muscles and joints (fitted on the 26 trials of 21 and 22 December)
    private const double TissueDensity = 1060, Cm2 = 1e-4;                   // rho, kg/m^3; m^2
    private static readonly double[] MuscleFactor = { 8.3183, 28.9303 };     // c
    private static readonly double[] PassiveStiffness = { 26.6741, 1.6461, 0.5314 };  // Nm/rad: shoulder, elbow, wrist
    // Grip of the hand on the handle, along and about its axis (z): constant part + part that grows with v^2 of the forearm
    private const double GripKt = 91.4749, GripKtPerV2 = 35.4094;            // N/m, N/m per (m/s)^2
    private const double GripKr = 0.0986, GripKrPerV2 = 0.052;               // Nm/rad, Nm/rad per (m/s)^2
    private static readonly Vec Handle = V(0.005, -0.0687, 0.0122);          // m, from the wrist, in the forearm frame
    // Robot during the perturbation
    private const double Lever = 0.18;                                       // m, from the flange down to the fist
    private const double RobotKt = 1000, RobotKr = 10;                       // N/m, Nm/rad, holds the other directions
    // Range of the slave: relaxed arm = min, maximum effort = max
    private const double SlaveKtMin = 500, SlaveKtMax = 1000;                // N/m
    private const double SlaveKrMin = 20, SlaveKrMax = 40;                   // Nm/rad
    // Posture: angles of the upper arm (from hanging down, forward) and of the elbow
    private const double DefaultAngle = Math.PI / 2;                         // rad, both, until the IMUs send
    private const double MinGravity = 0.34;                                  // share in the bending plane, below: IMU too flat
    private const double QuaternionTolerance = 0.1;
    private static readonly Mat Torso = Mat.Build.DenseOfArray(new double[,] { { -1, 0, 0 }, { 0, 0, 1 }, { 0, 1, 0 } });
    // Trials and the scale of the session
    private const double TrialSeconds = 43, TrialCycles = 18;                // of a complete trial
    private const double Empty = -1, Relaxed = 0, Max = 1;                   // effort codes; medium 0.5
    private const double ScaleStep = 1.02, ScaleLimit = 10;                  // search from 1/10 to 10 in steps of 2 %
    private const double Tiny = 1e-9;                                        // keeps the compliance invertible

    // Body model file: names as in the file; points and links in m, in the frame of their segment
    private sealed record Point(string segment, double[] p);
    private sealed record Muscle(string name, int pair, double pcsa_cm2, double lopt_m, Point[] path);
    private sealed record Body(string[] segments, Dictionary<string, double[]> links, Muscle[] muscles);
    private sealed record State(double UpperArm, double Elbow, double BicepsV2, double ForearmV2);  // rad, (m/s)^2
    private sealed record Trial(double Effort, double Kt, double Kr, State? Mean);
    private sealed record Session(double Scale, double KtRelaxed, double KtMax, double KrRelaxed, double KrMax);

    private readonly string _bodyFile, _sessionFile;
    private readonly Body _body;
    private readonly object _lock = new();
    private readonly double[] _v = { double.NaN, double.NaN };               // m/s
    private readonly List<(DateTime Time, State X, double Kt, double Kr)> _recent = new();
    private readonly SortedDictionary<double, Trial> _trials = new();
    private double _angleUpperArm = DefaultAngle, _angleElbow = DefaultAngle;
    private Session? _session;                                               // null: not calibrated yet, scale 1
    internal Func<DateTime> Now = () => DateTime.UtcNow;                     // the tests replay recorded sessions

    public ProjectionModel(string name, double desiredRate, string bodyFile, string sessionFile, bool calibrate) : base(name, desiredRate)
    {
        (_bodyFile, _sessionFile) = (bodyFile, sessionFile);
        _body = JsonSerializer.Deserialize<Body>(File.ReadAllText(bodyFile))!;
        if (calibrate) return;
        _session = JsonSerializer.Deserialize<Session>(File.ReadAllText(sessionFile))!;
        Print($"session file of {File.GetLastWriteTime(sessionFile):dd.MM. HH:mm}, scale {_session.Scale:F2}");
    }

    public static ProjectionModel ConfigureInput(IServiceProvider sp, JsonModel m) =>
        new(m.Name ?? "Projection", m.DesiredRate ?? 0, m.Params![0].ToString()!, m.Params[1].ToString()!, m.Inputs!.Count > 2);

    public override int MaxInputs => 3;
    protected override IReadOnlyList<object> GetJsonParams() => new object[] { _bodyFile, _sessionFile };

    protected override void OnReceive(object sender, object data)
    {
        if (data is not Vec x || Inputs is null) return;
        int input = Inputs.ToList().IndexOf(((BaseBlock)sender).Name);
        lock (_lock)
        {
            if (input == 0 && x.Count > DelayIndex.Max()) OnDelays(x);
            if (input == 1 && x.Count >= ImuValues) OnImu(x);
            if (input == 2 && x.Count >= TrialValues) OnTrial(x);
        }
    }

    private void OnDelays(Vec x)
    {
        for (int i = 0; i < 2; i++)
            if (Math.Abs(x[DelayIndex[i]]) >= MinDelay)                      // else the last speed stays
                _v[i] = SensorDistance * SampleRate / Math.Min(Math.Abs(x[DelayIndex[i]]), MaxDelay);
        if (_v.Any(double.IsNaN)) return;                                    // no speed yet
        var state = new State(_angleUpperArm, _angleElbow, _v[0] * _v[0], _v[1] * _v[1]);
        var (Kt, Kr) = Stiffness(state, _session?.Scale ?? 1);
        double Kt_cmd = SlaveKtMin, Kr_cmd = SlaveKrMin;
        if (_session is { } c)
        {
            Kt_cmd += (SlaveKtMax - SlaveKtMin) * Math.Clamp((Mean(Kt) - c.KtRelaxed) / (c.KtMax - c.KtRelaxed), 0, 1);
            Kr_cmd += (SlaveKrMax - SlaveKrMin) * Math.Clamp((Mean(Kr) - c.KrRelaxed) / (c.KrMax - c.KrRelaxed), 0, 1);
        }
        _recent.Add((Now(), state, Mean(Kt), Mean(Kr)));
        _recent.RemoveAll(r => Now() - r.Time > TimeSpan.FromSeconds(TrialSeconds));
        Publish(V(Mean(Kt), Mean(Kr), Kt[0, 0], Kt[1, 1], Kt[2, 2], Kr[0, 0], Kr[1, 1], Kr[2, 2], Kt_cmd, Kr_cmd));
    }

    /// <summary>Angle of each bone from gravity in the IMU's own axes, so the compass is not needed.</summary>
    private void OnImu(Vec q)
    {
        var angle = new double[2];
        for (int i = 0; i < 2; i++)
        {
            var (w, x, y, z) = (q[4 * i], q[4 * i + 1], q[4 * i + 2], q[4 * i + 3]);
            double n2 = w * w + x * x + y * y + z * z, upX = 2 * (x * z - w * y) / n2, upY = 2 * (y * z + w * x) / n2;
            if (Math.Abs(Math.Sqrt(n2) - 1) > QuaternionTolerance || Math.Sqrt(upX * upX + upY * upY) < MinGravity) return;
            angle[i] = Math.Atan2(-upY, -upX);
        }
        (_angleUpperArm, _angleElbow) = (angle[0], Math.IEEERemainder(angle[1] - angle[0], 2 * Math.PI));
    }

    /// <summary>The model: Kt and Kr (3x3) at the flange.</summary>
    private (Mat Kt, Mat Kr) Stiffness(State s, double scale)
    {
        // Centres of the joints and frames of the segments; the hand is in line with the forearm
        Mat upperArm = Torso * RotZ(s.UpperArm), forearm = Torso * RotZ(s.UpperArm + s.Elbow);
        Vec shoulder = V(0, 0, 0), elbow = upperArm * V(_body.links["upper_arm"]);
        Vec wrist = elbow + forearm * V(_body.links["forearm"]), hand = wrist + forearm * Handle;
        var joint = new[] { shoulder, elbow, wrist };
        var R = new[] { Torso, upperArm, forearm, forearm };
        int Segment(Point p) => Array.IndexOf(_body.segments, p.segment);    // 0 torso, 1 upper arm, 2 forearm, 3 hand
        Vec Place(Point p) => joint[Math.Max(Segment(p) - 1, 0)] + R[Segment(p)] * V(p.p);

        // Arm Jacobian J: every joint turns about the three axes x, y, z
        var (J, I) = (Mat.Build.Dense(6, 9), Mat.Build.DenseIdentity(3));
        for (int j = 0; j < 3; j++)
        {
            J.SetSubMatrix(0, 3 * j, Skew(hand - joint[j]).Transpose());
            J.SetSubMatrix(3, 3 * j, I);
        }

        // Muscle stiffness k and muscle Jacobian J_m: the moment arm where a muscle crosses a joint
        var (k, J_m) = (Vec.Build.Dense(_body.muscles.Length), Mat.Build.Dense(_body.muscles.Length, 9));
        for (int i = 0; i < k.Count; i++)
        {
            var (m, path) = (_body.muscles[i], _body.muscles[i].path);
            double v2 = m.pair == 0 ? s.BicepsV2 : s.ForearmV2, pcsa = m.pcsa_cm2 * Cm2;
            k[i] = scale * MuscleFactor[m.pair] * TissueDensity * v2 * pcsa / m.lopt_m;
            for (int j = 0; j < 3; j++)
            {
                bool Moves(int n) => Segment(path[n]) > j;                   // this point is on the moving side of joint j
                int n = Enumerable.Range(0, path.Length - 1).FirstOrDefault(n => Moves(n) != Moves(n + 1), -1);
                if (n < 0) continue;                                         // the muscle does not cross this joint
                Vec far = Place(path[Moves(n) ? n : n + 1]), near = Place(path[Moves(n) ? n + 1 : n]);
                J_m.SetSubMatrix(i, 3 * j, (Skew(far - joint[j]) * (near - far).Normalize(2)).ToRowMatrix());
            }
        }

        // Joints, then hand
        var K_passive = Mat.Build.Diagonal(9, 9, i => PassiveStiffness[i / 3]);
        var K_j = J_m.Transpose() * Mat.Build.DiagonalOfDiagonalVector(k) * J_m + K_passive;
        var C = J * K_j.Solve(J.Transpose()) + Tiny * Mat.Build.DenseIdentity(6);
        C[2, 2] += 1 / (GripKt + GripKtPerV2 * scale * s.ForearmV2);
        C[5, 5] += 1 / (GripKr + GripKrPerV2 * scale * s.ForearmV2);

        // From the fist to the flange; while the robot moves in one direction, its springs hold the others
        var T = Mat.Build.DenseIdentity(6);
        T.SetSubMatrix(0, 3, Skew(V(0, 0, -Lever)).Transpose());
        var K_c = T.Transpose() * C.Inverse() * T;
        Mat Ktt = K_c.SubMatrix(0, 3, 0, 3), Ktr = K_c.SubMatrix(0, 3, 3, 3), Krr = K_c.SubMatrix(3, 3, 3, 3);
        return (Ktt - Ktr * (Krr + RobotKr * I).Solve(Ktr.Transpose()), Krr - Ktr.Transpose() * (Ktt + RobotKt * I).Solve(Ktr));
    }

    /// <summary>Trial [number, effort, cycles, kxx, kyy, kzz, (3), krx, kry, krz, (3)]; a corrected trial comes again.</summary>
    private void OnTrial(Vec x)
    {
        if (x[0] < 0 || x[2] < 1) return;                                    // not a trial, or stopped before its first cycle
        double Kt = (x[3] + x[4] + x[5]) / 3, Kr = (x[9] + x[10] + x[11]) / 3;
        if (_trials.TryGetValue(x[0], out var old)) { _trials[x[0]] = old with { Kt = Kt, Kr = Kr }; return; }
        var start = Now() - TimeSpan.FromSeconds(TrialSeconds * Math.Min(1, x[2] / TrialCycles));
        var rows = _recent.Where(r => r.Time >= start).ToList();
        State? mean = rows.Count == 0 ? null : new State(rows.Average(r => r.X.UpperArm), rows.Average(r => r.X.Elbow),
            rows.Average(r => r.X.BicepsV2), rows.Average(r => r.X.ForearmV2));
        var trial = _trials[x[0]] = new Trial(x[1], Kt, Kr, mean);
        if (trial.Effort == Empty || mean is null) return;
        var robot = Measured(trial);
        Print($"trial {x[0]:F0}, effort {x[1]:P0}: model Kt {rows.Average(r => r.Kt):F0} N/m, Kr {rows.Average(r => r.Kr):F1} Nm/rad");
        Print($"trial {x[0]:F0}, robot without the empty handle: Kt {robot.Kt:F0} N/m, Kr {robot.Kr:F1} Nm/rad");
        if (_session is null && trial.Effort == Max) Calibrate();
    }

    /// <summary>Measured stiffness without the empty handle.</summary>
    private (double Kt, double Kr) Measured(Trial t)
    {
        var empty = _trials.Values.Where(e => e.Effort == Empty).ToList();
        return empty.Count == 0 ? (t.Kt, t.Kr) : (t.Kt - empty.Average(e => e.Kt), t.Kr - empty.Average(e => e.Kr));
    }

    /// <summary>The scale with the smallest squared log errors of Kt and Kr over relaxed, medium and max; the range of the arm.</summary>
    private void Calibrate()
    {
        var used = _trials.Values.Where(t => t.Effort != Empty && t.Mean is not null && Measured(t) is { Kt: > 0, Kr: > 0 }).ToList();
        if (_trials.Values.All(t => t.Effort != Empty) || used.Select(t => t.Effort).Distinct().Count() < 3)
        {
            Print($"not calibrated: it needs empty, relaxed, medium and max, each stiffer than the empty handle");
            return;
        }
        double Error(double scale) => used.Sum(t =>
        {
            var (model, robot) = (Stiffness(t.Mean!, scale), Measured(t));
            return Math.Pow(Math.Log(Mean(model.Kt) / robot.Kt), 2) + Math.Pow(Math.Log(Mean(model.Kr) / robot.Kr), 2);
        });
        int n = (int)Math.Round(Math.Log(ScaleLimit) / Math.Log(ScaleStep));
        int best = Enumerable.Range(-n, 2 * n + 1).MinBy(i => Error(Math.Pow(ScaleStep, i)));
        double scale = Math.Pow(ScaleStep, best);
        var relaxed = Stiffness(used.Last(t => t.Effort == Relaxed).Mean!, scale);
        var max = Stiffness(used.Last(t => t.Effort == Max).Mean!, scale);
        var found = new Session(scale, Mean(relaxed.Kt), Mean(max.Kt), Mean(relaxed.Kr), Mean(max.Kr));
        if (Math.Abs(best) == n || found.KtMax <= found.KtRelaxed || found.KrMax <= found.KrRelaxed)
        {
            Print($"not calibrated: scale at the limit, or max not stiffer than relaxed; check the sensors");
            return;
        }
        _session = found;
        File.WriteAllText(_sessionFile, JsonSerializer.Serialize(found));
        Print($"SCALE {scale:F2}; relaxed..max Kt {found.KtRelaxed:F0}..{found.KtMax:F0}, Kr {found.KrRelaxed:F1}..{found.KrMax:F1}");
    }

    private void Print(FormattableString s) => Console.WriteLine($"[{Name}] " + s.ToString(CultureInfo.InvariantCulture));
    private static double Mean(Mat K) => K.Trace() / 3;
    private static Vec V(params double[] x) => Vec.Build.DenseOfArray(x);
    private static Mat Skew(Vec a) =>                                        // Skew(a) b = a x b
        Mat.Build.DenseOfArray(new[,] { { 0, -a[2], a[1] }, { a[2], 0, -a[0] }, { -a[1], a[0], 0 } });
    private static Mat RotZ(double a) =>
        Mat.Build.DenseOfArray(new[,] { { Math.Cos(a), -Math.Sin(a), 0 }, { Math.Sin(a), Math.Cos(a), 0 }, { 0, 0, 1 } });
}

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Hand stiffness measured by the robot, taken to the joints: K_q = J_arm^T K6 J_arm (Sierotowicz and Castellini 2023,
/// eq. 8; tau = J_arm^T w, w = K6 dx). J_arm has rank 5 for two 3-axis joints, so no inverse is used.
/// </summary>
/// <example>
/// <code>
/// "JointFromRobot": { "Type": "RobotToJoint", "Inputs": [ "Arm", "Calibration" ],
///                     "Params": [ "", "jacobian:Arm", "stiffness:Calibration" ] }
/// </code>
/// Params[0]: file with the hand stiffness at the hand point in the robot base frame: "k6" (6 x 6, [f; tau] per
/// [dx; dtheta]) or "kt" and "kr" (3 x 3 each, K6 = blockdiag(kt, kr)); "" when it comes only from the stiffness input.
/// Inputs: jacobian = ArmJacobian output [x_hand, J_arm (6 x 3n)]; stiffness (optional) = 36 values (K6, row-major),
/// or a PerturbationCalibration trial [trial, code, cycles, kxx, kyy, kzz, kxy, kxz, kyz, krxx, kryy, krzz, krxy, krxz,
/// kryz] (K6 = blockdiag; trials of the empty handle (code below -0.5) and trials without a stiffness are skipped).
/// Output: [trial, code, K_q (3n x 3n, row-major, Nm/rad)], same joint columns as JointStiffness; trial and code 0
/// for K6 from the file or the 36-value input. With the file it follows every J_arm; with the calibration input it is
/// published once per trial, at the latest J_arm (the posture at the end of the trial).
/// </example>
public sealed class RobotToJoint : BaseBlock
{
    private readonly string _path, _jacobianName, _stiffnessName;
    private readonly object _lock = new();
    private Matrix<double>? _k6;
    private double _trial, _code;

    public RobotToJoint(string name, double desiredRate, string path, string jacobianName, string stiffnessName)
        : base(name, desiredRate)
    {
        _path = path;
        _jacobianName = jacobianName;
        _stiffnessName = stiffnessName;
        if (path.Length > 0)
            _k6 = Load(path);
    }

    public static RobotToJoint ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        if (m.Params is null || m.Params.Count < 1)
            throw new ArgumentException($"[RobotToJoint] '{m.Name}' requires Params[0] = hand stiffness file (or \"\").");
        string path = m.Params[0]?.ToString() ?? "";
        var p = BlockParams.Parse(m.Params.Skip(1));
        return new RobotToJoint(m.Name ?? "RobotToJoint", m.DesiredRate ?? 0, path,
            BlockParams.Get(p, "jacobian", "Arm"), BlockParams.Get(p, "stiffness", "Calibration"));
    }

    public override int MaxInputs => 2;

    protected override string JsonTypeName => "RobotToJoint";

    protected override IReadOnlyList<object>? GetJsonParams() =>
        new List<object> { _path, "jacobian:" + _jacobianName, "stiffness:" + _stiffnessName };

    /// <summary>K6 from a file with "k6" or "kt" + "kr".</summary>
    public static Matrix<double> Load(string path)
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(path));
        var root = doc.RootElement;
        static double[,] Read(JsonElement e) => To2D(e.EnumerateArray().Select(r => r.EnumerateArray().Select(v => v.GetDouble()).ToArray()).ToArray());
        if (root.TryGetProperty("k6", out var k6))
            return Matrix<double>.Build.DenseOfArray(Read(k6));
        var k = Matrix<double>.Build.Dense(6, 6);
        k.SetSubMatrix(0, 0, Matrix<double>.Build.DenseOfArray(Read(root.GetProperty("kt"))));
        k.SetSubMatrix(3, 3, Matrix<double>.Build.DenseOfArray(Read(root.GetProperty("kr"))));
        return k;
    }

    private static double[,] To2D(double[][] rows)
    {
        var a = new double[rows.Length, rows[0].Length];
        for (int i = 0; i < rows.Length; i++)
            for (int j = 0; j < rows[i].Length; j++)
                a[i, j] = rows[i][j];
        return a;
    }

    public static Matrix<double> Compute(Matrix<double> jArm, Matrix<double> k6) => jArm.TransposeThisAndMultiply(k6 * jArm);

    /// <summary>K6 = blockdiag(kt, kr) of a calibration trial vector, null for the empty handle or no stiffness.</summary>
    public static Matrix<double>? FromTrial(Vector<double> v)
    {
        if (v.Count < 15 || v[1] < -0.5)
            return null;
        static Matrix<double> Sym(Vector<double> v, int i) => Matrix<double>.Build.DenseOfArray(new[,]
        {
            { v[i], v[i + 3], v[i + 4] }, { v[i + 3], v[i + 1], v[i + 5] }, { v[i + 4], v[i + 5], v[i + 2] },
        });
        var kt = Sym(v, 3);
        var kr = Sym(v, 9);
        if (kt.FrobeniusNorm() == 0 || kr.FrobeniusNorm() == 0)
            return null;
        var k = Matrix<double>.Build.Dense(6, 6);
        k.SetSubMatrix(0, 0, kt);
        k.SetSubMatrix(3, 3, kr);
        return k;
    }

    private Matrix<double>? _jArm;

    protected override void OnReceive(object sender, object data)
    {
        if (data is not Vector<double> v)
            return;
        var source = (sender as BaseBlock)?.Name;
        Matrix<double> k6, jArm;
        double trial, code;
        lock (_lock)
        {
            if (source == _stiffnessName)
            {
                if (v.Count == 36)
                {
                    _k6 = BlockParams.Mat(v, 6);
                    (_trial, _code) = (0, 0);
                    return;
                }
                if (FromTrial(v) is not { } kTrial || _jArm is null)
                    return;
                (k6, jArm, trial, code) = (kTrial, _jArm, v[0], v[1]);  // one output per trial
            }
            else if (source == _jacobianName && v.Count >= 3 + 6 && (v.Count - 3) % 6 == 0)
            {
                _jArm = BlockParams.Mat(v.SubVector(3, v.Count - 3), (v.Count - 3) / 6);
                if (_k6 is null)
                    return;  // calibration trials only: wait for the next trial
                (k6, jArm, trial, code) = (_k6, _jArm, _trial, _code);
            }
            else
                return;
        }
        Publish(Vector<double>.Build.DenseOfEnumerable(new[] { trial, code }.Concat(BlockParams.Flat(Compute(jArm, k6)))));
    }
}

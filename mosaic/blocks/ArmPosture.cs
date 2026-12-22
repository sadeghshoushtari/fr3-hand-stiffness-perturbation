using System;
using System.Collections.Generic;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Arm posture from the two IMUs without the compass, in the BodyRig output format, for MuscleGeometry and ArmJacobian.
/// Only gravity in each IMU's own axes is used (<see cref="ArmModel.BoneAngle"/>, the 2026-12-02 method): the upper arm
/// is raised forward by its bone angle, the elbow bends by the forearm's bone angle minus the upper arm's, in the
/// plane facing the robot. The segment frames are the body model's (MoBL-ARMS: x forward, y up along the bone, z to the
/// right in the reference pose), expressed in the robot base frame with the operator facing the robot (forward = robot
/// -x, up = robot +z, right = robot +y); the shoulder centre is the origin.
/// </summary>
/// <example>
/// <code>
/// "Posture": { "Type": "ArmPosture", "Inputs": [ "IMU" ], "Params": [ "/home/.../body_model.json", "posture:90;90" ] }
/// </code>
/// Input: Vector of 8 values, the quaternions (w, x, y, z) of the upper-arm IMU and the forearm IMU, each strapped with
/// its x axis along the bone towards the hand and its -y axis facing forward. An IMU that lies too flat to read
/// (<see cref="ArmModel.CanRead"/>) keeps the last posture. Without IMU data the posture of "posture:upper arm;elbow"
/// (deg, default 90;90) is published once per second, so a pipeline without IMUs still runs.
/// Params[0]: body model file (link vectors "links"). "hand:x;y;z" (m, forearm frame, optional): adds the hand as a third
/// segment in line with the forearm, p = the middle of the handle, for a chain with a wrist.
/// Output: [w, x, y, z, px, py, pz] for the upper arm and the forearm (p = distal end: elbow, wrist), then the upper-arm
/// and elbow angles (deg); with "hand" its 7 values stand before the angles.
/// </example>
public sealed class ArmPosture : BaseBlock
{
    private readonly string _modelPath;
    private readonly double[] _sessionDeg;
    private readonly Vector<double> _linkUa, _linkFa;
    private readonly Vector<double>? _hand;
    private readonly object _lock = new();
    private double _upperArm, _elbow;
    private bool _fromImu;
    private DateTime _lastSession = DateTime.MinValue;

    /// <summary>Torso (MoBL axes as columns) in the robot base frame: forward = -x, up = +z, right = +y.</summary>
    public static readonly Matrix<double> Torso = Matrix<double>.Build.DenseOfArray(ArmModel.SessionTorso);

    public ArmPosture(string name, double desiredRate, string modelPath, double[] sessionDeg, double[]? hand = null)
        : base(name, desiredRate)
    {
        _hand = hand is null ? null : Vector<double>.Build.DenseOfArray(hand);
        _modelPath = modelPath;
        _sessionDeg = sessionDeg;
        var body = new BodyModel(modelPath);
        if (!body.Links.TryGetValue("upper_arm", out var ua) || !body.Links.TryGetValue("forearm", out var fa))
            throw new ArgumentException($"[{name}] {modelPath} has no links.upper_arm / links.forearm");
        _linkUa = Vector<double>.Build.DenseOfArray(ua);
        _linkFa = Vector<double>.Build.DenseOfArray(fa);
        _upperArm = sessionDeg[0] * Math.PI / 180;
        _elbow = sessionDeg[1] * Math.PI / 180;
    }

    public static ArmPosture ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        if (m.Params is null || m.Params.Count < 1)
            throw new ArgumentException($"[ArmPosture] '{m.Name}' requires Params[0] = body model file.");
        var p = BlockParams.Parse(m.Params.Skip(1));
        var deg = BlockParams.Nums(BlockParams.Get(p, "posture", "90;90"));
        if (deg.Length != 2)
            throw new ArgumentException("[ArmPosture] posture needs upper arm;elbow in deg");
        var hand = BlockParams.Nums(BlockParams.Get(p, "hand", ""));
        if (hand.Length != 0 && hand.Length != 3)
            throw new ArgumentException("[ArmPosture] hand needs x;y;z in m");
        return new ArmPosture(m.Name ?? "ArmPosture", m.DesiredRate ?? 0, m.Params[0]?.ToString() ?? "", deg,
            hand.Length == 3 ? hand : null);
    }

    protected override string JsonTypeName => "ArmPosture";

    protected override IReadOnlyList<object>? GetJsonParams() =>
        new List<object> { _modelPath, "posture:" + string.Join(";", _sessionDeg.Select(BlockParams.Text)) }
            .Concat(_hand is null ? Array.Empty<object>() : new object[] { "hand:" + string.Join(";", _hand.Select(BlockParams.Text)) })
            .ToList();

    /// <summary>Rotation about z by a (rad).</summary>
    private static Matrix<double> RotZ(double a) => Matrix<double>.Build.DenseOfArray(new[,]
        { { Math.Cos(a), -Math.Sin(a), 0 }, { Math.Sin(a), Math.Cos(a), 0 }, { 0, 0, 1 } });

    /// <summary>BodyRig-format posture for upper-arm angle t and elbow angle e (rad).</summary>
    public static Vector<double> Compute(double t, double e, Vector<double> linkUa, Vector<double> linkFa,
        Vector<double>? hand = null)
    {
        var rUa = Torso * RotZ(t);
        var rFa = Torso * RotZ(t + e);
        var elbow = rUa * linkUa;
        var wrist = elbow + rFa * linkFa;
        return Vector<double>.Build.DenseOfEnumerable(
            Quaternion(rUa).Concat(elbow).Concat(Quaternion(rFa)).Concat(wrist)
                .Concat(hand is null ? Array.Empty<double>() : Quaternion(rFa).Concat(wrist + rFa * hand))
                .Concat(new[] { t * 180 / Math.PI, e * 180 / Math.PI }));
    }

    /// <summary>Rotation matrix -> quaternion (w, x, y, z), w >= 0.</summary>
    public static double[] Quaternion(Matrix<double> r)
    {
        double tr = r[0, 0] + r[1, 1] + r[2, 2];
        double w, x, y, z;
        if (tr > 0)
        {
            double s = 2 * Math.Sqrt(1 + tr);
            (w, x, y, z) = (s / 4, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s);
        }
        else if (r[0, 0] > r[1, 1] && r[0, 0] > r[2, 2])
        {
            double s = 2 * Math.Sqrt(1 + r[0, 0] - r[1, 1] - r[2, 2]);
            (w, x, y, z) = ((r[2, 1] - r[1, 2]) / s, s / 4, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s);
        }
        else if (r[1, 1] > r[2, 2])
        {
            double s = 2 * Math.Sqrt(1 + r[1, 1] - r[0, 0] - r[2, 2]);
            (w, x, y, z) = ((r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, s / 4, (r[1, 2] + r[2, 1]) / s);
        }
        else
        {
            double s = 2 * Math.Sqrt(1 + r[2, 2] - r[0, 0] - r[1, 1]);
            (w, x, y, z) = ((r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, s / 4);
        }
        return w < 0 ? new[] { -w, -x, -y, -z } : new[] { w, x, y, z };
    }

    protected override void OnReceive(object sender, object data)
    {
        Vector<double> output;
        lock (_lock)
        {
            if (data is Vector<double> q && q.Count >= 8)
            {
                var v = q.ToArray();
                double n1 = Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2] + v[3] * v[3]);
                double n2 = Math.Sqrt(v[4] * v[4] + v[5] * v[5] + v[6] * v[6] + v[7] * v[7]);
                if (Math.Abs(n1 - 1) > 0.1 || Math.Abs(n2 - 1) > 0.1)
                    return;  // not a valid orientation (IMU not running yet)
                if (ArmModel.CanRead(v[..4]) && ArmModel.CanRead(v[4..8]))
                {
                    _upperArm = ArmModel.BoneAngle(v[..4]);
                    _elbow = Math.IEEERemainder(ArmModel.BoneAngle(v[4..8]) - _upperArm, 2 * Math.PI);
                }
                _fromImu = true;  // a flat IMU keeps the last posture
            }
            else
            {
                // any other input (a clock or the sensor stream) publishes the session posture until the IMUs run
                if (_fromImu || DateTime.UtcNow - _lastSession < TimeSpan.FromSeconds(1))
                    return;
                _lastSession = DateTime.UtcNow;
            }
            output = Compute(_upperArm, _elbow, _linkUa, _linkFa, _hand);
        }
        Publish(output);
    }

    public override int MaxInputs => 2;
}

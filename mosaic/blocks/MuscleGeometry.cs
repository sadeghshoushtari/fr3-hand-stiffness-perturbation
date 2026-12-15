using System;
using System.Collections.Generic;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Muscle Jacobian J_mus from the BodyRig posture and the muscle paths of the body model: row i, joint j, axis e
/// (world x, y, z) = e^T [(r_i - j) x u_i], the moment arm of muscle i about that axis. r_i is the first path point
/// past the joint (on the distal side), u_i the unit vector from r_i to the path point before it (the line of pull).
/// </summary>
/// <example>
/// <code>
/// "Geometry": { "Type": "MuscleGeometry", "Inputs": [ "BodyRig" ],
///               "Params": [ "/home/.../body_model.json", "segments:0;1", "torso:0;0;0" ] }
/// </code>
/// Input: BodyRig output, [w, x, y, z, px, py, pz] per segment. Params[0]: body model file (<see cref="BodyModel"/>),
/// segments = BodyRig indices of the body model's segments after the torso (upper arm, forearm); their frames must be
/// the body model's frames (BodyRig link vectors = "links" of the file). torso = roll;pitch;yaw (deg) of the torso frame
/// in the BodyRig world frame, R = Rz(yaw) Ry(pitch) Rx(roll). The shoulder centre is the BodyRig origin, the elbow
/// the upper arm's distal end. Joint columns in the order of the file, 3 per joint, as ArmJacobian.
/// Output: J_mus (M x 3n, row-major, m).
/// </example>
public sealed class MuscleGeometry : BaseBlock
{
    private readonly string _modelPath;
    private readonly BodyModel _body;
    private readonly int[] _segments;
    private readonly double[] _torsoRpy;
    private readonly Matrix<double> _torso;

    public MuscleGeometry(string name, double desiredRate, string modelPath, int[] segments, double[] torsoRpy)
        : base(name, desiredRate)
    {
        _modelPath = modelPath;
        _body = new BodyModel(modelPath);
        if (segments.Length != _body.Segments.Length - 1)
            throw new ArgumentException($"[{name}] segments needs {_body.Segments.Length - 1} BodyRig indices "
                                        + $"({string.Join(", ", _body.Segments.Skip(1))})");
        _segments = segments;
        _torsoRpy = torsoRpy;
        _torso = FromRpy(torsoRpy);
        Console.WriteLine($"[{name}] {_body.Muscles.Length} muscles, joints {string.Join(", ", _body.Joints.Select(j => j.Name))}");
    }

    public static MuscleGeometry ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        if (m.Params is null || m.Params.Count < 1)
            throw new ArgumentException($"[MuscleGeometry] '{m.Name}' requires Params[0] = body model file.");
        var p = BlockParams.Parse(m.Params.Skip(1));
        var rpy = BlockParams.Nums(BlockParams.Get(p, "torso", "0;0;0"));
        if (rpy.Length != 3)
            throw new ArgumentException("[MuscleGeometry] torso needs roll;pitch;yaw in deg");
        return new MuscleGeometry(m.Name ?? "MuscleGeometry", m.DesiredRate ?? 0, m.Params[0]?.ToString() ?? "",
            BlockParams.Nums(BlockParams.Get(p, "segments", "0;1")).Select(v => (int)v).ToArray(), rpy);
    }

    protected override string JsonTypeName => "MuscleGeometry";

    protected override IReadOnlyList<object>? GetJsonParams() => new List<object>
    {
        _modelPath, "segments:" + string.Join(";", _segments),
        "torso:" + string.Join(";", _torsoRpy.Select(BlockParams.Text)),
    };

    /// <summary>R = Rz(yaw) Ry(pitch) Rx(roll), angles in deg.</summary>
    public static Matrix<double> FromRpy(double[] rpy)
    {
        double r = rpy[0] * Math.PI / 180, p = rpy[1] * Math.PI / 180, y = rpy[2] * Math.PI / 180;
        var rx = Matrix<double>.Build.DenseOfArray(new[,] { { 1, 0, 0 }, { 0, Math.Cos(r), -Math.Sin(r) }, { 0, Math.Sin(r), Math.Cos(r) } });
        var ry = Matrix<double>.Build.DenseOfArray(new[,] { { Math.Cos(p), 0, Math.Sin(p) }, { 0, 1, 0 }, { -Math.Sin(p), 0, Math.Cos(p) } });
        var rz = Matrix<double>.Build.DenseOfArray(new[,] { { Math.Cos(y), -Math.Sin(y), 0 }, { Math.Sin(y), Math.Cos(y), 0 }, { 0, 0, 1 } });
        return rz * ry * rx;
    }

    /// <summary>
    /// J_mus for segment frames (rotation, origin in the world) in the order of the body model's segments; the joint of
    /// a segment sits at its origin.
    /// </summary>
    public static Matrix<double> Compute(BodyModel body, IReadOnlyList<Matrix<double>> rot, IReadOnlyList<Vector<double>> origin)
    {
        var j = Matrix<double>.Build.Dense(body.Muscles.Length, 3 * body.Joints.Length);
        for (int i = 0; i < body.Muscles.Length; i++)
        {
            var path = body.Muscles[i].Path;
            var seg = path.Select(p => p.Segment).ToArray();
            var x = path.Select(p => origin[p.Segment] + rot[p.Segment] * Vector<double>.Build.DenseOfArray(p.P)).ToArray();
            for (int n = 0; n < body.Joints.Length; n++)
            {
                int s = body.Joints[n].Segment;
                for (int a = 0; a + 1 < path.Length; a++)
                {
                    if (seg[a] < s == seg[a + 1] < s)
                        continue;
                    int d = seg[a] >= s ? a : a + 1;  // the point on the distal side
                    var u = x[a + (d == a ? 1 : 0)] - x[d];
                    var arm = ArmJacobian.Cross(x[d] - origin[s], u / u.L2Norm());
                    for (int e = 0; e < 3; e++)
                        j[i, 3 * n + e] = arm[e];
                    break;  // the first crossing of this joint
                }
            }
        }
        return j;
    }

    protected override void OnReceive(object sender, object data)
    {
        if (data is not Vector<double> rig || _segments.Any(s => 7 * s + 7 > rig.Count))
            return;
        var rot = new List<Matrix<double>> { _torso };
        var origin = new List<Vector<double>> { Vector<double>.Build.Dense(3) };
        for (int n = 0; n < _segments.Length; n++)
        {
            rot.Add(ArmJacobian.Rotation(rig, _segments[n]));
            origin.Add(n == 0 ? Vector<double>.Build.Dense(3) : ArmJacobian.End(rig, _segments[n - 1]));
        }
        Publish(BlockParams.Flat(Compute(_body, rot, origin)));
    }
}

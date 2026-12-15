using System;
using System.Collections.Generic;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Arm Jacobian of the hand point from the BodyRig posture (Sierotowicz and Castellini 2023, eq. 8): every joint has 3
/// revolute axes along the world axes x, y, z; the column of joint centre j and axis e is [e x (x_hand - j); e], so
/// that tau_joints = J_arm^T w_hand for a wrench w_hand = [f; tau] at the hand.
/// </summary>
/// <example>
/// <code>
/// "Arm": { "Type": "ArmJacobian", "Inputs": [ "BodyRig" ], "Params": [ "segments:0;1", "hand:0;0;0" ] }
/// </code>
/// Input: BodyRig output, [w, x, y, z, px, py, pz] per segment (p = the segment's distal end, the root's proximal end
/// at the origin). segments: BodyRig indices of the chain (upper arm, forearm); the joints are their proximal ends
/// (shoulder at the origin, elbow at the upper arm's distal end). hand: offset from the last segment's distal end to
/// the hand point, m, in that segment's frame.
/// Output: [x_hand (3), J_arm (6 x 3n, row-major)], n = number of joints.
/// </example>
public sealed class ArmJacobian : BaseBlock
{
    private readonly int[] _segments;
    private readonly double[] _hand;

    public ArmJacobian(string name, double desiredRate, int[] segments, double[] hand) : base(name, desiredRate)
    {
        _segments = segments;
        _hand = hand;
    }

    public static ArmJacobian ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        var p = BlockParams.Parse(m.Params ?? Array.Empty<object>());
        var hand = BlockParams.Nums(BlockParams.Get(p, "hand", "0;0;0"));
        if (hand.Length != 3)
            throw new ArgumentException("[ArmJacobian] hand needs x;y;z in m");
        return new ArmJacobian(m.Name ?? "ArmJacobian", m.DesiredRate ?? 0,
            BlockParams.Nums(BlockParams.Get(p, "segments", "0;1")).Select(v => (int)v).ToArray(), hand);
    }

    protected override string JsonTypeName => "ArmJacobian";

    protected override IReadOnlyList<object>? GetJsonParams() => new List<object>
    {
        "segments:" + string.Join(";", _segments), "hand:" + string.Join(";", _hand.Select(BlockParams.Text)),
    };

    /// <summary>J_arm (6 x 3n) for joint centres <paramref name="joints"/> and hand point <paramref name="hand"/>.</summary>
    public static Matrix<double> Compute(IReadOnlyList<Vector<double>> joints, Vector<double> hand)
    {
        var j = Matrix<double>.Build.Dense(6, 3 * joints.Count);
        for (int n = 0; n < joints.Count; n++)
        {
            var r = hand - joints[n];
            for (int a = 0; a < 3; a++)
            {
                var e = Vector<double>.Build.Dense(3, i => i == a ? 1.0 : 0.0);
                var v = Cross(e, r);
                for (int i = 0; i < 3; i++)
                {
                    j[i, 3 * n + a] = v[i];
                    j[3 + i, 3 * n + a] = e[i];
                }
            }
        }
        return j;
    }

    public static Vector<double> Cross(Vector<double> a, Vector<double> b) => Vector<double>.Build.DenseOfArray(new[]
    {
        a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0],
    });

    /// <summary>Rotation of BodyRig segment <paramref name="s"/> (its quaternion w, x, y, z).</summary>
    public static Matrix<double> Rotation(Vector<double> rig, int s) =>
        Matrix<double>.Build.DenseOfArray(ArmModel.QuaternionToMatrix(new[] { rig[7 * s], rig[7 * s + 1], rig[7 * s + 2], rig[7 * s + 3] }));

    /// <summary>Distal end of BodyRig segment <paramref name="s"/>.</summary>
    public static Vector<double> End(Vector<double> rig, int s) => rig.SubVector(7 * s + 4, 3);

    protected override void OnReceive(object sender, object data)
    {
        if (data is not Vector<double> rig || _segments.Any(s => 7 * s + 7 > rig.Count))
            return;
        var joints = new List<Vector<double>> { Vector<double>.Build.Dense(3) };
        for (int n = 1; n < _segments.Length; n++)
            joints.Add(End(rig, _segments[n - 1]));
        int last = _segments[^1];
        var hand = End(rig, last) + Rotation(rig, last) * Vector<double>.Build.DenseOfArray(_hand);
        Publish(Vector<double>.Build.DenseOfEnumerable(hand.Concat(BlockParams.Flat(Compute(joints, hand)))));
    }
}

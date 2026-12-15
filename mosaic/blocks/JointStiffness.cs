using System;
using System.Collections.Generic;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Joint stiffness from the muscle stiffnesses and the muscle Jacobian: K_joint = J_mus^T diag(k) J_mus.
/// </summary>
/// <example>
/// <code>
/// "Joints": { "Type": "JointStiffness", "Inputs": [ "Muscles", "Geometry" ],
///             "Params": [ "stiffness:Muscles", "jacobian:Geometry" ] }
/// </code>
/// Inputs: stiffness = MuscleStiffness output [k_1 ... k_M] (N/m); jacobian = MuscleGeometry output, J_mus (M x N,
/// row-major; row i = muscle i's moment arms about the N joint axes, 3 per joint, m; its sign does not matter here).
/// Each new input is combined with the latest of the other.
/// Output: K_joint (N x N, row-major, Nm/rad).
/// </example>
public sealed class JointStiffness : BaseBlock
{
    private readonly string _stiffnessName, _jacobianName;
    private readonly object _lock = new();
    private Vector<double>? _k, _j;

    public JointStiffness(string name, double desiredRate, string stiffnessName, string jacobianName)
        : base(name, desiredRate)
    {
        _stiffnessName = stiffnessName;
        _jacobianName = jacobianName;
    }

    public static JointStiffness ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        var p = BlockParams.Parse(m.Params ?? Array.Empty<object>());
        return new JointStiffness(m.Name ?? "JointStiffness", m.DesiredRate ?? 0,
            BlockParams.Get(p, "stiffness", "Muscles"), BlockParams.Get(p, "jacobian", "Geometry"));
    }

    public override int MinInputs => 2;
    public override int MaxInputs => 2;

    protected override string JsonTypeName => "JointStiffness";

    protected override IReadOnlyList<object>? GetJsonParams() =>
        new List<object> { "stiffness:" + _stiffnessName, "jacobian:" + _jacobianName };

    /// <summary>J^T diag(k) J for J (M x N).</summary>
    public static Matrix<double> Compute(Vector<double> k, Matrix<double> j) =>
        j.TransposeThisAndMultiply(Matrix<double>.Build.DiagonalOfDiagonalVector(k) * j);

    protected override void OnReceive(object sender, object data)
    {
        if (data is not Vector<double> v)
            return;
        Vector<double> k, j;
        lock (_lock)
        {
            var source = (sender as BaseBlock)?.Name;
            if (source == _stiffnessName) _k = v;
            else if (source == _jacobianName) _j = v;
            else return;
            if (_k is null || _j is null || _k.Count == 0 || _j.Count % _k.Count != 0)
                return;
            (k, j) = (_k, _j);
        }
        Publish(BlockParams.Flat(Compute(k, BlockParams.Mat(j, j.Count / k.Count))));
    }
}

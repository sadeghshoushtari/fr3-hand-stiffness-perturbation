using System;
using System.Collections.Generic;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Stiffness of each muscle of the body model from the shear wave speed of its sensor pair:
/// k_i = scale * rho * v_pair(i)^2 * PCSA_i / l_opt_i.
/// </summary>
/// <example>
/// <code>
/// "Muscles": { "Type": "MuscleStiffness", "Inputs": [ "Speed" ],
///              "Params": [ "/home/.../body_model.json", "rho:1060", "scale:3" ] }
/// </code>
/// A muscle as a spring: k = E A / L, A = physiological cross-section, L = optimal fibre length; E = 3 mu for nearly
/// incompressible tissue, shear modulus mu = rho v^2 (rho = 1060 kg/m^3). Vigotsky et al. 2020: muscle stiffness is
/// proportional to PCSA / optimal fibre length, and joint stiffness to the shear wave velocity squared. scale (default 3)
/// is the one free factor, for the calibration.
/// Input: WaveSpeed output [v_pair0, v_pair1, ...] in m/s. Params[0]: body model file (<see cref="BodyModel"/>).
/// Output: [k_1 ... k_M] in N/m, muscles in the order of the file.
/// </example>
public sealed class MuscleStiffness : BaseBlock
{
    private readonly string _modelPath;
    private readonly double _rho;
    private readonly double[] _scale;     // one for all pairs, or one per sensor pair
    private readonly int[] _pair;
    private readonly double[] _gain;  // scale * rho * PCSA / l_opt per muscle, m

    public MuscleStiffness(string name, double desiredRate, string modelPath, double rho, params double[] scale)
        : base(name, desiredRate)
    {
        _modelPath = modelPath;
        _rho = rho;
        _scale = scale;
        var body = new BodyModel(modelPath);
        _pair = body.Muscles.Select(m => m.Pair).ToArray();
        if (scale.Length != 1 && scale.Length != body.Pairs.Length)
            throw new ArgumentException($"[{name}] scale needs one value or one per pair ({string.Join(", ", body.Pairs)})");
        _gain = body.Muscles.Select(m => Gain(m, rho, scale[scale.Length == 1 ? 0 : m.Pair])).ToArray();
        Console.WriteLine($"[{name}] {body.Muscles.Length} muscles from {modelPath}: "
                          + string.Join(", ", body.Muscles.Select(m => $"{m.Name} ({body.Pairs[m.Pair]})")));
    }

    /// <summary>k / v^2 of a muscle: scale * rho * PCSA / l_opt (N/m per (m/s)^2).</summary>
    public static double Gain(BodyModel.Muscle m, double rho, double scale) => scale * rho * m.PcsaCm2 * 1e-4 / m.LoptM;

    public static MuscleStiffness ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        if (m.Params is null || m.Params.Count < 1)
            throw new ArgumentException($"[MuscleStiffness] '{m.Name}' requires Params[0] = body model file.");
        var p = BlockParams.Parse(m.Params.Skip(1));
        return new MuscleStiffness(m.Name ?? "MuscleStiffness", m.DesiredRate ?? 0, m.Params[0]?.ToString() ?? "",
            BlockParams.Num(BlockParams.Get(p, "rho", "1060")), BlockParams.Nums(BlockParams.Get(p, "scale", "3")));
    }

    protected override string JsonTypeName => "MuscleStiffness";

    protected override IReadOnlyList<object>? GetJsonParams() =>
        new List<object> { _modelPath, "rho:" + BlockParams.Text(_rho), "scale:" + string.Join(";", _scale.Select(BlockParams.Text)) };

    protected override void OnReceive(object sender, object data)
    {
        if (data is not Vector<double> v || _pair.Any(p => p >= v.Count))
            return;
        Publish(Vector<double>.Build.Dense(_gain.Length, i => _gain[i] * v[_pair[i]] * v[_pair[i]]));
    }
}

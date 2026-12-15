using System;
using System.Collections.Generic;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Shear wave speed per sensor pair from the CrossCorrelation delays: v = spacing * sample_rate / |lag|.
/// </summary>
/// <example>
/// <code>
/// "Speed": { "Type": "WaveSpeed", "Inputs": [ "Sensors" ],
///            "Params": [ "features:0;3", "spacing_m:0.02", "sample_rate_hz:4100", "lag_min:3", "lag_max:36" ] }
/// </code>
/// Input: the Sensors Joiner of the two CrossCorrelation summaries ([lag, ., ., lag, ., .]); features = index of each
/// pair's lag (samples). A lag shorter than lag_min (default 3 samples, 0.02 m * 4100/s / 3 = 27 m/s, faster than
/// muscle; with the vibrator off the delay reads 0 or +-1) is not a wave: the pair keeps its last speed. A lag longer
/// than lag_max is clipped to lag_max (slowest speed 0.02 * 4100 / 36 = 2.3 m/s). Nothing is published before every
/// pair has had a valid delay.
/// Output: [v_pair0, v_pair1, ...] in m/s.
/// </example>
public sealed class WaveSpeed : BaseBlock
{
    private readonly int[] _features;
    private readonly double _spacing, _rate, _lagMin, _lagMax;
    private readonly double[] _v;
    private readonly object _lock = new();

    public WaveSpeed(string name, double desiredRate, int[] features, double spacing, double rate, double lagMin,
        double lagMax) : base(name, desiredRate)
    {
        _features = features;
        _spacing = spacing;
        _rate = rate;
        _lagMin = lagMin;
        _lagMax = lagMax;
        _v = Enumerable.Repeat(double.NaN, features.Length).ToArray();
    }

    public static WaveSpeed ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        var p = BlockParams.Parse(m.Params ?? Array.Empty<object>());
        var features = BlockParams.Nums(BlockParams.Get(p, "features", "0;3")).Select(v => (int)v).ToArray();
        return new WaveSpeed(m.Name ?? "WaveSpeed", m.DesiredRate ?? 0, features,
            BlockParams.Num(BlockParams.Get(p, "spacing_m", "0.02")),
            BlockParams.Num(BlockParams.Get(p, "sample_rate_hz", "4100")),
            BlockParams.Num(BlockParams.Get(p, "lag_min", "3")), BlockParams.Num(BlockParams.Get(p, "lag_max", "36")));
    }

    protected override string JsonTypeName => "WaveSpeed";

    protected override IReadOnlyList<object>? GetJsonParams() => new List<object>
    {
        "features:" + string.Join(";", _features), "spacing_m:" + BlockParams.Text(_spacing),
        "sample_rate_hz:" + BlockParams.Text(_rate), "lag_min:" + BlockParams.Text(_lagMin),
        "lag_max:" + BlockParams.Text(_lagMax),
    };

    /// <summary>Speed for one lag (samples), null when the lag is shorter than lagMin or not a number.</summary>
    public static double? Speed(double lag, double spacing, double rate, double lagMin, double lagMax) =>
        double.IsFinite(lag) && Math.Abs(lag) >= lagMin ? spacing * rate / Math.Min(Math.Abs(lag), lagMax) : null;

    protected override void OnReceive(object sender, object data)
    {
        if (data is not Vector<double> x)
            return;
        double[] v;
        lock (_lock)
        {
            for (int p = 0; p < _features.Length; p++)
                if (_features[p] < x.Count && Speed(x[_features[p]], _spacing, _rate, _lagMin, _lagMax) is double s)
                    _v[p] = s;
            if (!_v.All(double.IsFinite))
                return;
            v = (double[])_v.Clone();
        }
        Publish(Vector<double>.Build.DenseOfArray(v));
    }
}

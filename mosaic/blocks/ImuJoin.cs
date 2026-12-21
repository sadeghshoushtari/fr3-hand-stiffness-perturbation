using System;
using System.Collections.Generic;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Joins the IMU quaternions like MOSAIC's Joiner, but only while every IMU is still sending. MOSAIC's Joiner keeps the
/// last value of an input that has gone quiet, so with one IMU silent the posture mixes a stale forearm with a moving
/// upper arm (2026-12-17: IMU 42 stopped in trial 4; the synthetic test gave a 30 deg elbow error, no warning). This
/// block publishes on the timer input only if every other input has sent since the last output, so each output pairs
/// samples at most one IMU period apart and the last output before a dropout is a consistent posture. While an input is
/// silent nothing is published; ArmPosture then keeps the last posture, the
/// calibration averages only the fresh samples of a trial (or the session posture if none), and the gap shows in the
/// log of this block as missing rows. A line is written when an IMU goes quiet and when it comes back.
/// </summary>
/// <example>
/// <code>
/// "IMU": { "Type": "ImuJoin", "Inputs": [ "UpperArmQuat", "ForearmQuat" ], "Params": [ "timer:UpperArmQuat", "timeout_s:0.25" ] }
/// </code>
/// Input: one Vector per IMU (the quaternion), from the blocks named in Inputs.
/// Params: timer:&lt;input&gt; (publish on its arrival, default the first input), timeout_s (default 0.25 s).
/// Output: the latest vectors of all inputs in Inputs order, as the Joiner gives them, at the rate of the slower IMU.
/// </example>
public sealed class ImuJoin : BaseBlock
{
    private readonly string _timer;
    private readonly double _timeout;
    private readonly Dictionary<string, (Vector<double> Value, DateTime Time)> _latest = new(StringComparer.Ordinal);
    private readonly object _lock = new();
    private readonly HashSet<string> _fresh = new(StringComparer.Ordinal);
    private string _quiet = "";

    public ImuJoin(string name, double desiredRate, string timer, double timeout) : base(name, desiredRate)
    {
        _timer = timer;
        _timeout = timeout;
    }

    public static ImuJoin ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        var p = BlockParams.Parse(m.Params ?? Array.Empty<object>());
        var timer = BlockParams.Get(p, "timer", m.Inputs is { Count: > 0 } ? m.Inputs[0] : "");
        if (string.IsNullOrWhiteSpace(timer))
            throw new ArgumentException($"[ImuJoin] '{m.Name}' needs Inputs or timer:<input>");
        double timeout = BlockParams.Num(BlockParams.Get(p, "timeout_s", "0.25"));
        if (!(timeout > 0))
            throw new ArgumentException($"[ImuJoin] '{m.Name}' timeout_s must be > 0");
        return new ImuJoin(m.Name ?? "ImuJoin", m.DesiredRate ?? 0, timer, timeout);
    }

    protected override string JsonTypeName => "ImuJoin";

    protected override IReadOnlyList<object>? GetJsonParams() =>
        new List<object> { "timer:" + _timer, "timeout_s:" + BlockParams.Text(_timeout) };

    public override int MinInputs => 2;

    public override int MaxInputs => int.MaxValue;

    protected override void OnReceive(object sender, object data)
    {
        if (data is not Vector<double> v || sender is not BaseBlock block)
            return;
        Vector<double>? output = null;
        string? line = null;
        lock (_lock)
        {
            var now = DateTime.UtcNow;
            _latest[block.Name] = (v, now);
            if (block.Name != _timer)
            {
                _fresh.Add(block.Name);
                return;
            }
            var names = Inputs is { Count: > 0 } ? Inputs.ToList() : _latest.Keys.ToList();
            var quiet = names.Where(n => !_latest.TryGetValue(n, out var e) || (now - e.Time).TotalSeconds > _timeout)
                .ToList();
            string state = string.Join(", ", quiet);
            if (state != _quiet)
            {
                line = quiet.Count > 0
                    ? $"[{Name}] no data from {state} for {_timeout} s: IMU posture held until it is back"
                    : $"[{Name}] all IMUs sending again";
                _quiet = state;
            }
            if (quiet.Count == 0 && names.All(n => n == _timer || _fresh.Contains(n)))
            {
                output = Vector<double>.Build.DenseOfEnumerable(names.SelectMany(n => _latest[n].Value));
                _fresh.Clear();
            }
        }
        if (line is not null)
            Console.WriteLine(line);
        if (output is not null)
            Publish(output);
    }
}

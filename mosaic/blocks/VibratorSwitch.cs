using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Threading;
using MathNet.Numerics.LinearAlgebra;
using Microsoft.Extensions.DependencyInjection;
using MOSAIC.Components.Basics;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Vibrator on/off on the wearable board from a Trigger card. MOSAIC's built-in CommandSender sends texts such as
/// "ALL1on", which the sweep firmware ignores (it switches only on the exact words start/on and stop/off); this block
/// sends exactly "start" / "stop" over UDP (<see cref="VibratorLink"/>) and checks the board's reply. The firmware is
/// not changed.
/// </summary>
/// <example>
/// <code>
/// "Vibrator": { "Type": "Trigger", "Params": [ "on:1", "off:0" ] },
/// "VibratorSwitch": {
///   "Type": "VibratorSwitch",
///   "Inputs": [ "Vibrator" ],
///   "Params": [ "192.168.0.50", "50601" ],
///   "Path": "/home/f_airob/Mohammadsadegh_Shoushtaridehshal_Master_Thesis/mosaic_logs/calibration/"
/// }
/// </code>
/// Params[0], Params[1]: the board's address and command port. Further Params, "key:value": poll_s:2 (seconds between
/// state queries), timeout_ms:300 and tries:5 (per command).
/// Input: a Trigger. Start capture with a value above 0.5 (action "on") switches the vibrator on, with a value of 0.5
/// or less (action "off") off. The card's own Stop capture, also the one after its capture duration, publishes null,
/// which changes nothing, so the vibrator stays as selected.
/// The block never switches the vibrator by itself: it asks the board for its state every poll_s and, if the board
/// reports another state than the one selected (BOOT button, the launcher, a reset), it says so and takes that state.
/// When the block is disposed (pipeline closed or reloaded, MOSAIC closed) and when the process exits, it sends a stop.
/// Output (after every command and query): Vector [selected, board], 1 on, 0 off, -1 not selected yet / no reply.
/// </example>
public sealed class VibratorSwitch : BaseBlock
{
    private readonly List<object> _params;
    private readonly VibratorLink _link;
    private readonly TimeSpan _poll;
    private readonly AutoResetEvent _wake = new(false);
    private readonly Thread _worker;
    private readonly object _lock = new();
    private bool? _requested;  // set by the card, taken by the worker
    private bool? _selected;   // the state the card asked for, or the one the board reported since
    private bool? _board;      // the state the board reported last, null = no reply
    private bool _answered, _silent, _disposed;
    private volatile bool _stopping;

    public VibratorSwitch(string name, double desiredRate, List<object> parameters) : base(name, desiredRate)
    {
        _params = parameters;
        string host = parameters[0]?.ToString()?.Trim() ?? "";
        if (host.Length == 0)
            throw new ArgumentException($"[VibratorSwitch] '{name}': Params[0] (board address) must not be empty.");
        if (!int.TryParse(parameters[1]?.ToString()?.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture,
                out int port) || port is < 1 or > 65535)
            throw new ArgumentException($"[VibratorSwitch] '{name}': Params[1] (command port) must be a port number.");
        double pollS = 2.0;
        int timeoutMs = 300, tries = 5;
        foreach (var (key, value) in StiffnessProjection.Roles(parameters.Skip(2)))
        {
            switch (key)
            {
                case "poll_s": pollS = Num(value); break;
                case "timeout_ms": timeoutMs = (int)Num(value); break;
                case "tries": tries = (int)Num(value); break;
                default: throw new ArgumentException($"[VibratorSwitch] unknown parameter '{key}'");
            }
        }
        if (!(pollS >= 0.2))
            throw new ArgumentException("[VibratorSwitch] poll_s must be at least 0.2");
        _poll = TimeSpan.FromSeconds(pollS);
        _link = new VibratorLink(host, port, timeoutMs, tries);
        AppDomain.CurrentDomain.ProcessExit += OnProcessExit;
        _worker = new Thread(Run) { IsBackground = true, Name = $"{name} vibrator link" };
        _worker.Start();
        Report($"board {host}:{port}: select on / off on the Trigger card and press Start capture");
    }

    public static VibratorSwitch ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        if (m.Params is null || m.Params.Count < 2)
            throw new ArgumentException($"[VibratorSwitch] '{m.Name}' requires Params [board address, command port].");
        return ActivatorUtilities.CreateInstance<VibratorSwitch>(sp, m.Name ?? "VibratorSwitch", m.DesiredRate ?? 0,
            m.Params.Select(p => (object)(p?.ToString() ?? "")).ToList());
    }

    public override int MinInputs => 1;
    public override int MaxInputs => 1;

    protected override string JsonTypeName => "VibratorSwitch";

    protected override IReadOnlyList<object>? GetJsonParams() => _params;

    protected override void OnReceive(object sender, object value)
    {
        if (value is not Vector<double> v || v.Count == 0)
            return;  // Stop capture of the card: the vibrator stays as selected
        lock (_lock)
            _requested = v[0] > 0.5;
        _wake.Set();
    }

    private void Run()
    {
        while (!_stopping)
        {
            bool? request;
            lock (_lock)
            {
                request = _requested;
                _requested = null;
            }
            if (request is bool want)
            {
                var state = _link.Send(VibratorLink.Word(want));
                lock (_lock)
                {
                    _selected = want;
                    _board = state;
                }
                if (state == want)
                    Report($"vibrator {(want ? "ON" : "off")} (board replied \"{_link.LastReply}\")");
                else if (state is null)
                    Report($"vibrator {(want ? "on" : "off")}: NO REPLY from {_link.Host}:{_link.Port}, state unknown"
                           + (want ? "" : ": press BOOT on the board or switch its supply off"));
                else
                    Report($"vibrator {(want ? "on" : "off")}: the board did not switch (replied \"{_link.LastReply}\")");
                _answered |= state is not null;
                _silent = state is null;
            }
            else
            {
                Query();
            }
            if (!_stopping)
                PublishState();
            _wake.WaitOne(_poll);
        }
    }

    private void Query()
    {
        var state = _link.Send(VibratorLink.Status);
        if (state is null)
        {
            if (!_silent)
                Report($"NO REPLY from the board at {_link.Host}:{_link.Port} (powered, on the router's Wi-Fi?)");
            _silent = true;
            lock (_lock) _board = null;
            return;
        }
        if (!_answered || _silent)
            Report($"board {_link.Host} answers: vibrator {(state.Value ? "ON" : "off")}");
        _answered = true;
        _silent = false;
        bool? selected;
        lock (_lock)
        {
            selected = _selected;
            _board = state;
            if (selected is not null && selected != state)
                _selected = state;
        }
        if (selected is not null && selected != state)
            Report($"the board reports the vibrator {(state.Value ? "ON" : "off")} (BOOT button, the launcher or a "
                   + "reset); left as it is");
    }

    private void PublishState()
    {
        double selected, board;
        lock (_lock)
        {
            selected = _selected is null ? -1 : _selected.Value ? 1 : 0;
            board = _board is null ? -1 : _board.Value ? 1 : 0;
        }
        try { Publish(Vector<double>.Build.DenseOfArray(new[] { selected, board })); }
        catch (ObjectDisposedException) { }
    }

    private void SendStop(string when)
    {
        var state = _link.Send(VibratorLink.Stop);
        if (state == false)
            Report($"{when}: vibrator off (board replied \"{_link.LastReply}\")");
        else
            Report($"{when}: VIBRATOR NOT CONFIRMED OFF (reply \"{_link.LastReply ?? "none"}\"): press BOOT on the "
                   + "board or switch its supply off");
    }

    private void OnProcessExit(object? sender, EventArgs e)
    {
        lock (_lock)
        {
            if (_disposed)
                return;
            _disposed = true;
        }
        _stopping = true;
        _wake.Set();
        _worker.Join(TimeSpan.FromSeconds(2));  // the link's socket is not shared between threads
        try { SendStop("MOSAIC exits"); }
        catch (Exception) { }
    }

    public override void Dispose()
    {
        bool first;
        lock (_lock)
        {
            first = !_disposed;
            _disposed = true;
        }
        if (first)
        {
            AppDomain.CurrentDomain.ProcessExit -= OnProcessExit;
            _stopping = true;
            _wake.Set();
            _worker.Join(TimeSpan.FromSeconds(5));
            try { SendStop("pipeline closed"); }
            catch (Exception ex) { Report($"stop failed: {ex.Message}: press BOOT on the board"); }
            _link.Dispose();
            _wake.Dispose();
        }
        base.Dispose();
    }

    private void Report(string message)
    {
        Debug.WriteLine($"[{Name}] {message}");
        Console.WriteLine($"[{Name}] {message}");
    }

    private static double Num(string s) => double.Parse(s, CultureInfo.InvariantCulture);
}

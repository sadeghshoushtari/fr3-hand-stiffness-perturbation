using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO.Ports;
using MathNet.Numerics.LinearAlgebra;
using Microsoft.Extensions.DependencyInjection;
using MOSAIC.Components.Basics;
using MOSAIC.Components.IO;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// The GSV-8 load-cell amplifier (K6D80 + GSV-8DS) over USB on Linux or Windows, without the vendor DLL: reads the
/// amplifier's serial frames (<see cref="Gsv8Reader"/>) and publishes each measured-value frame as it arrives (the
/// amplifier's own rate, 200 Hz as set). Sends only "start transmission"; it changes no setting of the amplifier
/// (rate, filters, zero), which other projects share.
/// </summary>
/// <example>
/// <code>
/// "LoadCell": {
///   "Type": "Gsv8Serial",
///   "Params": [ "/dev/serial/by-id/usb-...-if00" ],
///   "Path": "/home/f_airob/Mohammadsadegh_Shoushtaridehshal_Master_Thesis/mosaic_logs/calibration/"
/// }
/// </code>
/// Params[0]: serial port (Linux: /dev/serial/by-id/... or /dev/ttyACM0; Windows: COMn). The user running MOSAIC needs
/// access to it (Linux: group dialout).
/// Output: the channels as the amplifier sends them; in six-axis mode Fx, Fy, Fz (N), Mx, My, Mz (Nm), 2 unused.
/// </example>
public sealed class Gsv8Serial : BaseBlock
{
    private readonly string _port;
    private readonly SerialPort _serial;
    private readonly StreamManager _stream;
    private readonly Gsv8Reader _reader = new();
    private readonly object _lock = new();
    private bool _warnedType, _warnedOverload, _warnedSixAxis, _disposed;

    public Gsv8Serial(string name, double desiredRate, string port) : base(name, desiredRate)
    {
        _port = port;
        _serial = new SerialPort(port, 115200, Parity.None, 8, StopBits.One) { WriteTimeout = 500 };
        try
        {
            _serial.Open();
        }
        catch (Exception e)
        {
            throw new InvalidOperationException(
                $"[Gsv8Serial] '{name}' cannot open {port}: {e.Message} (USB plugged in? user in group dialout?)", e);
        }
        _stream = new StreamManager(_serial.BaseStream, 1024, 1);
        _stream.DataReceived += OnBytes;
        _stream.StartStreaming();
        _stream.Write(Gsv8Reader.StartTransmission);
        Report($"{port} open, transmission started");
    }

    public static Gsv8Serial ConfigureInput(IServiceProvider sp, JsonModel m)
    {
        if (m.Params is null || m.Params.Count < 1 || string.IsNullOrWhiteSpace(m.Params[0]?.ToString()))
            throw new ArgumentException($"[Gsv8Serial] '{m.Name}' requires Params[0] = serial port.");
        return ActivatorUtilities.CreateInstance<Gsv8Serial>(sp, m.Name ?? "Gsv8Serial", m.DesiredRate ?? 0,
            m.Params[0]!.ToString()!.Trim());
    }

    public override int MinInputs => 0;
    public override int MaxInputs => 0;

    protected override string JsonTypeName => "Gsv8Serial";

    protected override IReadOnlyList<object>? GetJsonParams() => new List<object> { _port };

    protected override void OnReceive(object sender, object value) { }

    private void OnBytes(byte[] data, int count)
    {
        List<double[]> frames;
        lock (_lock)
        {
            frames = _reader.Add(data.AsSpan(0, count));
            if (_reader.NonFloatFrames > 0 && !_warnedType)
            {
                _warnedType = true;
                Report("the amplifier sends int16/int24 values, not float32: no output (its output type is set in GSVmulti)");
            }
            if (_reader.Overloads > 0 && !_warnedOverload)
            {
                _warnedOverload = true;
                Report("input overload flagged by the amplifier");
            }
            if (_reader.SixAxisErrors > 0 && !_warnedSixAxis)
            {
                _warnedSixAxis = true;
                Report("six-axis error flagged by the amplifier");
            }
        }
        foreach (var f in frames)
            Publish(Vector<double>.Build.DenseOfArray(f));
    }

    public override void Dispose()
    {
        if (!_disposed)
        {
            _disposed = true;
            try
            {
                _stream.DataReceived -= OnBytes;
                _stream.StopStreaming();
                _stream.Dispose();
                _serial.Close();
                _serial.Dispose();
            }
            catch (Exception e)
            {
                Debug.WriteLine($"[{Name}] close failed: {e.Message}");
            }
            Report($"{_port} closed after {_reader.Frames} frames");
        }
        base.Dispose();
    }

    private void Report(string message)
    {
        Debug.WriteLine($"[{Name}] {message}");
        Console.WriteLine($"[{Name}] {message}");
    }
}

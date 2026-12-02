using System;
using System.Buffers.Binary;
using System.Collections.Generic;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Splits the byte stream of a GSV-8 amplifier (USB-CDC serial, 115200 8N1) into measured-value frames, following
/// ME-Systeme's own Python library gsv86lib (MIT): 0xAA, header, status, values (big-endian), 0x85.
/// Header: bits 7-6 frame type (0 measured values, 1 answer), bits 5-4 interface (1 = serial), bits 3-0 number of
/// channels - 1 (answer frame: payload length). Status of a measured-value frame: bit 7 set, bits 6-4 value type
/// (1 int16, 2 int24, 3 float32), bit 1 six-axis error, bit 0 input overload. Answer frames are skipped; only float32
/// frames give values (in six-axis mode: Fx, Fy, Fz in N, Mx, My, Mz in Nm, then the unused channels).
/// </summary>
public sealed class Gsv8Reader
{
    public const byte Prefix = 0xAA, Suffix = 0x85;

    /// <summary>"Start transmission" (command 0x24), the only command the block sends; it changes no setting.</summary>
    public static readonly byte[] StartTransmission = { 0xAA, 0x90, 0x24, 0x85 };

    private readonly List<byte> _buffer = new();

    public long Frames { get; private set; }
    public long DroppedBytes { get; private set; }
    public long NonFloatFrames { get; private set; }
    public long Overloads { get; private set; }
    public long SixAxisErrors { get; private set; }

    /// <summary>Adds received bytes; returns the values of every complete float32 frame, oldest first.</summary>
    public List<double[]> Add(ReadOnlySpan<byte> data)
    {
        foreach (var b in data)
            _buffer.Add(b);
        var frames = new List<double[]>();
        Span<byte> raw = stackalloc byte[4];
        while (true)
        {
            int start = _buffer.IndexOf(Prefix);
            if (start < 0)
            {
                DroppedBytes += _buffer.Count;
                _buffer.Clear();
                break;
            }
            if (start > 0)
            {
                DroppedBytes += start;
                _buffer.RemoveRange(0, start);
            }
            if (_buffer.Count < 3)
                break;
            byte header = _buffer[1], status = _buffer[2];
            int type = header >> 6, valueBytes = ((status >> 4) & 7) + 1;
            bool measured = type == 0 && (status & 0x80) != 0 && valueBytes >= 2 && valueBytes <= 4;
            if ((header & 0x30) != 0x10 || !(measured || type == 1))
            {
                DropOne();
                continue;
            }
            int length = measured ? 3 + ((header & 0x0F) + 1) * valueBytes + 1 : 3 + (header & 0x0F) + 1;
            if (_buffer.Count < length)
                break;
            if (_buffer[length - 1] != Suffix)
            {
                DropOne();
                continue;
            }
            if (measured)
            {
                Frames++;
                if ((status & 0x01) != 0) Overloads++;
                if ((status & 0x02) != 0) SixAxisErrors++;
                if (valueBytes == 4)
                {
                    var values = new double[(header & 0x0F) + 1];
                    for (int c = 0; c < values.Length; c++)
                    {
                        for (int k = 0; k < 4; k++)
                            raw[k] = _buffer[3 + 4 * c + k];
                        values[c] = BinaryPrimitives.ReadSingleBigEndian(raw);
                    }
                    frames.Add(values);
                }
                else
                    NonFloatFrames++;
            }
            _buffer.RemoveRange(0, length);
        }
        return frames;
    }

    private void DropOne()
    {
        DroppedBytes++;
        _buffer.RemoveAt(0);
    }
}

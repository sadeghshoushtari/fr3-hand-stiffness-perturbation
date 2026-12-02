using System;
using System.Buffers.Binary;
using System.Collections.Generic;
using System.Linq;
using MOSAIC.Models.Elastography;

// Made-up stream: noise, 8-channel float frames, an answer frame, a frame with a wrong end byte, an int16 frame.
// Fed in random chunk sizes; the reader must return exactly the valid float frames, in order. Exit 1 on a miss.
var rng = new Random(1);
var stream = new List<byte> { 0x00, 0x85, 0xAA, 0x12 };  // noise, including a false start
var expected = new List<double[]>();
byte[] FloatFrame(double[] v, byte status = 0xB0)
{
    var f = new List<byte> { 0xAA, (byte)(0x10 | (v.Length - 1)), status };
    var raw = new byte[4];
    foreach (var x in v) { BinaryPrimitives.WriteSingleBigEndian(raw, (float)x); f.AddRange(raw); }
    f.Add(0x85);
    return f.ToArray();
}
for (int i = 0; i < 300; i++)
{
    var v = Enumerable.Range(0, 8).Select(_ => Math.Round(rng.NextDouble() * 200 - 100, 3)).ToArray();
    if (i == 5) v[2] = BitConverter.Int32BitsToSingle(unchecked((int)0xAA17B085));  // payload with frame-like bytes
    stream.AddRange(FloatFrame(v, (byte)(i == 7 ? 0xB1 : 0xB0)));
    expected.Add(v.Select(x => (double)(float)x).ToArray());
    if (i == 10) stream.AddRange(new byte[] { 0xAA, 0x51, 0x00, 0x42, 0x85 });            // answer frame, 1 byte
    if (i == 20) { var bad = FloatFrame(v); bad[^1] = 0x00; stream.AddRange(bad); }        // wrong end byte
    if (i == 30) stream.AddRange(new byte[] { 0xAA, 0x11, 0x90, 0x01, 0x02, 0x03, 0x04, 0x85 }); // int16, 2 ch
}
var reader = new Gsv8Reader();
var got = new List<double[]>();
for (int pos = 0; pos < stream.Count;)
{
    int n = Math.Min(rng.Next(1, 80), stream.Count - pos);
    got.AddRange(reader.Add(stream.GetRange(pos, n).ToArray()));
    pos += n;
}
bool same = got.Count == expected.Count && got.Zip(expected).All(p => p.First.SequenceEqual(p.Second));
bool counts = reader.NonFloatFrames == 1 && reader.Overloads == 1 && reader.Frames == 301;
Console.WriteLine($"frames out {got.Count} of {expected.Count}, values equal {same}; measured frames {reader.Frames}, "
                  + $"int16 {reader.NonFloatFrames}, overloads {reader.Overloads}, dropped bytes {reader.DroppedBytes}");
Console.WriteLine(same && counts ? "PASS" : "FAIL");
return same && counts ? 0 : 1;

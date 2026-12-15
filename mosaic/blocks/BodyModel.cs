using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Body model file ("body_model/1", JSON), read by MuscleStiffness and MuscleGeometry so that both use the same muscles
/// in the same order:
/// <code>
/// { "format": "body_model/1", "source": "...",
///   "pairs": [ "biceps", "forearm" ],                       // sensor pairs, in the order of the WaveSpeed output
///   "segments": [ "torso", "upper_arm", "forearm" ],         // torso = fixed world frame; then the BodyRig segments
///   "joints": [ { "name": "GH", "segment": "upper_arm" },     // joint at the proximal end of this segment
///               { "name": "EL", "segment": "forearm" } ],
///   "muscles": [ { "name": "BIClong", "pair": 0, "pcsa_cm2": 3.75, "lopt_m": 0.1157,
///                  "path": [ { "segment": "torso", "p": [x, y, z] }, ... ] } ] }   // p in m, in the segment's frame
/// </code>
/// </summary>
public sealed class BodyModel
{
    public sealed record PathPoint(int Segment, double[] P);

    public sealed record Muscle(string Name, int Pair, double PcsaCm2, double LoptM, PathPoint[] Path);

    public sealed record Joint(string Name, int Segment);

    public string[] Pairs { get; }
    public string[] Segments { get; }
    public Joint[] Joints { get; }
    public Muscle[] Muscles { get; }

    /// <summary>Link vector of each segment after the torso (joint to the next joint, m, in the segment's frame);
    /// "links" of the file, empty if it has none.</summary>
    public Dictionary<string, double[]> Links { get; } = new();

    public BodyModel(string path)
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(path));
        var root = doc.RootElement;
        if (root.GetProperty("format").GetString() != "body_model/1")
            throw new InvalidDataException($"{path}: format must be body_model/1");
        Pairs = root.GetProperty("pairs").EnumerateArray().Select(e => e.GetString()!).ToArray();
        Segments = root.GetProperty("segments").EnumerateArray().Select(e => e.GetString()!).ToArray();
        int Seg(string name) => Array.IndexOf(Segments, name) is var i and >= 0
            ? i : throw new InvalidDataException($"{path}: unknown segment '{name}'");
        Joints = root.GetProperty("joints").EnumerateArray()
            .Select(j => new Joint(j.GetProperty("name").GetString()!, Seg(j.GetProperty("segment").GetString()!)))
            .ToArray();
        Muscles = root.GetProperty("muscles").EnumerateArray().Select(m => new Muscle(
            m.GetProperty("name").GetString()!, m.GetProperty("pair").GetInt32(), m.GetProperty("pcsa_cm2").GetDouble(),
            m.GetProperty("lopt_m").GetDouble(),
            m.TryGetProperty("path", out var pts)
                ? pts.EnumerateArray().Select(p => new PathPoint(Seg(p.GetProperty("segment").GetString()!),
                    p.GetProperty("p").EnumerateArray().Select(v => v.GetDouble()).ToArray())).ToArray()
                : Array.Empty<PathPoint>())).ToArray();
        if (root.TryGetProperty("links", out var links))
            foreach (var l in links.EnumerateObject())
                Links[l.Name] = l.Value.EnumerateArray().Select(v => v.GetDouble()).ToArray();
        foreach (var m in Muscles.Where(m => m.Pair < 0 || m.Pair >= Pairs.Length))
            throw new InvalidDataException($"{path}: muscle {m.Name} has pair {m.Pair}, the file has {Pairs.Length}");
    }
}

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// Elastography features + arm posture -> Cartesian hand stiffness (N/m, robot base frame) and the slave's two commands,
/// with the muscle-space model of projection/stiffness_model.py (formats 1, 2) or the two-pair hand model of
/// projection/hand_model.py (format 3, <see cref="HandModel"/>). Reads the model file written by
/// projection/mosaic_export.py or by the PerturbationCalibration block; projection/mosaic_export.py is the reference
/// this class is checked against (mosaic/blocks/test).
/// </summary>
/// <remarks>
/// Model file formats:
///   "stiffness_projection/1": geometry (J, J_m, H) evaluated at the session posture, index direction -1 for both pairs.
///   "stiffness_projection/2": arm lengths and session posture; the geometry is evaluated here with <see cref="ArmModel"/>,
///   at the session posture or at the posture set by <see cref="SetPosture"/> (IMUs); index direction per pair.
///   "stiffness_projection/3": the hand model (<see cref="HandModel"/>): one drive d = mean sigma, 6x6 hand stiffness K6
///   at the handle centre, both commands from the projection; arm lengths, session posture and IMU posture as format 2.
/// Per feature vector, index input "cossin" (esp32_robot_stiffness output, 12 doubles) or "lag" (MOSAIC CrossCorrelation
/// lag summaries [lag, rate / lag, 0], one per pair, joined by a Joiner when there are two; the sweep firmware of
/// 2026-12-01): phase of each pair = atan2(sin, cos), or for "lag" the phase the delay gives at the reference frequency
/// drive_hz, 360 drive_hz lag / sample_rate_hz (a pure delay; 1 sample = 3.95 deg at 45 Hz and 4100 samples/s; the
/// delay never wraps, its window is fixed at -180..180 deg); index "phase" = direction * (phase - relaxed) wrapped to
///   [high - 360, high) deg, high = window_high_deg of the pair (270 when the file has none; <see cref="WrapIndexDeg"/>),
///   "speed2" =
///   (c / c_relaxed)^2 - 1 with c = 360 f d / lag, lag = (offset - phase) mod 360;
///   sigma = clip(max(index, 0) / scale, 0, sigma_max); u_g = a_g + b_g sum_p w_gp sigma_p; f = F_max u; k = gamma f / l0;
///   K_j = J_m^T diag(k) J_m + sum_i f_i d2l_i/dq2; K_c = (J K_j^-1 J^T)^-1.
/// Output: kxx, kyy, kzz, kxy, kxz, kyz, k_volume (cube root of det), sigma_biceps, sigma_triceps, valid,
/// k_translation_cmd (N/m), k_rotation_cmd (Nm/rad). The two commands are the slave's stiffness: the operator's overall
/// translational and rotational stiffness (mean of the diagonal), c0 + c1 (sigma_biceps + sigma_triceps) / 2 from
/// the calibration, with its relaxed..max span mapped linearly onto the slave's range (default 500-1000 N/m and
/// 20-40 Nm/rad; "commands" of the model file, see CommandMap); without them the translational command is
/// clip(k_volume, 500, 1000) and the rotational one 20.
/// Format 3: kxx..kyz and k_volume are the translational block of K6; the commands map the reduced translational and
/// rotational blocks of K6 (the operator's stiffness, <see cref="HandModel.Scalars"/>) by the spans of "commands"
/// (<see cref="CommandMap.Map"/>); without them the reduced values clipped to the slave's range.
/// A vector without a usable phase (cos = sin = 0) or with K_j not positive definite repeats the last valid
/// output with valid = 0 (all zeros before the first valid one).
/// </remarks>
public sealed class StiffnessProjectionModel
{
    public const string Format1 = "stiffness_projection/1";
    public const string Format2 = "stiffness_projection/2";
    public const string Format3 = HandModel.Format3;
    /// <summary>Hand model with a drive per muscle group and wrist joint (pairs biceps and forearm since 12-01).</summary>
    public const string Format4 = HandModel.Format;
    public const int OutputLength = 17;
    public const int ValidIndex = 9;
    /// <summary>Pair names of formats 1-3; a format-4 file names its own (<see cref="PairNames"/>).</summary>
    public static readonly string[] Pairs = { "biceps", "triceps" };
    public static readonly string[] OutputNames =
    {
        "kxx", "kyy", "kzz", "kxy", "kxz", "kyz", "k_volume", "sigma_biceps", "sigma_triceps", "valid",
        "k_translation_cmd", "k_rotation_cmd",
        // display only (appended 2026-12-14, the indices above are unchanged): rotational diagonal of the hand
        // stiffness (Nm/rad, 0 for formats 1 and 2) and the posture the model used (deg)
        "krx", "kry", "krz", "upper_arm_deg", "elbow_deg",
    };

    /// <summary>Overall stiffness of the operator, Line = C0 + C1 * mean sigma (N/m or Nm/rad, fitted to the
    /// calibration trials; formats 1 and 2, format 3 takes it from the hand model), and the slave command, Eval: the operator's span [HumanLow, HumanHigh] (Line at the relaxed
    /// and the max trials) mapped linearly onto the slave's range [Min, Max] and held at its ends. Without a span
    /// (HumanHigh not above HumanLow), the command is Min.</summary>
    public sealed record CommandMap(double C0, double C1, double Min, double Max, double HumanLow, double HumanHigh)
    {
        public double Line(double[] sigma) => C0 + C1 * 0.5 * (sigma[0] + sigma[1]);
        public double Eval(double[] sigma) => Map(Line(sigma));
        /// <summary>Slave command for an overall stiffness of the operator (the span mapping of Eval).</summary>
        public double Map(double operatorStiffness) => HumanHigh > HumanLow
            ? Min + (Max - Min) * Math.Clamp((operatorStiffness - HumanLow) / (HumanHigh - HumanLow), 0.0, 1.0)
            : Min;
    }

    /// <summary>Slave range (teleoperation repository, SlaveTeleImpedance/slave_config.hpp): translational 500-1000 N/m
    /// (300-700 until 2026-12-08; model files keep the range they were calibrated with); rotational
    /// gain 40-80, i.e. 20-40 Nm/rad (the slave's quaternion orientation law gives half its gain for small angles).
    /// Used when the model file has no command maps.</summary>
    public static readonly double[] SlaveTranslationRange = { 500.0, 1000.0 }, SlaveRotationRange = { 20.0, 40.0 };

    /// <summary>One muscle group: members (muscle indices), driver weights over <see cref="Pairs"/>, u = a + b drive.</summary>
    public sealed record Group(string Name, int[] Members, double[] Weights, double A, double B);

    /// <summary>Index definition of a session (projection/fit_model_from_perturbation.py "index").</summary>
    public sealed class IndexDefinition
    {
        public string Kind { get; set; } = "phase";
        /// <summary>Feature layout: <see cref="InputCosSin"/> (Features[p] = cos, sin indices) or <see cref="InputLag"/>
        /// (Features[p][0] = index of the pair's delay in samples, -1 = pair not read).</summary>
        public string Input { get; set; } = InputCosSin;
        /// <summary>Samples per second and channel of the board (lag input): the true rate, about 4100 with the sweep
        /// firmware.</summary>
        public double SampleRateHz { get; set; } = DefaultSampleRateHz;
        public double DriveHz { get; set; } = 45.0;
        public double SpacingM { get; set; } = 0.02;
        public double LagOffsetDeg { get; set; }
        public string? SingleIndex { get; set; }
        public double SigmaMax { get; set; } = 1.5;
        public double[] Scale { get; set; } = { 1.0, 1.0 };
        public double[] RelaxedPhaseDeg { get; set; } = { 0.0, 0.0 };
        public double[] Direction { get; set; } = { -1.0, -1.0 };
        /// <summary>Upper end (deg) of the window of the phase index per pair: the calibration sets it from the
        /// largest calibrated change (<see cref="WindowHighFromScale"/>); 270 for files without it.</summary>
        public double[] WindowHighDeg { get; set; } = { DefaultWindowHighDeg, DefaultWindowHighDeg };
        public int[][] Features { get; set; } = { new[] { 8, 9 }, new[] { 10, 11 } };  // biceps: clip A, triceps: clip B (11-17)
    }

    private readonly double _gamma;
    private readonly string[] _muscles;
    private readonly double[] _fMax, _l0;
    private readonly ArmModel? _arm;  // null for format 1 (fixed geometry)
    private static readonly string[] Formats = { Format1, Format2, Format3, Format4 };
    private double[,] _j;      // 3 x 4
    private double[,] _jm;     // M x 4
    private double[,,] _h;     // M x 4 x 4
    private readonly int _single;  // index into Pairs, or -1
    private double[]? _last;
    private double? _upperArmDeg, _elbowDeg;  // posture of the last SetPosture (IMUs), else the session posture

    public Group[] Groups { get; private set; }
    public IndexDefinition Index { get; }
    public double SessionUpperArmDeg { get; }
    public double SessionElbowDeg { get; }
    public string Format { get; }
    public JsonNode? FitReport { get; set; }
    public CommandMap? TranslationCommand { get; set; }
    public CommandMap? RotationCommand { get; set; }
    /// <summary>The hand model of a format-3 file, null for formats 1 and 2.</summary>
    public HandModel? Hand { get; }
    /// <summary>Names of the two sensor pairs (index keys of the model file): biceps, triceps (formats 1-3) or the
    /// pairs of the format-4 file (biceps, forearm).</summary>
    public string[] PairNames { get; private set; } = (string[])Pairs.Clone();
    /// <summary>Output names with this model's pair names.</summary>
    public string[] Output => OutputNames.Select(n => n == "sigma_biceps" ? $"sigma_{PairNames[0]}"
        : n == "sigma_triceps" ? $"sigma_{PairNames[1]}" : n).ToArray();

    public string Kind => Index.Kind;
    public int MuscleCount => _fMax.Length;
    public ArmModel? Arm => _arm;

    public StiffnessProjectionModel(string path) : this(JsonDocument.Parse(File.ReadAllText(path)).RootElement) { }

    public StiffnessProjectionModel(JsonElement root)
    {
        Format = root.GetProperty("format").GetString() ?? "";
        if (!Formats.Contains(Format))
            throw new InvalidDataException($"model file format is none of {string.Join(", ", Formats)}");
        _gamma = root.GetProperty("gamma").GetDouble();
        _muscles = root.TryGetProperty("muscles", out var mus)
            ? mus.EnumerateArray().Select(m => m.GetString() ?? "").ToArray()
            : Array.Empty<string>();

        if (Format == Format1)
        {
            _fMax = Vector(root.GetProperty("f_max"));
            _l0 = Vector(root.GetProperty("l0"));
            _j = Matrix(root.GetProperty("J"), 3, 4);
            _jm = Matrix(root.GetProperty("Jm"), _fMax.Length, 4);
            _h = new double[_fMax.Length, 4, 4];
            var h = root.GetProperty("H");
            for (int i = 0; i < _fMax.Length; i++)
            {
                var hi = Matrix(h[i], 4, 4);
                for (int r = 0; r < 4; r++)
                    for (int c = 0; c < 4; c++)
                        _h[i, r, c] = hi[r, c];
            }
            if (root.TryGetProperty("posture", out var p1) && p1.ValueKind == JsonValueKind.Object)
            {
                SessionUpperArmDeg = p1.GetProperty("upper_arm_deg").GetDouble();
                SessionElbowDeg = p1.GetProperty("elbow_deg").GetDouble();
            }
        }
        else if (Format == Format3 || Format == Format4)
        {
            Hand = HandModel.FromJson(root, _gamma);
            PairNames = (string[])Hand.PairNames.Clone();
            _arm = Hand.Arm;
            _fMax = (double[])_arm.FMax.Clone();
            _l0 = (double[])_arm.L0.Clone();
            SessionUpperArmDeg = Hand.UpperArmDeg;
            SessionElbowDeg = Hand.ElbowDeg;
            (_j, _jm, _h) = (new double[3, 4], new double[_fMax.Length, 4], new double[_fMax.Length, 4, 4]);  // unused
            if (root.TryGetProperty("fit", out var fit3) && fit3.ValueKind == JsonValueKind.Object)
                FitReport = JsonNode.Parse(fit3.GetRawText());
        }
        else
        {
            var arm = root.GetProperty("arm");
            _arm = new ArmModel(arm.GetProperty("upper_arm_m").GetDouble(), arm.GetProperty("forearm_m").GetDouble(),
                arm.GetProperty("hand_m").GetDouble());
            if (!_muscles.SequenceEqual(_arm.Names))
                throw new InvalidDataException("muscle list of the model file does not match ArmModel.Muscles");
            _fMax = (double[])_arm.FMax.Clone();
            _l0 = (double[])_arm.L0.Clone();
            var p2 = root.GetProperty("posture");
            SessionUpperArmDeg = p2.GetProperty("upper_arm_deg").GetDouble();
            SessionElbowDeg = p2.GetProperty("elbow_deg").GetDouble();
            (_j, _jm, _h) = Unpack(_arm.Geometry(ArmModel.SessionPosture(SessionUpperArmDeg, SessionElbowDeg)));
            if (root.TryGetProperty("fit", out var fit))
                FitReport = JsonNode.Parse(fit.GetRawText());
        }

        Groups = Hand is not null ? Array.Empty<Group>() : root.GetProperty("groups").EnumerateArray().Select(g =>
        {
            var weights = new double[2];
            foreach (var d in g.GetProperty("drivers").EnumerateObject())
                weights[PairIndex(d.Name)] = d.Value.GetDouble();
            return new Group(g.TryGetProperty("name", out var n) ? n.GetString() ?? "" : "",
                g.GetProperty("members").EnumerateArray().Select(m => m.GetInt32()).ToArray(), weights,
                g.GetProperty("a").GetDouble(), g.GetProperty("b").GetDouble());
        }).ToArray();

        var idx = root.GetProperty("index");
        Index = new IndexDefinition
        {
            Kind = idx.GetProperty("kind").GetString() ?? "phase",
            DriveHz = idx.GetProperty("drive_hz").GetDouble(),
            SpacingM = idx.GetProperty("spacing_m").GetDouble(),
            LagOffsetDeg = idx.GetProperty("lag_offset_deg").GetDouble(),
            SigmaMax = idx.GetProperty("sigma_max").GetDouble(),
            SingleIndex = idx.GetProperty("single_index").ValueKind == JsonValueKind.String
                ? idx.GetProperty("single_index").GetString() : null,
            Input = idx.TryGetProperty("input", out var input) ? input.GetString() ?? InputCosSin : InputCosSin,
            SampleRateHz = idx.TryGetProperty("sample_rate_hz", out var rate) ? rate.GetDouble() : DefaultSampleRateHz,
        };
        for (int p = 0; p < 2; p++)
        {
            Index.Scale[p] = idx.GetProperty("scale").GetProperty(PairNames[p]).GetDouble();
            Index.RelaxedPhaseDeg[p] = idx.GetProperty("relaxed_phase_deg").GetProperty(PairNames[p]).GetDouble();
            if (idx.TryGetProperty("direction", out var dir))
                Index.Direction[p] = dir.GetProperty(PairNames[p]).GetDouble();
            if (idx.TryGetProperty("window_high_deg", out var win) && win.ValueKind == JsonValueKind.Object)
                Index.WindowHighDeg[p] = win.GetProperty(PairNames[p]).GetDouble();
            var f = idx.GetProperty("features").GetProperty(PairNames[p]);
            Index.Features[p] = new[] { f[0].GetInt32(), f.GetArrayLength() > 1 ? f[1].GetInt32() : -1 };
        }
        if (Index.Kind != "phase" && Index.Kind != "speed2")
            throw new InvalidDataException($"unknown index kind '{Index.Kind}'");
        CheckInput(Index.Input, Index.Kind, Index.SampleRateHz);
        if (Index.Input == InputLag)
            Index.WindowHighDeg = new[] { LagWindowHighDeg, LagWindowHighDeg };
        if (root.TryGetProperty("commands", out var cmds) && cmds.ValueKind == JsonValueKind.Object)
        {
            // Files written before the span mapping (calibration blocks before 2026-11-21) have no human_low/high and
            // their min/max clip the operator's stiffness, not the slave's range. Their span is rebuilt as the line
            // from mean sigma 0 (the relaxed reference) to 1 (the scale, the largest calibration index), and the
            // command goes to the slave's range.
            static CommandMap? Map(JsonElement c, string name, double[] slaveRange)
            {
                if (!c.TryGetProperty(name, out var m) || m.ValueKind != JsonValueKind.Object)
                    return null;
                double c0 = m.TryGetProperty("c0", out var a0) ? a0.GetDouble() : 0.0;  // format 3 has no line
                double c1 = m.TryGetProperty("c1", out var a1) ? a1.GetDouble() : 0.0;
                return m.TryGetProperty("human_low", out var low)
                    ? new CommandMap(c0, c1, m.GetProperty("min").GetDouble(), m.GetProperty("max").GetDouble(),
                        low.GetDouble(), m.GetProperty("human_high").GetDouble())
                    : new CommandMap(c0, c1, slaveRange[0], slaveRange[1], c0, c0 + c1);
            }
            TranslationCommand = Map(cmds, "translation", SlaveTranslationRange);
            RotationCommand = Map(cmds, "rotation", SlaveRotationRange);
        }
        _single = Index.SingleIndex is null ? -1 : PairIndex(Index.SingleIndex);
    }

    /// <summary>New format-2 model (written by the PerturbationCalibration block).</summary>
    public StiffnessProjectionModel(ArmModel arm, IEnumerable<Group> groups, IndexDefinition index,
        double sessionUpperArmDeg, double sessionElbowDeg, double gamma = 23.4)
    {
        Format = Format2;
        _gamma = gamma;
        _arm = arm;
        _muscles = arm.Names;
        _fMax = (double[])arm.FMax.Clone();
        _l0 = (double[])arm.L0.Clone();
        Groups = groups.ToArray();
        Index = index;
        SessionUpperArmDeg = sessionUpperArmDeg;
        SessionElbowDeg = sessionElbowDeg;
        _single = index.SingleIndex is null ? -1 : PairIndex(index.SingleIndex);
        (_j, _jm, _h) = Unpack(arm.Geometry(ArmModel.SessionPosture(sessionUpperArmDeg, sessionElbowDeg)));
    }

    /// <summary>New hand model (format 4, written by the PerturbationCalibration block).</summary>
    public StiffnessProjectionModel(HandModel hand, IndexDefinition index)
    {
        Format = Format4;
        Hand = hand;
        PairNames = (string[])hand.PairNames.Clone();
        _gamma = hand.Gamma;
        _arm = hand.Arm;
        _muscles = hand.Arm.Names;
        _fMax = (double[])hand.Arm.FMax.Clone();
        _l0 = (double[])hand.Arm.L0.Clone();
        Groups = Array.Empty<Group>();
        Index = index;
        SessionUpperArmDeg = hand.UpperArmDeg;
        SessionElbowDeg = hand.ElbowDeg;
        _single = index.SingleIndex is null ? -1 : PairIndex(index.SingleIndex);
        (_j, _jm, _h) = (new double[3, 4], new double[_fMax.Length, 4], new double[_fMax.Length, 4, 4]);  // unused
    }

    /// <summary>Evaluates the geometry at a measured posture (formats 2 and 3; format 1 keeps its fixed geometry).</summary>
    public bool SetPosture(Posture posture)
    {
        if (_arm is null)
            return false;
        if (Hand is not null)
            Hand.SetPosture(posture);
        else
            (_j, _jm, _h) = Unpack(_arm.Geometry(posture));
        // upper arm raised forward from vertical (the bone points along -y of the upper-arm frame), elbow flexion
        _upperArmDeg = Math.Atan2(posture.UpperArm[0, 1], posture.UpperArm[2, 1]) * 180.0 / Math.PI;
        _elbowDeg = posture.ElbowAngle * 180.0 / Math.PI;
        return true;
    }

    public void SetGroupParameters(IReadOnlyList<(double A, double B)> parameters)
    {
        Groups = Groups.Select((g, i) => g with { A = parameters[i].A, B = parameters[i].B }).ToArray();
    }

    /// <summary>One feature vector in, one output vector (OutputLength values) out.</summary>
    public double[] Step(IReadOnlyList<double> features)
    {
        var sigma = Sigmas(features);
        if (Hand is not null)
        {
            var output = sigma is null ? null : HandOutput(sigma);
            if (output is null)
                return Held();
            _last = output;
            return (double[])_last.Clone();
        }
        var kc = sigma is null ? null : Stiffness(sigma);
        if (sigma is null || kc is null)
            return Held();
        double det = Det3(kc);
        double volume = det > 0 ? Math.Cbrt(det) : 0.0;
        _last = new[]
        {
            kc[0, 0], kc[1, 1], kc[2, 2], kc[0, 1], kc[0, 2], kc[1, 2], volume, sigma[0], sigma[1], 1.0,
            TranslationCommand?.Eval(sigma) ?? Math.Clamp(volume, SlaveTranslationRange[0], SlaveTranslationRange[1]),
            RotationCommand?.Eval(sigma) ?? SlaveRotationRange[0],
            0.0, 0.0, 0.0, _upperArmDeg ?? SessionUpperArmDeg, _elbowDeg ?? SessionElbowDeg,
        };
        return (double[])_last.Clone();
    }

    private double[] Held()
    {
        var held = _last is null ? new double[OutputLength] : (double[])_last.Clone();
        held[ValidIndex] = 0.0;
        return held;
    }

    /// <summary>Drive of the hand model: mean sigma.</summary>
    public static double Drive(double[] sigma) => 0.5 * (sigma[0] + sigma[1]);

    /// <summary>Hand model output (formats 3 and 4) for given sigmas, or null if K_j is not positive definite.</summary>
    private double[]? HandOutput(double[] sigma)
    {
        var k6 = Hand!.HandStiffness(sigma);
        if (k6 is null)
            return null;
        var kt = HandModel.Block(k6, 0);
        double det = Det3(kt);
        var kr = HandModel.Block(k6, 3);
        double kT = HandModel.Reduce(kt, Hand.Reduction), kR = HandModel.Reduce(kr, Hand.Reduction);
        return new[]
        {
            kt[0, 0], kt[1, 1], kt[2, 2], kt[0, 1], kt[0, 2], kt[1, 2], det > 0 ? Math.Cbrt(det) : 0.0, sigma[0], sigma[1],
            1.0,
            TranslationCommand?.Map(kT) ?? Math.Clamp(kT, SlaveTranslationRange[0], SlaveTranslationRange[1]),
            RotationCommand?.Map(kR) ?? Math.Clamp(kR, SlaveRotationRange[0], SlaveRotationRange[1]),
            kr[0, 0], kr[1, 1], kr[2, 2], _upperArmDeg ?? SessionUpperArmDeg, _elbowDeg ?? SessionElbowDeg,
        };
    }

    /// <summary>Phase (deg) of each pair (biceps, triceps), null where the pair has no usable phase.</summary>
    public double?[] Phases(IReadOnlyList<double> features)
    {
        var phase = new double?[2];
        for (int p = 0; p < 2; p++)
            phase[p] = PhaseOf(Index, p, features);
        return phase;
    }

    /// <summary>Phase (deg) of pair p in a feature vector, or null: cos/sin features without a usable phase, a delay
    /// of 0 (CrossCorrelation found no usable peak, or a peak at zero lag) or a pair that is not read (index -1) or
    /// beyond a short vector. Lag input: the phase the delay gives at the reference frequency, 360 DriveHz lag /
    /// SampleRateHz; negative delays are valid (CrossCorrelation with a symmetric range, Lags:-36:36: the biceps delay
    /// of 12-03 went from -16 samples relaxed to +5 at max).</summary>
    public static double? PhaseOf(IndexDefinition index, int p, IReadOnlyList<double> features)
    {
        var f = index.Features[p];
        if (index.Input == InputLag)
        {
            int li = f[0];
            if (li < 0 || li >= features.Count || !double.IsFinite(features[li]) || features[li] == 0)
                return null;
            return 360.0 * index.DriveHz * features[li] / index.SampleRateHz;
        }
        int ci = f[0], si = f.Length > 1 ? f[1] : -1;
        if (ci < 0 || si < 0 || Math.Max(ci, si) >= features.Count)
            return null;  // short vector: no phase
        double c = features[ci], s = features[si];
        return c * c + s * s > 0.25 ? Math.Atan2(s, c) * 180.0 / Math.PI : null;
    }

    /// <summary>Checks an index input: cossin or lag; lag only with kind phase (speed2 reads a phase lag offset) and a
    /// positive sample rate.</summary>
    public static void CheckInput(string input, string kind, double sampleRateHz)
    {
        if (input != InputCosSin && input != InputLag)
            throw new InvalidDataException($"unknown index input '{input}' (cossin or lag)");
        if (input == InputLag && kind != "phase")
            throw new InvalidDataException("index input lag needs index kind phase");
        if (input == InputLag && !(sampleRateHz > 0))
            throw new InvalidDataException("index input lag needs a positive sample_rate_hz");
    }

    /// <summary>sigma per pair (biceps, triceps), or null if a needed pair has no phase.</summary>
    public double[]? Sigmas(IReadOnlyList<double> features)
    {
        var phase = Phases(features);
        var raw = new double?[2];
        for (int p = 0; p < 2; p++)
            if (phase[p] is double ph)
                raw[p] = RawIndex(Index, p, ph);
        if (_single >= 0)
            raw[0] = raw[1] = raw[_single];
        if (raw[0] is null || raw[1] is null)
            return null;
        var sigma = new double[2];
        for (int p = 0; p < 2; p++)
            sigma[p] = Math.Min(Math.Max(raw[p]!.Value, 0.0) / Index.Scale[p], Index.SigmaMax);
        return sigma;
    }

    /// <summary>Raw index of pair p (0 = biceps, 1 = triceps) at a phase, relative to the relaxed reference.</summary>
    public static double RawIndex(IndexDefinition index, int p, double phaseDeg)
    {
        double relaxedDeg = index.RelaxedPhaseDeg[p];
        if (index.Kind == "phase")
            return WrapIndexDeg(index.Direction[p] * (phaseDeg - relaxedDeg), index.WindowHighDeg[p]);
        double lag = Mod360(index.LagOffsetDeg - phaseDeg);
        double lagRelaxed = Mod360(index.LagOffsetDeg - relaxedDeg);
        double ratio = Math.Max(lagRelaxed, 1.0) / Math.Max(lag, 1.0);  // c / c_relaxed, c = 360 f d / lag
        return ratio * ratio - 1.0;
    }

    /// <summary>K_c (3 x 3) for given sigmas, or null if K_j is not positive definite (formats 1 and 2; format 3:
    /// <see cref="Hand"/>).</summary>
    public double[,]? Stiffness(double[] sigma) => Hand is null
        ? Stiffness(sigma, Groups, _j, _jm, _h)
        : throw new InvalidOperationException("a format-3 model computes the hand stiffness with Hand");

    /// <summary>K_c for given sigmas, group parameters and geometry (used by the calibration fit).</summary>
    public double[,]? Stiffness(double[] sigma, IReadOnlyList<Group> groups, double[,] j, double[,] jm, double[,,] h)
    {
        int m = _fMax.Length;
        var u = new double[m];
        foreach (var g in groups)
        {
            double level = g.A + g.B * (g.Weights[0] * sigma[0] + g.Weights[1] * sigma[1]);
            foreach (var i in g.Members) u[i] = level;
        }
        var kj = new double[4, 4];
        for (int i = 0; i < m; i++)
        {
            double f = _fMax[i] * u[i];
            double k = _gamma * f / _l0[i];
            for (int r = 0; r < 4; r++)
                for (int c = 0; c < 4; c++)
                    kj[r, c] += k * jm[i, r] * jm[i, c] + f * h[i, r, c];
        }
        for (int r = 0; r < 4; r++)
            for (int c = r + 1; c < 4; c++)
                kj[r, c] = kj[c, r] = 0.5 * (kj[r, c] + kj[c, r]);

        var l = Cholesky(kj);
        if (l is null) return null;
        // compliance at the hand: C = J K_j^-1 J^T
        var x = new double[4, 3];
        for (int col = 0; col < 3; col++)
        {
            var rhs = new double[4];
            for (int r = 0; r < 4; r++) rhs[r] = j[col, r];
            var sol = CholeskySolve(l, rhs);
            for (int r = 0; r < 4; r++) x[r, col] = sol[r];
        }
        var comp = new double[3, 3];
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                for (int k = 0; k < 4; k++)
                    comp[r, c] += j[r, k] * x[k, c];
        var kc = Inverse3(comp);
        if (kc is null) return null;
        for (int r = 0; r < 3; r++)
            for (int c = r + 1; c < 3; c++)
                kc[r, c] = kc[c, r] = 0.5 * (kc[r, c] + kc[c, r]);
        return kc;
    }

    // --- session reference ---

    /// <summary>Minimum phase change (deg) between the relaxed and the tense capture that sets an index direction.</summary>
    public const double MinDirectionChangeDeg = 2.0;

    /// <summary>Index inputs: cos/sin features of the lock-in firmware, or the CrossCorrelation delay in samples.</summary>
    public const string InputCosSin = "cossin", InputLag = "lag";
    public const double DefaultSampleRateHz = 4100.0;
    /// <summary>Window high end of a lag input: -180..180 deg holds every delay of the 1..36 sample search (max 142 deg
    /// at 45 Hz) without wrapping.</summary>
    public const double LagWindowHighDeg = 180.0;

    /// <summary>Sets the relaxed reference phase of each pair that has one; returns what changed.</summary>
    public string SetRelaxed(double?[] meanPhaseDeg)
    {
        var msg = new List<string>();
        for (int p = 0; p < 2; p++)
        {
            if (meanPhaseDeg[p] is not double v)
            {
                msg.Add($"{PairNames[p]}: no phase, relaxed reference kept at {Index.RelaxedPhaseDeg[p]:F1} deg");
                continue;
            }
            msg.Add($"{PairNames[p]}: relaxed reference {Index.RelaxedPhaseDeg[p]:F1} -> {v:F1} deg");
            Index.RelaxedPhaseDeg[p] = v;
        }
        return string.Join("; ", msg);
    }

    /// <summary>Sets the index direction of each pair from a tense capture: the calibration direction is kept when
    /// the index rises in it (a change up to the pair's window high end, see <see cref="WrapIndexDeg"/>) and reversed
    /// when the phase moved the other way. A change below <see cref="MinDirectionChangeDeg"/> keeps the
    /// direction.</summary>
    public string SetDirectionFromTense(double?[] meanPhaseDeg)
    {
        var msg = new List<string>();
        for (int p = 0; p < 2; p++)
        {
            if (meanPhaseDeg[p] is not double v)
            {
                msg.Add($"{PairNames[p]}: no phase, direction kept at {Index.Direction[p]:+0;-0}");
                continue;
            }
            double change = WrapIndexDeg(Index.Direction[p] * (v - Index.RelaxedPhaseDeg[p]), Index.WindowHighDeg[p]);
            if (Math.Abs(change) < MinDirectionChangeDeg)
            {
                msg.Add($"{PairNames[p]}: change {change:F1} deg too small, direction kept at {Index.Direction[p]:+0;-0}");
                continue;
            }
            if (change < 0)
                Index.Direction[p] = -Index.Direction[p];
            msg.Add($"{PairNames[p]}: index change {Math.Abs(change):F1} deg, direction {Index.Direction[p]:+0;-0}");
        }
        return string.Join("; ", msg);
    }

    // --- model file ---

    /// <summary>Model file in format 2 or 3 (format-1 models cannot be re-saved: they have no arm lengths).</summary>
    public JsonObject ToJson()
    {
        if (_arm is null)
            throw new InvalidOperationException("a format-1 model has no arm lengths; refit or re-export it as format 2");
        if (Hand is not null)
        {
            var root = new JsonObject
            {
                ["format"] = Format4,
                ["output"] = new JsonArray(Output.Select(n => (JsonNode)n).ToArray()),
                ["gamma"] = _gamma,
                ["muscles"] = new JsonArray(_muscles.Select(n => (JsonNode)n).ToArray()),
            };
            foreach (var (key, node) in Hand.ToJson().ToList())
                root[key] = node?.DeepClone();
            root["index"] = IndexJson();
            root["fit"] = FitReport?.DeepClone();
            root["commands"] = TranslationCommand is null && RotationCommand is null ? null : new JsonObject
            {
                ["translation"] = CommandJson(TranslationCommand, "N/m", true),
                ["rotation"] = CommandJson(RotationCommand, "Nm/rad", true),
            };
            return root;
        }
        var groups = new JsonArray();
        foreach (var g in Groups)
        {
            var drivers = new JsonObject();
            for (int p = 0; p < 2; p++)
                if (g.Weights[p] != 0)
                    drivers[Pairs[p]] = g.Weights[p];
            groups.Add(new JsonObject
            {
                ["name"] = g.Name, ["members"] = new JsonArray(g.Members.Select(i => (JsonNode)i).ToArray()),
                ["drivers"] = drivers, ["a"] = g.A, ["b"] = g.B,
            });
        }
        return new JsonObject
        {
            ["format"] = Format2,
            ["output"] = new JsonArray(OutputNames.Select(n => (JsonNode)n).ToArray()),
            ["gamma"] = _gamma,
            ["muscles"] = new JsonArray(_muscles.Select(n => (JsonNode)n).ToArray()),
            ["arm"] = new JsonObject
            {
                ["upper_arm_m"] = _arm.UpperArmM, ["forearm_m"] = _arm.ForearmM, ["hand_m"] = _arm.HandM,
            },
            ["posture"] = new JsonObject { ["upper_arm_deg"] = SessionUpperArmDeg, ["elbow_deg"] = SessionElbowDeg },
            ["groups"] = groups,
            ["index"] = IndexJson(),
            ["fit"] = FitReport?.DeepClone(),
            ["commands"] = TranslationCommand is null && RotationCommand is null ? null : new JsonObject
            {
                ["translation"] = CommandJson(TranslationCommand, "N/m"),
                ["rotation"] = CommandJson(RotationCommand, "Nm/rad"),
            },
        };
    }

    private JsonObject IndexJson()
    {
        JsonObject PerPair(double[] v) => new() { [PairNames[0]] = v[0], [PairNames[1]] = v[1] };
        return new JsonObject
        {
            ["kind"] = Index.Kind, ["input"] = Index.Input, ["sample_rate_hz"] = Index.SampleRateHz,
            ["drive_hz"] = Index.DriveHz, ["spacing_m"] = Index.SpacingM,
            ["lag_offset_deg"] = Index.LagOffsetDeg, ["single_index"] = Index.SingleIndex,
            ["scale"] = PerPair(Index.Scale), ["relaxed_phase_deg"] = PerPair(Index.RelaxedPhaseDeg),
            ["direction"] = PerPair(Index.Direction), ["window_high_deg"] = PerPair(Index.WindowHighDeg),
            ["sigma_max"] = Index.SigmaMax,
            ["features"] = new JsonObject
            {
                [PairNames[0]] = new JsonArray(Index.Features[0][0], Index.Features[0][1]),
                [PairNames[1]] = new JsonArray(Index.Features[1][0], Index.Features[1][1]),
            },
        };
    }

    private static JsonObject? CommandJson(CommandMap? c, string unit, bool hand = false) => c is null ? null : hand
        ? new JsonObject
        {
            ["human_low"] = c.HumanLow, ["human_high"] = c.HumanHigh, ["min"] = c.Min, ["max"] = c.Max, ["unit"] = unit,
            ["input"] = "operator: reduced block of the projected 6x6 hand stiffness; slave command: "
                        + "human_low..human_high mapped linearly onto min..max",
        }
        : new JsonObject
        {
            ["c0"] = c.C0, ["c1"] = c.C1, ["human_low"] = c.HumanLow, ["human_high"] = c.HumanHigh, ["min"] = c.Min,
            ["max"] = c.Max, ["unit"] = unit,
            ["input"] = "operator: c0 + c1 * mean of sigma_biceps and sigma_triceps; slave command: human_low..human_high "
                        + "mapped linearly onto min..max",
        };

    /// <summary>Writes the model file; an existing file is kept as &lt;path&gt;.bak.</summary>
    public void Save(string path)
    {
        var text = ToJson().ToJsonString(new JsonSerializerOptions { WriteIndented = true });
        var dir = Path.GetDirectoryName(Path.GetFullPath(path));
        if (dir is not null)
            Directory.CreateDirectory(dir);
        if (File.Exists(path))
            File.Copy(path, path + ".bak", overwrite: true);
        var tmp = path + ".tmp";
        File.WriteAllText(tmp, text);
        File.Move(tmp, path, overwrite: true);
    }

    // --- helpers ---

    /// <summary>Slot of a pair name: biceps 0; triceps (formats 1-3) or forearm (format 4) 1.</summary>
    public static int PairIndex(string name) => name switch
    {
        "biceps" => 0,
        "triceps" or "forearm" => 1,
        _ => throw new InvalidDataException($"unknown index '{name}'"),
    };

    public static double Mod360(double a) => a - 360.0 * Math.Floor(a / 360.0);

    public static double WrapDeg(double a) => Mod360(a + 180.0) - 180.0;

    /// <summary>Upper end (deg) of the window of the phase index for files without window_high_deg, and the window
    /// the calibration uses before it knows the scale.</summary>
    public const double DefaultWindowHighDeg = 270.0;

    /// <summary>Wraps a signed phase change into [high - 360, high) deg. With 270 a change of up to 270 deg in the
    /// contraction direction counts (triceps, run of 11-17: +212 deg at max effort, read as -148 deg by
    /// <see cref="WrapDeg"/>), but a change of more than 90 deg the other way reads as a large index (clip A, run of
    /// 11-25: 4 % of the packets 96 to 177 deg the other way at a scale of 11 deg, each read as maximal); a pair with a
    /// small calibrated change gets a lower high end (<see cref="WindowHighFromScale"/>).</summary>
    public static double WrapIndexDeg(double a, double highDeg = DefaultWindowHighDeg) =>
        Mod360(a + 360.0 - highDeg) - (360.0 - highDeg);

    /// <summary>Window high end for a pair from its calibrated scale (largest index over the calibration trials):
    /// 1.5 x scale, within 180..270 deg (180 = symmetric window for scales up to 120 deg).</summary>
    public static double WindowHighFromScale(double scaleDeg) => Math.Clamp(1.5 * scaleDeg, 180.0, DefaultWindowHighDeg);

    /// <summary>Circular mean of angles in degrees, or null for an empty list.</summary>
    public static double? CircularMeanDeg(IEnumerable<double> deg)
    {
        double c = 0, s = 0;
        int n = 0;
        foreach (var d in deg)
        {
            c += Math.Cos(d * Math.PI / 180.0);
            s += Math.Sin(d * Math.PI / 180.0);
            n++;
        }
        return n == 0 ? null : Math.Atan2(s, c) * 180.0 / Math.PI;
    }

    /// <summary>Circular standard deviation of angles in degrees, sqrt(-2 ln R), or null for an empty list.</summary>
    public static double? CircularSpreadDeg(IEnumerable<double> deg)
    {
        double c = 0, s = 0;
        int n = 0;
        foreach (var d in deg)
        {
            c += Math.Cos(d * Math.PI / 180.0);
            s += Math.Sin(d * Math.PI / 180.0);
            n++;
        }
        if (n == 0)
            return null;
        double r = Math.Sqrt(c * c + s * s) / n;
        return Math.Sqrt(Math.Max(-2.0 * Math.Log(Math.Max(r, 1e-12)), 0.0)) * 180.0 / Math.PI;
    }

    public static (double[,] J, double[,] Jm, double[,,] H) Unpack(ArmGeometry g) => (g.J, g.Jm, g.H);

    private static double[] Vector(JsonElement e)
    {
        var v = new double[e.GetArrayLength()];
        for (int i = 0; i < v.Length; i++) v[i] = e[i].GetDouble();
        return v;
    }

    private static double[,] Matrix(JsonElement e, int rows, int cols)
    {
        if (e.GetArrayLength() != rows)
            throw new InvalidDataException($"expected {rows} rows, got {e.GetArrayLength()}");
        var m = new double[rows, cols];
        for (int r = 0; r < rows; r++)
            for (int c = 0; c < cols; c++)
                m[r, c] = e[r][c].GetDouble();
        return m;
    }

    private static double[,]? Cholesky(double[,] a)
    {
        int n = a.GetLength(0);
        var l = new double[n, n];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j <= i; j++)
            {
                double s = a[i, j];
                for (int k = 0; k < j; k++) s -= l[i, k] * l[j, k];
                if (i == j)
                {
                    if (s <= 0) return null;
                    l[i, i] = Math.Sqrt(s);
                }
                else
                {
                    l[i, j] = s / l[j, j];
                }
            }
        }
        return l;
    }

    private static double[] CholeskySolve(double[,] l, double[] b)
    {
        int n = b.Length;
        var y = new double[n];
        for (int i = 0; i < n; i++)
        {
            double s = b[i];
            for (int k = 0; k < i; k++) s -= l[i, k] * y[k];
            y[i] = s / l[i, i];
        }
        var x = new double[n];
        for (int i = n - 1; i >= 0; i--)
        {
            double s = y[i];
            for (int k = i + 1; k < n; k++) s -= l[k, i] * x[k];
            x[i] = s / l[i, i];
        }
        return x;
    }

    public static double Det3(double[,] m) =>
        m[0, 0] * (m[1, 1] * m[2, 2] - m[1, 2] * m[2, 1])
        - m[0, 1] * (m[1, 0] * m[2, 2] - m[1, 2] * m[2, 0])
        + m[0, 2] * (m[1, 0] * m[2, 1] - m[1, 1] * m[2, 0]);

    public static double[,]? Inverse3(double[,] m)
    {
        double det = Det3(m);
        if (det == 0 || double.IsNaN(det)) return null;
        var inv = new double[3, 3];
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
            {
                int r1 = (c + 1) % 3, r2 = (c + 2) % 3, c1 = (r + 1) % 3, c2 = (r + 2) % 3;
                inv[r, c] = (m[r1, c1] * m[r2, c2] - m[r1, c2] * m[r2, c1]) / det;
            }
        return inv;
    }
}

/// <summary>Collects the pair phases over a capture (session reference, calibration trial) and averages them.</summary>
public sealed class PhaseCapture
{
    private readonly List<double>[] _phases = { new(), new() };

    public int[] Counts => new[] { _phases[0].Count, _phases[1].Count };

    /// <summary>Feature vectors added, with or without a phase.</summary>
    public int Total { get; private set; }

    public void Add(double?[] phases)
    {
        Total++;
        for (int p = 0; p < 2; p++)
            if (phases[p] is double v)
                _phases[p].Add(v);
    }

    /// <summary>Circular mean per pair (deg), null for a pair without phases.</summary>
    public double?[] Mean() => new[]
    {
        StiffnessProjectionModel.CircularMeanDeg(_phases[0]), StiffnessProjectionModel.CircularMeanDeg(_phases[1]),
    };

    /// <summary>Circular standard deviation per pair (deg), null for a pair without phases.</summary>
    public double?[] Spread() => new[]
    {
        StiffnessProjectionModel.CircularSpreadDeg(_phases[0]), StiffnessProjectionModel.CircularSpreadDeg(_phases[1]),
    };

    public void Clear()
    {
        _phases[0].Clear();
        _phases[1].Clear();
        Total = 0;
    }
}

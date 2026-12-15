using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;
using MOSAIC.Models.Elastography;

// Checks of the projection blocks. Usage: dotnet run -- <body_model.json>
internal static class Program
{
    private static int _fails;
    private static readonly MatrixBuilder<double> M = Matrix<double>.Build;
    private static readonly VectorBuilder<double> V = Vector<double>.Build;

    private static void Check(string what, bool ok, string detail = "")
    {
        Console.WriteLine($"{(ok ? "PASS" : "FAIL")} {what} {detail}");
        if (!ok) _fails++;
    }

    private static Matrix<double> Rot(Vector<double> axis, double angle)
    {
        var a = axis / axis.L2Norm();
        var k = M.DenseOfArray(new[,] { { 0, -a[2], a[1] }, { a[2], 0, -a[0] }, { -a[1], a[0], 0 } });
        return M.DenseIdentity(3) + Math.Sin(angle) * k + (1 - Math.Cos(angle)) * k * k;
    }

    private static double[] Quat(Matrix<double> r)
    {
        // rotation matrix -> (w, x, y, z), for rotations away from 180 deg
        double w = Math.Sqrt(Math.Max(0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2;
        return new[] { w, (r[2, 1] - r[1, 2]) / (4 * w), (r[0, 2] - r[2, 0]) / (4 * w), (r[1, 0] - r[0, 1]) / (4 * w) };
    }

    /// <summary>BodyRig output for absolute segment rotations and link vectors (BodySegment.UpdateOrientation).</summary>
    private static Vector<double> Rig(Matrix<double> rUa, Matrix<double> rFa, Vector<double> lUa, Vector<double> lFa)
    {
        var elbow = rUa * lUa;
        var wrist = elbow + rFa * lFa;
        return V.DenseOfEnumerable(Quat(rUa).Concat(elbow).Concat(Quat(rFa)).Concat(wrist));
    }

    private static int Main(string[] args)
    {
        string modelPath = args.Length > 0 ? args[0] : "../../../../projection/body_model_mobl_arms.json";
        var body = new BodyModel(modelPath);
        var links = System.Text.Json.JsonDocument.Parse(File.ReadAllText(modelPath)).RootElement.GetProperty("links");
        Vector<double> Link(string s) => V.DenseOfEnumerable(links.GetProperty(s).EnumerateArray().Select(e => e.GetDouble()));
        var lUa = Link("upper_arm");
        var lFa = Link("forearm");
        var ex = V.Dense(new[] { 1.0, 0, 0 });
        var ey = V.Dense(new[] { 0, 1.0, 0 });
        var ez = V.Dense(new[] { 0, 0, 1.0 });

        // 1. quaternion convention of ArmModel.QuaternionToMatrix = BodyRig (q * v): 90 deg about z takes x to y
        var rz = M.DenseOfArray(ArmModel.QuaternionToMatrix(new[] { Math.Sqrt(0.5), 0, 0, Math.Sqrt(0.5) }));
        Check("quaternion convention", (rz * ex - ey).L2Norm() < 1e-12);
        var r0 = Rot(V.Dense(new[] { 0.3, -0.5, 0.8 }), 0.7);
        Check("matrix -> quaternion -> matrix", (M.DenseOfArray(ArmModel.QuaternionToMatrix(Quat(r0))) - r0).FrobeniusNorm() < 1e-12);

        // 2. WaveSpeed: v = 0.02 * 4100 / |lag|, clipped lags, 0 keeps the last value
        var speed = WaveSpeed.ConfigureInput(null!, new JsonModel { Name = "Speed", Params = new object[] { "features:0;3" } });
        speed.Receive(speed, V.Dense(new[] { 4.0, 1025, 0, 0, 0, 0 }));
        Check("WaveSpeed waits for every pair", speed.Last is null);
        speed.Receive(speed, V.Dense(new[] { 0.0, 0, 0, -8, 512, 0 }));
        var v1 = (Vector<double>)speed.Last!;
        Check("WaveSpeed values", Math.Abs(v1[0] - 20.5) < 1e-12 && Math.Abs(v1[1] - 10.25) < 1e-12, $"{v1[0]} {v1[1]} m/s");
        speed.Receive(speed, V.Dense(new[] { 0.4, 0, 0, 100, 0, 0 }));
        v1 = (Vector<double>)speed.Last!;
        Check("WaveSpeed lag 0 keeps, lag > lag_max clipped", Math.Abs(v1[0] - 20.5) < 1e-12 && Math.Abs(v1[1] - 82.0 / 36) < 1e-12);
        speed.Receive(speed, V.Dense(new[] { -1.0, 0, 0, 2, 0, 0 }));  // vibrator off: +-1, 2 samples are not a wave
        v1 = (Vector<double>)speed.Last!;
        Check("WaveSpeed lag below lag_min (3) keeps the last speed", Math.Abs(v1[0] - 20.5) < 1e-12 && Math.Abs(v1[1] - 82.0 / 36) < 1e-12);

        // 3. MuscleStiffness: k = 3 rho v^2 PCSA / l_opt
        var muscles = MuscleStiffness.ConfigureInput(null!, new JsonModel { Name = "Muscles", Params = new object[] { modelPath } });
        muscles.Receive(speed, V.Dense(new[] { 5.0, 3.0 }));
        var k = (Vector<double>)muscles.Last!;
        bool kOk = true;
        for (int i = 0; i < body.Muscles.Length; i++)
        {
            var m = body.Muscles[i];
            double v = m.Pair == 0 ? 5.0 : 3.0;
            kOk &= Math.Abs(k[i] - 3 * 1060 * v * v * m.PcsaCm2 * 1e-4 / m.LoptM) < 1e-9;
        }
        Check("MuscleStiffness", kOk, string.Join(", ", body.Muscles.Select((m, i) => $"{m.Name} {k[i]:F0}")) + " N/m");

        // 4. MuscleGeometry against the length change of each muscle path: J = -dl/dtheta
        var torsoRpy = new[] { 5.0, -10.0, 20.0 };
        var rUa = Rot(V.Dense(new[] { 0.2, 0.1, 1.0 }), 0.6);
        var rFa = rUa * Rot(V.Dense(new[] { 0.05, 0.04, 1.0 }), 1.4);
        var geometry = MuscleGeometry.ConfigureInput(null!, new JsonModel
        {
            Name = "Geometry", Params = new object[] { modelPath, "segments:0;1", "torso:5;-10;20" },
        });
        var rig = Rig(rUa, rFa, lUa, lFa);
        geometry.Receive(geometry, rig);
        var jm = BlockParams.Mat((Vector<double>)geometry.Last!, 6);
        var rot = new List<Matrix<double>> { MuscleGeometry.FromRpy(torsoRpy), rUa, rFa };
        var org = new List<Vector<double>> { V.Dense(3), V.Dense(3), rUa * lUa };
        double Length(int i, int joint, Vector<double> axis, double d)
        {
            var path = body.Muscles[i].Path;
            int s = body.Joints[joint].Segment;
            double l = 0;
            Vector<double>? last = null;
            foreach (var p in path)
            {
                var x = org[p.Segment] + rot[p.Segment] * V.DenseOfArray(p.P);
                if (p.Segment >= s)
                    x = org[s] + Rot(axis, d) * (x - org[s]);
                if (last is not null)
                    l += (x - last).L2Norm();
                last = x;
            }
            return l;
        }
        double worst = 0;
        for (int i = 0; i < body.Muscles.Length; i++)
            for (int n = 0; n < 2; n++)
                foreach (var (axis, a) in new[] { (ex, 0), (ey, 1), (ez, 2) })
                {
                    double fd = -(Length(i, n, axis, 1e-6) - Length(i, n, axis, -1e-6)) / 2e-6;
                    worst = Math.Max(worst, Math.Abs(fd - jm[i, 3 * n + a]));
                }
        Check("MuscleGeometry = -d(path length)/d(angle)", worst < 1e-8, $"(largest error {worst:E1} m)");

        // 5. JointStiffness = J^T diag(k) J through the two named inputs
        var joints = JointStiffness.ConfigureInput(null!, new JsonModel { Name = "Joints", Params = new object[] { "stiffness:Muscles", "jacobian:Geometry" } });
        joints.Receive(muscles, k);
        Check("JointStiffness waits for the Jacobian", joints.Last is null);
        joints.Receive(geometry, geometry.Last!);
        var kj = BlockParams.Mat((Vector<double>)joints.Last!, 6);
        var kRef = M.Dense(6, 6);
        for (int i = 0; i < k.Count; i++)
            kRef += k[i] * jm.Row(i).ToColumnMatrix() * jm.Row(i).ToRowMatrix();
        Check("JointStiffness = sum k_i J_i^T J_i", (kj - kRef).FrobeniusNorm() < 1e-9 * kRef.FrobeniusNorm());
        Check("K_joint symmetric, eigenvalues >= 0", (kj - kj.Transpose()).FrobeniusNorm() < 1e-9 && kj.Evd().EigenValues.All(e => e.Real > -1e-9));

        // 6. ArmJacobian against the hand motion for small joint rotations (shoulder turns both segments)
        var hand = V.Dense(new[] { 0.0, -0.07, 0.0 });
        var arm = ArmJacobian.ConfigureInput(null!, new JsonModel { Name = "Arm", Params = new object[] { "segments:0;1", "hand:0;-0.07;0" } });
        arm.Receive(arm, rig);
        var armOut = (Vector<double>)arm.Last!;
        var ja = BlockParams.Mat(armOut.SubVector(3, 36), 6);
        Vector<double> Hand(Matrix<double> ua, Matrix<double> fa) => ua * lUa + fa * lFa + fa * hand;
        Check("ArmJacobian hand point", (armOut.SubVector(0, 3) - Hand(rUa, rFa)).L2Norm() < 1e-9);
        worst = 0;
        foreach (var (axis, a) in new[] { (ex, 0), (ey, 1), (ez, 2) })
        {
            var r = Rot(axis, 1e-6);
            var rm = Rot(axis, -1e-6);
            var dGh = (Hand(r * rUa, r * rFa) - Hand(rm * rUa, rm * rFa)) / 2e-6;
            var elbow = rUa * lUa;
            var dEl = (Hand(rUa, r * rFa) - Hand(rUa, rm * rFa)) / 2e-6;
            worst = Math.Max(worst, (dGh - ja.Column(a).SubVector(0, 3)).L2Norm());
            worst = Math.Max(worst, (dEl - ja.Column(3 + a).SubVector(0, 3)).L2Norm());
            worst = Math.Max(worst, (ja.Column(a).SubVector(3, 3) - axis).L2Norm() + (ja.Column(3 + a).SubVector(3, 3) - axis).L2Norm());
            _ = elbow;
        }
        Check("ArmJacobian = hand motion per joint rotation", worst < 1e-8, $"(largest error {worst:E1} m)");
        Check("ArmJacobian rank 5", ja.Rank() == 5);

        // 7. RobotToJoint: J^T K6 J, K6 from kt/kr file and from the stiffness input
        string file = Path.Combine(Path.GetTempPath(), "robot_to_joint_check.json");
        File.WriteAllText(file, "{\"kt\": [[600,10,0],[10,500,5],[0,5,400]], \"kr\": [[20,0,0],[0,25,1],[0,1,30]]}");
        var toJoint = RobotToJoint.ConfigureInput(null!, new JsonModel { Name = "JointFromRobot", Params = new object[] { file, "jacobian:Arm", "stiffness:Calibration" } });
        toJoint.Receive(arm, armOut);
        var k6 = RobotToJoint.Load(file);
        var kq = BlockParams.Mat(((Vector<double>)toJoint.Last!).SubVector(2, 36), 6);
        Check("RobotToJoint = J^T K6 J (file kt, kr)", (kq - ja.Transpose() * k6 * ja).FrobeniusNorm() < 1e-9 && k6[0, 1] == 10 && k6[4, 5] == 1 && k6[0, 3] == 0);
        File.Delete(file);
        // calibration trials: one output per trial with the latest J_arm, empty handle and unidentified trials skipped
        var fromCal = RobotToJoint.ConfigureInput(null!, new JsonModel { Name = "JointFromRobot", Params = new object[] { "", "jacobian:Arm", "stiffness:Calibration" } });
        var cal = new Stub("Calibration");
        fromCal.Receive(arm, armOut);
        Check("RobotToJoint waits for a trial", fromCal.Last is null);
        fromCal.Receive(cal, V.Dense(new double[] { 1, -1, 12, 40, 35, 60, 5, 0, 0, 2, 2, 2, 0, 0, 0 }));
        Check("RobotToJoint skips the empty handle", fromCal.Last is null);
        fromCal.Receive(cal, V.Dense(new double[] { 2, 0, 12, 600, 500, 400, 10, 0, 5, 20, 25, 30, 0, 0, 1 }));
        var trialOut = (Vector<double>)fromCal.Last!;
        Check("RobotToJoint per calibration trial", trialOut[0] == 2 && trialOut[1] == 0
            && (BlockParams.Mat(trialOut.SubVector(2, 36), 6) - kq).FrobeniusNorm() < 1e-9);
        fromCal.Receive(cal, V.Dense(new double[] { 3, 0.5, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 }));
        Check("RobotToJoint skips a trial without stiffness", ((Vector<double>)fromCal.Last!)[0] == 2);

        // 8. ArmPosture: IMUs strapped x along the bone to the hand, -y forward, each with its own compass heading; the
        //    posture must not depend on the heading, and must match the segment frames it came from
        var posture = ArmPosture.ConfigureInput(null!, new JsonModel { Name = "Posture", Params = new object[] { modelPath, "posture:90;90" } });
        posture.Receive(posture, V.Dense(new[] { 1.0, 2, 3, 4, 5, 6 }));  // no IMU yet: session posture
        var p0 = (Vector<double>)posture.Last!;
        Check("ArmPosture session posture without IMUs", Math.Abs(p0[14] - 90) < 1e-9 && Math.Abs(p0[15] - 90) < 1e-9);
        var mount = M.DenseOfArray(new double[,] { { 0, -1, 0 }, { -1, 0, 0 }, { 0, 0, -1 } });  // IMU axes in segment axes
        var rnd = new Random(1);
        worst = 0;
        double worstPos = 0;
        foreach (var (t, e) in new[] { (0.0, 0.0), (20.0, 90.0), (90.0, 90.0), (45.0, 60.0), (100.0, 30.0), (-15.0, 120.0) })
        {
            double tr = t * Math.PI / 180, er = e * Math.PI / 180;
            var expect = ArmPosture.Compute(tr, er, lUa, lFa);
            var rSegUa = ArmPosture.Torso * Rot(ez, tr);
            var rSegFa = ArmPosture.Torso * Rot(ez, tr + er);
            var imuUa = Rot(ez, rnd.NextDouble() * 6.28) * rSegUa * mount;  // own compass per IMU
            var imuFa = Rot(ez, rnd.NextDouble() * 6.28) * rSegFa * mount;
            posture.Receive(posture, V.DenseOfEnumerable(ArmPosture.Quaternion(imuUa).Concat(ArmPosture.Quaternion(imuFa))));
            var got = (Vector<double>)posture.Last!;
            worst = Math.Max(worst, Math.Max(Math.Abs(got[14] - t), Math.Abs(Math.IEEERemainder(got[15] - e, 360))));
            worstPos = Math.Max(worstPos, (got.SubVector(0, 14) - expect.SubVector(0, 14)).L2Norm());
            // the rig vector reproduces the segment rotations
            worstPos = Math.Max(worstPos, (ArmJacobian.Rotation(got, 1) - rSegFa).FrobeniusNorm());
        }
        Check("ArmPosture angles with random compass per IMU", worst < 1e-9, $"(largest error {worst:E1} deg)");
        Check("ArmPosture frames and positions", worstPos < 1e-9);

        // 9. moment arms at a reference posture: arm hanging, elbow 90 deg (MoBL axes: x forward, y up, z right)
        var g = MuscleGeometry.Compute(body, new[] { M.DenseIdentity(3), M.DenseIdentity(3), Rot(ez, Math.PI / 2) },
            new[] { V.Dense(3), V.Dense(3), lUa });
        Console.WriteLine("moment arms (cm) at arm hanging, elbow 90 deg:  GH x, y, z | EL x, y, z");
        for (int i = 0; i < body.Muscles.Length; i++)
            Console.WriteLine($"  {body.Muscles[i].Name,-9}" + string.Join(" ", Enumerable.Range(0, 6).Select(c => $"{100 * g[i, c],6:F2}")));

        Console.WriteLine(_fails == 0 ? "ALL PASS" : $"{_fails} FAILED");
        return _fails == 0 ? 0 : 1;
    }
}

/// <summary>A named sender for the role inputs.</summary>
internal sealed class Stub : BaseBlock
{
    public Stub(string name) : base(name) { }
    protected override void OnReceive(object sender, object value) { }
}

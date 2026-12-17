using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using MathNet.Numerics.LinearAlgebra;
using MOSAIC.Components.Basics;
using MOSAIC.Models.Elastography;

// dotnet run -- <session_calibration.json> <body_model.json> <out.json>
// Builds the projection blocks with the Params of session_calibration.json (body model paths replaced by the local
// file), feeds them artificial postures (ArmPosture.Compute), lags and hand stiffnesses, and writes every output to
// out.json for verify_model.py (independent checks against geometry, physics and literature).
var V = Vector<double>.Build;
var session = JsonNode.Parse(File.ReadAllText(args[0]))!.AsObject();
string bodyPath = args[1];
object[] Params(string block) => session[block]!["Params"]!.AsArray()
    .Select(p => (object)(p!.ToString().EndsWith("body_model_mobl_arms.json") ? bodyPath : p.ToString())).ToArray();
JsonModel Model(string block) => new() { Name = block, Params = Params(block) };

var body = new BodyModel(bodyPath);
var speed = WaveSpeed.ConfigureInput(null!, Model("Speed"));
var muscles = MuscleStiffness.ConfigureInput(null!, Model("Muscles"));
var geometry = MuscleGeometry.ConfigureInput(null!, Model("Geometry"));
var joints = JointStiffness.ConfigureInput(null!, Model("Joints"));
var arm = ArmJacobian.ConfigureInput(null!, Model("Arm"));
var toJoint = RobotToJoint.ConfigureInput(null!, Model("JointFromRobot"));
var cal = new Named("Calibration");

JsonArray Arr(IEnumerable<double> v) => new(v.Select(x => (JsonNode)x).ToArray());
var lUa = V.DenseOfArray(body.Links["upper_arm"]);
var lFa = V.DenseOfArray(body.Links["forearm"]);
var torsoRpy = Params("Geometry").Select(p => p.ToString()!).First(p => p.StartsWith("torso:"))[6..]
    .Split(';').Select(x => double.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
var root = new JsonObject
{
    ["torso_posture"] = Arr(ArmPosture.Torso.ToRowMajorArray()),
    ["torso_geometry"] = Arr(MuscleGeometry.FromRpy(torsoRpy).ToRowMajorArray()),
    ["muscles"] = new JsonArray(body.Muscles.Select(m => (JsonNode)m.Name).ToArray()),
};
root["params"] = new JsonObject(new[] { "Speed", "Muscles", "Geometry", "Joints", "Arm", "JointFromRobot" }
    .Select(b => KeyValuePair.Create(b, (JsonNode?)new JsonArray(Params(b).Select(p => (JsonNode)p.ToString()!).ToArray()))));

// postures: upper arm raised forward t, elbow e (deg)
var postures = new JsonArray();
foreach (var (t, e) in new[] { (90.0, 90.0), (60.0, 90.0), (30.0, 90.0), (0.0, 90.0), (90.0, 45.0), (45.0, 120.0), (70.0, 80.0), (30.0, 60.0),
             (90.0, 20.0), (65.0, 80.0) })
{
    var rig = ArmPosture.Compute(t * Math.PI / 180, e * Math.PI / 180, lUa, lFa);
    var rig14 = rig.SubVector(0, 14);
    geometry.Receive(cal, rig14);
    arm.Receive(cal, rig14);
    postures.Add(new JsonObject
    {
        ["t"] = t, ["e"] = e, ["rig"] = Arr(rig), ["Jm"] = Arr((Vector<double>)geometry.Last!),
        ["arm"] = Arr((Vector<double>)arm.Last!),
    });
}
root["postures"] = postures;

// chain at the session posture 90/90: lags (samples) -> speed -> muscle k -> K_joint
var rig90 = ArmPosture.Compute(Math.PI / 2, Math.PI / 2, lUa, lFa).SubVector(0, 14);
geometry.Receive(cal, rig90);
joints.Receive(geometry, geometry.Last!);
var chain = new JsonArray();
foreach (var (lb, lf) in new[] { (21.0, 21.0), (10.0, 10.0), (5.0, 5.0), (21.0, 5.0), (5.0, 21.0), (-12.0, 8.0),
             (2.0, 2.0), (60.0, 60.0) })
{
    speed.Receive(cal, V.Dense(new[] { lb, 0, 0, lf, 0, 0 }));
    var v = (Vector<double>)speed.Last!;
    muscles.Receive(speed, v);
    var k = (Vector<double>)muscles.Last!;
    joints.Receive(muscles, k);
    chain.Add(new JsonObject
    {
        ["lags"] = Arr(new[] { lb, lf }), ["v"] = Arr(v), ["k"] = Arr(k), ["KJ"] = Arr((Vector<double>)joints.Last!),
    });
}
root["chain"] = chain;

// robot side: hand stiffness K6 -> K_q at two postures
var robot = new JsonArray();
var rnd = new Random(7);
var a = Matrix<double>.Build.Dense(6, 6, (_, _) => rnd.NextDouble() - 0.5);
var spd = a * a.Transpose() * 400 + Matrix<double>.Build.DenseDiagonal(6, 6, 50);
foreach (var (t, e) in new[] { (90.0, 90.0), (60.0, 90.0) })
{
    var rig = ArmPosture.Compute(t * Math.PI / 180, e * Math.PI / 180, lUa, lFa).SubVector(0, 14);
    arm.Receive(cal, rig);
    var armOut = (Vector<double>)arm.Last!;
    foreach (var (name, k6) in new[]
             {
                 ("translation 500 N/m", Matrix<double>.Build.DenseDiagonal(6, 6, i => i < 3 ? 500.0 : 0.0)),
                 ("rotation 20 Nm/rad", Matrix<double>.Build.DenseDiagonal(6, 6, i => i < 3 ? 0.0 : 20.0)),
                 ("random SPD", spd),
             })
    {
        toJoint.Receive(cal, V.DenseOfArray(k6.ToRowMajorArray()));
        toJoint.Receive(arm, armOut);
        robot.Add(new JsonObject
        {
            ["t"] = t, ["e"] = e, ["case"] = name, ["K6"] = Arr(k6.ToRowMajorArray()), ["arm"] = Arr(armOut),
            ["Kq"] = Arr(((Vector<double>)toJoint.Last!).Skip(2)),
        });
    }
}
root["robot"] = robot;
File.WriteAllText(args[2], root.ToJsonString(new JsonSerializerOptions { WriteIndented = false }));
Console.WriteLine($"wrote {args[2]}: {postures.Count} postures, {chain.Count} chain cases, {robot.Count} robot cases");

internal sealed class Named : BaseBlock
{
    public Named(string name) : base(name) { }
    protected override void OnReceive(object sender, object value) { }
}

#!/usr/bin/env bash
# Short block against the chain of 23 December: random values and the two sessions of 22 December (Windows .NET, about 1 min)
set -e
cd "$(dirname "$0")/.."; W=/mnt/c/Users/Sadegh/fr3_build/projection_short; R=~/fr3-hand-stiffness-perturbation/mosaic; mkdir -p $W/test/old
cp -r ProjectionModel.cs body_model.json test/replay $W/; cp test/{Program.cs,MosaicStub.cs,Check.csproj} $W/test/; cp $R/session_calibration.json $W/
cp $R/blocks/{ArmModel,BlockParams,BodyModel,WaveSpeed,MuscleStiffness,MuscleGeometry,JointStiffness,ArmJacobian,ArmPosture,HandStiffness}.cs $W/test/old/
cd $W/test; "/mnt/c/Program Files/dotnet/dotnet.exe" run -c Release -- ../session_calibration.json ../body_model.json ../replay/20261222_140942 ../replay/20261222_160647

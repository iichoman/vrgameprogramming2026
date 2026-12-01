#pragma once
#include "RobotArm.h"
#include "Engine/StaticMesh.h"

/** Explicit wheel tool adapter. The imported square door tool extends below
 * the floor at the wheel TCP. This replaceable, uncalibrated rim gripper keeps
 * the existing flange/TCP frames and is included in every motion query.
 */
namespace WheelGripperGeometry
{
inline void Configure(ARobotArm& Arm)
{
    const int Index=Arm.MeshBindings.IndexOfByPredicate([](const auto& B)
        {return B.Mesh&&B.Mesh->GetPathName()==TEXT("/Game/Robot/Meshes/SM_Tool.SM_Tool");});
    if(Index==INDEX_NONE||Arm.MeshBindings.Num()+4>24)return;
    auto* Cylinder=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cylinder"));if(!Cylinder)return;
    auto Binding=[&](FVector P,FVector Size)
    {FRobotMeshBinding B;B.Mesh=Cylinder;B.JointIndex=5;B.RelativePoseCm=FTransform(FQuat::Identity,P,Size/100.)*Arm.ToolInLastJointCm;return B;};
    // The calibrated flange lies about +25 cm along TCP Z. Keep all tool
    // geometry on that side of the contact plane: pad tips at Z=0, plate
    // behind the pads, stem joining the plate to the flange. Pads formerly
    // centered at Z=0 penetrated the wheel by 4 cm at the nominal grasp pose.
    Arm.MeshBindings[Index]=Binding(FVector(0,0,9),FVector(44,44,4));
    Arm.MeshBindings.Add(Binding(FVector(0,0,20),FVector(10,10,18)));
    for(int I=0;I<3;++I)
    {const double A=I*2*PI/3;Arm.MeshBindings.Add(Binding(FVector(20*FMath::Cos(A),20*FMath::Sin(A),4),FVector(5,5,8)));}
    Arm.CalibrationSource+=TEXT(" Wheel tool: 44 cm plate, three rim pads ending at TCP Z=0; body toward flange on positive TCP Z. Demonstration geometry, not OEM-calibrated.");
}
}

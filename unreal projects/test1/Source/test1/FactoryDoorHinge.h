#pragma once

#include "Components/BoxComponent.h"
#include "FactoryPhysicsBody.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"

// Camry-detail v5a *CONSTRAINED_JOINT_REVOLUTE_ID 20–27. The source has an
// upper and lower locally vertical pin on each door. The rigid module uses
// the axis through their two midpoints; it does not impose both joint axes.
namespace FactoryDoorHinge
{
inline FTransform AxisInPart(bool Right,bool Rear,const FTransform& ModuleMount,const FTransform& PartMount)
{
    struct FCalibration { FVector ModulePivot,Lower,Upper; };
    // UE centimetres in the source CAD frame, before the scene placement offset.
    static const FCalibration Samples[]={
        {{-201.4563,-75.0473,81.8585},{-143.2128,-86.58691,44.97738},{-141.6805,-85.36367,80.38932}}, // 27/26
        {{-312.3143,-74.5411,81.6223},{-257.2304,-87.17715,50.35462},{-258.8186,-87.12549,83.98730}}, // 21/20
        {{-201.4482,74.9859,81.8214},{-143.1989,86.61240,45.13554},{-141.3307,85.12100,80.03771}},     // 25/24
        {{-312.2278,74.6063,81.3074},{-257.2458,87.26621,49.89099},{-258.6266,87.32529,83.72642}}     // 23/22
    };
    const auto& S=Samples[(Right?2:0)+(Rear?1:0)];
    const FVector Lower=ModuleMount.TransformPosition(S.Lower-S.ModulePivot);
    const FVector Upper=ModuleMount.TransformPosition(S.Upper-S.ModulePivot);
    return FTransform(FRotationMatrix::MakeFromX((Upper-Lower).GetSafeNormal()).ToQuat(),(Upper+Lower)*.5).GetRelativeTransform(PartMount);
}

inline double OpenRadians(bool Right,bool Rear)
{
    // A front door opened to 18 degrees hits its upper hinge bracket in this CAD.
    const double Magnitude=Rear?18.:10.;
    return FMath::DegreesToRadians(Right?-Magnitude:Magnitude);
}

inline FTransform Present(const FTransform& Closed,const FTransform& LocalHinge,double Angle)
{
    const auto Hinge=LocalHinge*Closed;
    const FQuat Turn(Hinge.GetUnitAxis(EAxis::X),Angle);
    return FTransform(Turn*Closed.GetRotation(),
        Hinge.GetLocation()+Turn.RotateVector(Closed.GetLocation()-Hinge.GetLocation()),Closed.GetScale3D());
}

inline UPhysicsConstraintComponent* Capture(AActor* Owner,AFactoryPhysicsBody* Door,AFactoryPhysicsBody* Car,
    const FTransform& Closed,const FTransform& LocalHinge)
{
    FTransform Axis=LocalHinge*Closed;Axis.RemoveScaling();
    auto* Joint=AFactoryPhysicsBody::Connect(Owner,Door->Body,Car->Body,Axis,50000.,5000.);
    if(!Joint)return nullptr;
    // Set both frames about the calibrated CLOSED pose. The actual door is
    // open at capture. Zero twist will therefore be the real latch position.
    const FTransform DoorBodyClosed=Door->ShapeInVisual*Closed;
    Joint->SetAngularTwistLimit(ACM_Limited,40.f);
    Joint->SetConstraintReferenceFrame(EConstraintFrame::Frame1,Axis.GetRelativeTransform(DoorBodyClosed));
    Joint->SetDisableCollision(false);
    return Joint;
}

// A rotary assist holds the released door or closes it after tool withdrawal.
// The motor applies equal/opposite physical torque with a finite output limit.
inline void Drive(AFactoryPhysicsBody* Door,AFactoryPhysicsBody* Car,const FTransform& LocalHinge,
    const FTransform& Closed,double TargetAngle,double GravityCmPerSec2)
{
    const FTransform Actual=Door->VisualPose();
    const FTransform Hinge=LocalHinge*Closed;
    const FVector Axis=Hinge.GetUnitAxis(EAxis::X);
    const FVector Ref=Hinge.GetUnitAxis(EAxis::Y);
    const FVector Moving=(Actual.GetRotation()*Closed.GetRotation().Inverse()).RotateVector(Ref);
    const double Angle=FMath::Atan2(FVector::DotProduct(Axis,FVector::CrossProduct(Ref,Moving)),FVector::DotProduct(Ref,Moving));
    const double Velocity=FVector::DotProduct(Axis,Door->Body->GetPhysicsAngularVelocityInRadians()-Car->Body->GetPhysicsAngularVelocityInRadians());
    const double GravityNm=FVector::DotProduct(Axis,FVector::CrossProduct(Door->Body->GetCenterOfMass()-Hinge.GetLocation(),FVector(0,0,GravityCmPerSec2*Door->MassKg)))*.0001;
    const double WantedSpeed=FMath::Clamp(4.*(TargetAngle-Angle),-.35,.35);
    const double TorqueNm=FMath::Clamp(140.*(WantedSpeed-Velocity)-GravityNm,-90.,90.);
    Door->Body->AddTorqueInRadians(Axis*(TorqueNm*10000.));
    Car->Body->AddTorqueInRadians(Axis*(-TorqueNm*10000.));
}
}

#pragma once
#include "CoreMinimal.h"
#include "RobotArm.h"
#include "FactoryRobotCalibration.generated.h"

/** Serialized value data. Never owns a world actor or mutable servo state. */
USTRUCT()
struct FFactoryRobotCalibration
{
    GENERATED_BODY()
    UPROPERTY() FString TypeId;
    UPROPERTY() FTransform BaseWorld;
    UPROPERTY() TArray<FRobotJointSetup> Joints;
    UPROPERTY() TArray<FRobotMeshBinding> MeshBindings;
    UPROPERTY() FTransform ToolInLastJointCm;
    UPROPERTY() TArray<double> InitialAnglesDegrees;
    UPROPERTY() double Kp=5;
    UPROPERTY() double Ki=.15;
    UPROPERTY() double Kd=.15;
    UPROPERTY() double MotorResponseSeconds=.06;
    UPROPERTY() FString CalibrationSource;
    UPROPERTY() FWheelJawSettings WheelJaw;
    UPROPERTY() TArray<double> LinkMassKg;
    UPROPERTY() TArray<FVector> LinkCOMCm;
    UPROPERTY() TArray<double> JointInertiaKgM2;
    UPROPERTY() TArray<double> JointDriveLimitNm;
    UPROPERTY() double TorqueLimitScale=1;
    bool IsValid() const { return !TypeId.IsEmpty()&&Joints.Num()==6&&InitialAnglesDegrees.Num()==6&&!MeshBindings.IsEmpty()&&BaseWorld.IsValid(); }
    void Capture(const FString& Id,const ARobotArm& A)
    {
        TypeId=Id;BaseWorld=A.GetActorTransform();Joints=A.Joints;MeshBindings=A.MeshBindings;
        ToolInLastJointCm=A.ToolInLastJointCm;InitialAnglesDegrees=A.InitialAnglesDegrees;
        Kp=A.Kp;Ki=A.Ki;Kd=A.Kd;MotorResponseSeconds=A.MotorResponseSeconds;CalibrationSource=A.CalibrationSource;
        WheelJaw=A.WheelJaw;LinkMassKg=A.LinkMassKg;LinkCOMCm=A.LinkCOMCm;
        JointInertiaKgM2=A.JointInertiaKgM2;JointDriveLimitNm=A.JointDriveLimitNm;TorqueLimitScale=A.TorqueLimitScale;
    }
    void Apply(ARobotArm& A) const
    {
        A.Joints=Joints;A.MeshBindings=MeshBindings;A.ToolInLastJointCm=ToolInLastJointCm;A.InitialAnglesDegrees=InitialAnglesDegrees;
        A.Kp=Kp;A.Ki=Ki;A.Kd=Kd;A.MotorResponseSeconds=MotorResponseSeconds;A.CalibrationSource=CalibrationSource;
        A.WheelJaw=WheelJaw;A.LinkMassKg=LinkMassKg;A.LinkCOMCm=LinkCOMCm;
        A.JointInertiaKgM2=JointInertiaKgM2;A.JointDriveLimitNm=JointDriveLimitNm;A.TorqueLimitScale=TorqueLimitScale;
    }
    TArray<FRobotJointDefinition> Definitions() const
    {
        TArray<FRobotJointDefinition> Out;
        for(const auto& J:Joints){FRobotJointDefinition D;D.HomeLocal=J.HomeLocalCm;D.AxisLocal=J.AxisLocal.GetSafeNormal();
            D.MinRadians=FMath::DegreesToRadians(J.MinimumDegrees);D.MaxRadians=FMath::DegreesToRadians(J.MaximumDegrees);
            D.MaxVelocityRadians=FMath::DegreesToRadians(J.MaxVelocityDegrees);D.MaxAccelerationRadians=FMath::DegreesToRadians(J.MaxAccelerationDegrees);Out.Add(D);}
        return Out;
    }
};

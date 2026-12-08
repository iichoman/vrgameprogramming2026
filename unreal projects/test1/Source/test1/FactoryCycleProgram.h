#pragma once
#include "FactoryLayoutModel.h"
#include "RobotMotionTrajectory.h"

// A program is published only after the part remains mounted and the empty
// robot reaches its calibrated home. Geometry is checked in the current world.
struct FFactoryCycleProgram
{
    FString Robot,Part,Port,Shape,Hardware;
    FTransform Base=FTransform::Identity,Pickup=FTransform::Identity,Mount=FTransform::Identity,Tool=FTransform::Identity;
    double MassKg=0.;
    FFactoryRobotSettings Settings;
    bool Automatic=false;
    TMap<int32,FRobotMotionTrajectory> Motions;
    TArray<FTransform> GlassInVehicle,HomeInBase;
    FString SeatFile;

    FString Key() const { return Robot+TEXT("|")+Port+TEXT("|")+Part; }
    FString CacheFile() const;
    bool Save() const;
    TSharedPtr<FFactoryCycleProgram> LoadCompatible() const;
    bool Compatible(const FFactoryCycleProgram& P) const
    {
        auto Near=[](const FTransform& A,const FTransform& B)
        {
            return FVector::Dist(A.GetLocation(),B.GetLocation())<=.1 &&
                A.GetRotation().AngularDistance(B.GetRotation())<=FMath::DegreesToRadians(.1) &&
                A.GetScale3D().Equals(B.GetScale3D(),1.e-6);
        };
        return Robot==P.Robot && Part==P.Part && Port==P.Port && Automatic==P.Automatic && Shape==P.Shape && Hardware==P.Hardware &&
            Near(Base,P.Base) && Near(Pickup,P.Pickup) && Near(Mount,P.Mount) && Near(Tool,P.Tool) &&
            FMath::IsNearlyEqual(MassKg,P.MassKg) && Settings.Travel==P.Settings.Travel &&
            Settings.Return==P.Settings.Return && Settings.Approach==P.Settings.Approach &&
            Settings.PositionMm==P.Settings.PositionMm && Settings.AngleDeg==P.Settings.AngleDeg &&
            Settings.GripN==P.Settings.GripN && Settings.Friction==P.Settings.Friction &&
            Settings.VacuumPa==P.Settings.VacuumPa && Settings.SensorsConnected && P.Settings.SensorsConnected;
    }
};


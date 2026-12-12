#pragma once

#include "FactoryChaosSimulation.h"
#include "PhysicsEngine/BodySetup.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"
#include "UObject/StrongObjectPtr.h"

// Immutable stock at the line inlet. Only cooked geometry and render assets
// are shared. Every delivery receives independent bodies, joints and sensors.
struct FFactoryPipeline
{
    enum class EStock : uint8 { Chassis, Carriage, Support, Installed, Wheel, Seat, Glass, Door };
    struct FSurface
    {
        TStrongObjectPtr<UStaticMesh> Mesh;
        TArray<TStrongObjectPtr<UMaterialInterface>> Materials;
        FTransform Local;
        TArray<FName> Tags;
    };
    struct FStockBody
    {
        FString Id,Type,Sensor;
        EStock Kind=EStock::Installed;
        FTransform Inlet,Shape,Mount=FTransform::Identity,Grip=FTransform::Identity,Hinge=FTransform::Identity;
        FVector Extent,FeedGoal=FVector::ZeroVector,FeedAxis=FVector::ZeroVector,MeshOffset=FVector::ZeroVector;
        double Mass=0.,Radius=.33,Width=.20;
        bool CCD=false;
        FFactoryRobotSettings Settings;
        TArray<FFactorySeatMountPoint> Datums;
        TSharedPtr<FFactorySeatDockPlan> DockPlan;
        TStrongObjectPtr<UBodySetup> Geometry;
        TArray<FSurface> Surfaces;
    };
    struct FShipment { FGuid Id; double Entry,Exit; };
    TArray<FStockBody> Stock;
    TArray<FShipment> Shipments;
    TArray<FFactoryTask> Tasks;
    TArray<FString> Modules;
    FTransform Wheel,Cabin,Door;
    FVector Axis;
    double RequiredPitch=0.,MinPitch=TNumericLimits<double>::Max(),WorkOverlap=0.;
    int32 PeakInLine=1,NextNumber=2;
    // Delay building an entire idle chassis until the previous product frees the cabin.
    bool bPaceBatch=false, bPaceContinuous=false;
    void Capture(UFactoryChaosSimulation& First);
    bool Admit(UFactoryChaosSimulation& Product);
    bool Supply(UFactoryChaosSimulation& Product,EStock Kind);
    bool ClearToDock(const UFactoryChaosSimulation& Root,int32 Sequence,const FVector& Destination) const;
    void Observe(UFactoryChaosSimulation& Root,double Dt);
    void Outfeed(UFactoryChaosSimulation& Product);
private:
    AFactoryPhysicsBody* MakeBody(UFactoryChaosSimulation& Product,const FStockBody& StockBody);
    bool MakePart(UFactoryChaosSimulation& Product,const FStockBody& StockBody);
};

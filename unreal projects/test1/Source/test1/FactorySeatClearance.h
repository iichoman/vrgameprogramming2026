#pragma once
#include "CoreMinimal.h"
#include "Chaos/Convex.h"

class AFactoryPhysicsBody;
class UBodySetup;
class UPrimitiveComponent;

// Live commissioning snapshots retain components for non-CAD scene queries.
// Dock forecasts contain only immutable convexes and predicted rigid frames.
class FFactorySeatClearance
{
public:
    FFactorySeatClearance(const AFactoryPhysicsBody& Part,const AActor* Tool,const FTransform& Mounted,bool ProvenLinkProgram=false);
    // Worker input contains only immutable convexes and explicit predicted poses.
    FFactorySeatClearance(const AFactoryPhysicsBody& Part,const FTransform& Pickup,const FTransform& Mounted,
        const TMap<const AFactoryPhysicsBody*,FTransform>& DockFrames);
    int32 ExcludeCertifiedBodies(const FFactorySeatClearance& Preview,const FTransform& NominalDock,
        const FTransform& MeasuredDock,double PoseReserveCm);
    bool Blocked(const FTransform& Box,FVector Extent,const FTransform* PartPose,FString& Obstacle) const;
    bool LinkBlocked(const FTransform& Box,FVector Extent,const FTransform* PartPose,FString& Obstacle) const;
    bool HitsPart(const FTransform& Box,FVector Extent,const FTransform& PartPose) const;
    // Freeze the cooked collision for box overlap queries on a planning thread.
    using FBoxQuery=TFunction<bool(const FTransform&,const FVector&)>;
    static FBoxQuery FreezeBoxQuery(const UBodySetup* Shape,const FTransform& Frame);
    using FPairQuery=TFunction<bool(const FTransform&,double)>;
    static FPairQuery FreezeHullPair(const UBodySetup* Fixed,const UBodySetup* Moving);
    bool CargoBlocked(const FTransform& PartPose,FString& Obstacle,bool DescribeContact=false,double MinimumGapCm=0.) const;
    double TransitGapCm(const FTransform& Start,const FTransform& End,const FVector& Centre,bool MinimumOnly=false) const;
    bool HasTransitGap(const FTransform& Start,const FTransform& End,const FVector& Centre,double Gap,FString& Obstacle) const;
    bool CheckCushionDock(const FTransform& Start,const FTransform& Mount,const FVector& Centre,double ToleranceCm,FString& Obstacle) const;
private:
    struct FNode
    {
        FBox Bounds{ForceInit};
        int32 First=0,Count=0,Left=INDEX_NONE,Right=INDEX_NONE;
    };
    struct FCad
    {
        struct FHull {FBox Bounds;Chaos::FConvexPtr Shape;};
        TArray<FHull> Hulls;
        FGuid CookId;
        TArray<int32> Indices;
        TArray<FNode> Tree;
        int32 BuildNode(int32 First,int32 Count);
        static TSharedPtr<const FCad> Read(const UBodySetup* Setup);
    };
    struct FBody
    {
        UPrimitiveComponent* Component=nullptr;
        TSharedPtr<const FCad> Geometry;
        FString Name;
        double PayloadClearanceCm=0.;
        bool bMatingSurface=false;
        FTransform Frame;
        FBox WorldBounds{ForceInit};
        bool Intersects(const FTransform& Box,FVector Extent,const FBox& Bounds) const;
        bool IntersectsBody(const FBody& Moving,const FTransform& MovedFrame,double ClearanceCm,FString* Contact=nullptr,
            double SupportBandCm=0.,bool* Supported=nullptr) const;
    };
    TArray<FBody> Bodies;
    int32 Payload=INDEX_NONE;
    FTransform Rack;
    FVector MountCenter;
    double SweepRadius=0.;
    bool bProvenLinkProgram=false;
};

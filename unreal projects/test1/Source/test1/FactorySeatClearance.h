#pragma once
#include "CoreMinimal.h"

class AFactoryPhysicsBody;
class UBodySetup;
class UPrimitiveComponent;

// A snapshot for synchronous commissioning queries. Moving bodies and cooked
// convexes are read again for each operation. Runtime uses live scene queries.
class FFactorySeatClearance
{
public:
    FFactorySeatClearance(const AFactoryPhysicsBody& Part,const AActor* Tool,const FTransform& Mounted,bool ProvenLinkProgram=false);
    bool Blocked(const FTransform& Box,FVector Extent,const FTransform* PartPose,FString& Obstacle) const;
    bool LinkBlocked(const FTransform& Box,FVector Extent,const FTransform* PartPose,FString& Obstacle) const;
    bool HitsPart(const FTransform& Box,FVector Extent,const FTransform& PartPose) const;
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
    struct FBody
    {
        UPrimitiveComponent* Component=nullptr;
        const UBodySetup* Geometry=nullptr;
        FString Name;
        double PayloadClearanceCm=0.;
        bool bMatingSurface=false;
        FTransform Frame;
        FBox WorldBounds{ForceInit};
        TArray<int32> Indices;
        TArray<FNode> Tree;
        int32 BuildNode(int32 First,int32 Count);
        bool Intersects(const FTransform& Box,FVector Extent,const FBox& Bounds) const;
        bool IntersectsBody(const FBody& Moving,const FTransform& MovedFrame,double ClearanceCm,FString* Contact=nullptr,
            double SupportBandCm=0.,bool* Supported=nullptr) const;
    };
    TArray<FBody> Bodies;
    int32 Payload=INDEX_NONE;
    FTransform Rack;
    FVector MountCenter;
    bool bProvenLinkProgram=false;
};

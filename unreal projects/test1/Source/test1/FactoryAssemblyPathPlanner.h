#pragma once
#include "RobotMotionTrajectory.h"

class ARobotArm;
class USceneComponent;

// Assembly semantics supplied by the part recipe. All lengths are centimetres.
struct FAssemblyPathInput
{
    FTransform Pickup,Mount;
    FVector Outward,PartCentre;
    TArray<FTransform> Grasps;
    double PickupClearance=0.,Lift=0.,Entry=0.,Insertion=0.,Withdrawal=0.;
    double MassKg=0.,CapacityN=0.,MomentArmM=0.,RadiusM=0.,Gravity=0.;
    double TravelRate=1.,ApproachRate=1.,ReturnRate=1.;
    int32 CandidateRank=0;
};

struct FAssemblyPath
{
    enum ELeg { Approach, Pickup, Lift, Transfer, Align, Insert, Withdraw, Count };
    TArray<FRobotMotionTrajectory> Legs;
    FTransform GripInPart;
    double EstimatedSeconds=0.,EstimatedFromGrip=0.;
    int32 Candidates=0,Qualified=0,Selected=INDEX_NONE;
    bool bCacheHit=false;
    FString DirectBlocker,TransferMethod;

    // The job commits a candidate only after real release, retention and retreat.
    bool Save(const FString& Filename,const FAssemblyPathInput& Input,const FTransform& Base) const;
};

namespace FactoryAssemblyPathPlanner
{
    // Ordered pose/IK alternatives. Search backwards from the mounting end,
    // validating only edges on the cheapest remaining complete connection.
    // Cross returns a nonnegative cost >= Estimate, or a negative cost if blocked.
    bool ConnectLayers(const TArray<int32>& Layers,TFunctionRef<double(int32,int32)> Estimate,
        TFunctionRef<double(int32,int32)> Cross,int32 MaxChecks,TArray<int32>& Path,double& Seconds,int32& Checks);
    bool Plan(ARobotArm& Arm,USceneComponent& Visual,const FAssemblyPathInput& Input,
        const FString& CacheFile,FAssemblyPath& Result,FString& Failure);
}

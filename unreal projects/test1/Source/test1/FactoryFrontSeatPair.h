#pragma once
#include "CoreMinimal.h"

struct FFactoryChaosPart;
struct FFactoryModuleStation;

// Per vehicle, never shared between two carriers. Indices are segment ends
// in the actual plans selected by the two station controllers.
struct FFactoryFrontSeatPair
{
    bool bConsidered=false,bParallel=false;
    int32 Gate=INDEX_NONE,ReleaseAfter=INDEX_NONE;
    // For each right-hand segment, last conflicting left-hand segment.
    // Empty in standard mode. Each car owns its own schedule.
    TArray<int32> WaitThrough;
    double HeldTogether=0.,InsideTogether=0.,WaitSeconds=0.,PlanSeconds=0.;
    double HomeAt[2]={-1.,-1.};
    FString Decision;
    TFunction<bool(const FTransform&,double)> Overlap;
    bool Active() const {return bParallel && (HomeAt[0]<0. || HomeAt[1]<0.);}
    bool Pending(int32 Lane) const {return Lane>=0 && Lane<2 && Active() && HomeAt[Lane]<0.;}
    bool Plan(const FFactoryModuleStation& Left,const FFactoryChaosPart& L,
        const FFactoryModuleStation& Right,const FFactoryChaosPart& R,const FTransform& Car);
    bool Observe(const FFactoryModuleStation& Left,const FFactoryChaosPart& L,
        FFactoryModuleStation& Right,const FFactoryChaosPart& R,double Dt);
};

#pragma once
#include "CoreMinimal.h"

// Four rectangular contacts in the tool frame. NormalN is the total available
// force, not the rating of a single pad. Offsets are in metres, loads in SI.
struct FFactoryTransportGrip
{
    double HalfX=0.,HalfY=0.,NormalN=0.,Friction=0.;
    bool bSuction=false;

    bool IsValid() const
    {
        return FMath::IsFinite(HalfX) && FMath::IsFinite(HalfY) && FMath::IsFinite(NormalN) &&
            FMath::IsFinite(Friction) && HalfX>0. && HalfY>0. && NormalN>0. && Friction>0.;
    }

    double Use(const FVector& ForceN,const FVector& MomentNm) const
    {
        if(!IsValid() || ForceN.ContainsNaN() || MomentNm.ContainsNaN())return TNumericLimits<double>::Max();
        // f_i = F/4 + w cross r_i. The symmetric footprint gives a diagonal
        // sum of (|r_i|^2 I - r_i r_i^T), so these reactions sum to F and M.
        const FVector W(MomentNm.X/(4.*HalfY*HalfY),MomentNm.Y/(4.*HalfX*HalfX),
            MomentNm.Z/(4.*(HalfX*HalfX+HalfY*HalfY)));
        const double PerPadN=.25*NormalN;
        double Peak=0.;
        for(double X:{-HalfX,HalfX})for(double Y:{-HalfY,HalfY})
        {
            const FVector Reaction=.25*ForceN+FVector::CrossProduct(W,FVector(X,Y,0.));
            const double Normal=bSuction?Reaction.Z:Reaction.Y;
            const double TangentSq=FMath::Max(0.,Reaction.SizeSquared()-Normal*Normal);
            const double RatioSq=(Normal*Normal+TangentSq/(Friction*Friction))/(PerPadN*PerPadN);
            Peak=FMath::Max(Peak,FMath::Sqrt(RatioSq));
        }
        return Peak;
    }

    double TorqueLimitNm() const
    {
        if(!IsValid())return 0.;
        // The breakable Chaos joint has one scalar torque limit. Use the weakest
        // principal direction, and use the full wrench above for cruise admission.
        const double Worst=FMath::Max3(Use(FVector::ZeroVector,FVector::ForwardVector),
            Use(FVector::ZeroVector,FVector::RightVector),Use(FVector::ZeroVector,FVector::UpVector));
        return Worst>0.?1./Worst:0.;
    }
};

struct FFactoryTransportLoad
{
    FFactoryTransportGrip Grip;
    FVector CentreInToolM=FVector::ZeroVector;
    FVector GravityMps2=FVector::ZeroVector;
    double MassKg=0.,MaxInertiaKgM2=0.;
};

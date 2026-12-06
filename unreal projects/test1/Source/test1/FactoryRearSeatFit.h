#pragma once
#include "CoreMinimal.h"

// Bounds use the original Camry split-mesh coordinate system in centimetres.
// The four lower interfaces are located by FE rigid node sets 2100001–4.
// These regions select collision resolution only. No component is displaced.
namespace FactoryRearSeatFit
{
    inline bool CushionPocket(const FBox& Bounds)
    {
        // Original FE surfaces first intersect after a 2 mm vertical lift
        // along the rear upholstery lip and both side-bracket returns.
        static const FBox Pocket(FVector(-343.,-69.,40.),FVector(-322.,69.,55.));
        return Pocket.Intersect(Bounds);
    }

    inline bool BackrestCentreSeam(const FBox& Bounds)
    {
        // Contact at car-local (-118.34,-9.60,101.07) cm on the upper
        // inboard edge of the installed left backrest. Keep both mating
        // surfaces throughout the height of the seam in source coordinates.
        static const FBox Seam(FVector(-378.,-17.,49.),FVector(-330.,-3.,110.));
        return Seam.Intersect(Bounds);
    }

    inline bool RightBolsterSeam(const FBox& Bounds)
    {
        static const FBox Seam(FVector(-354.,48.,56.),FVector(-332.,59.,76.));
        return Seam.Intersect(Bounds);
    }

    inline bool UsesBackrestPort(const FString& Name)
    {
        return Name.StartsWith(TEXT("SM_Seat_Rear_Back_")) ||
            Name.StartsWith(TEXT("SM_Seat_Rear_Fixtures_")) ||
            Name.StartsWith(TEXT("SM_Seat_Rear_Bolster_R_"));
    }

    inline bool ClosedFoamAtRightSeam(const FString& Name)
    {
        return Name == TEXT("SM_Seat_Rear_Back_R_Seat") || Name == TEXT("SM_Seat_Rear_Bolster_R_Seat");
    }

    inline bool UsesLeftBackrestFit(const FString& Name)
    {
        return Name.StartsWith(TEXT("SM_Seat_Rear_Back_L_"))||Name.StartsWith(TEXT("SM_Seat_Rear_Fixtures_"));
    }

    inline bool LeftBracketReturn(const FBox& B)
    {
        static const FBox Return(FVector(-342.83,-17.20,48.99),FVector(-339.85,-13.64,52.12));
        return Return.Intersect(B);
    }

    inline bool LeftFoamSurface(const FBox& B)
    {
        static const FBox Inner(FVector(-343.5,-13.,47.5),FVector(-339.6,-8.9,50.7));
        static const FBox Outer(FVector(-344.,-53.8,47.3),FVector(-339.4,-49.4,51.5));
        return Inner.Intersect(B)||Outer.Intersect(B);
    }

    inline bool NearInterface(const FBox& B)
    {
        const bool Mount=B.Min.X<=-329 && B.Max.X>=-351 && B.Min.Z<=65 && B.Max.Z>=42 &&
            ((B.Min.Y<=-38&&B.Max.Y>=-56)||(B.Min.Y<=9&&B.Max.Y>=-22)||(B.Min.Y<=58&&B.Max.Y>=37));
        const FVector C=B.GetCenter();
        const bool FoamSeam=B.Min.Y<=59&&B.Max.Y>=48&&B.Min.Z<=106&&B.Max.Z>=46 &&
            FMath::Abs(C.X-(-336.-.55*(C.Z-49.)))<11.;
        return Mount || FoamSeam;
    }

    // Measured interfaces where a 4 cm normal-partitioned convex still
    // joined separate surfaces during the two backrest approaches.
    inline bool NeedsIndividualFacets(const FBox& B)
    {
        static const FBox Contacts[]={
            {FVector(-341.,-12.3,51.3),FVector(-336.7,-7.8,56.5)},
            {FVector(-346.7,-49.5,48.4),FVector(-340.6,-38.7,56.4)},
            {FVector(-337.1,50.7,46.4),FVector(-331.9,55.,52.1)},
            {FVector(-347.2,50.7,65.4),FVector(-341.,55.,71.6)},
            {FVector(-344.8,-11.2,49.1),FVector(-338.8,-6.9,55.2)},
            {FVector(-345.1,-2.7,50.4),FVector(-340.2,1.5,55.3)},
            {FVector(-347.,-55.,47.),FVector(-336.,-48.,57.)},
            {FVector(-348.,39.,48.),FVector(-339.,46.,57.)},
            {FVector(-349.,48.5,47.),FVector(-337.,55.,57.)},
            {FVector(-345.5,-7.5,48.),FVector(-339.,1.5,55.)}
        };
        for(const FBox& Contact:Contacts)if(Contact.Intersect(B))return true;
        return false;
    }
}

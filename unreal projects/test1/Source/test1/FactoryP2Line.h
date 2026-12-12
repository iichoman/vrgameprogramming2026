#pragma once

#include "CoreMinimal.h"

class UWorld;
class AActor;
struct FFactoryLayout;

namespace FactoryP2Line
{
    // Production station centres are measured from the calibrated wheel stop.
    constexpr double PitchCm = 700.;
    constexpr double ExitTravelCm = 300.;
    constexpr int32 Seat = 1, Glass = 2, Door = 3;

    bool IsMap(const UWorld* World);
    void AlignEquipment(FFactoryLayout& Layout, FVector& DoorOffset);
    // Fit an imported Traverse187 once. The hidden transport datum stays calibrated.
    bool FitTraverse(AActor& Carrier, const FTransform& Deck, const FVector& Size,
        const FVector& InletCentre, const FVector& ExitCentre);
}

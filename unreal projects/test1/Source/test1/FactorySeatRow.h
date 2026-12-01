#pragma once
#include "CoreMinimal.h"

class AVehicleProcessModule;
class AActor;
class USceneComponent;
class UStaticMeshComponent;

/** Temporary handling assembly. The product's actual CAD mesh components ride
 * one Chaos body. Reset restores the original hierarchy and transforms. */
struct FFactorySeatRow
{
    struct FSurface
    {
        TWeakObjectPtr<UStaticMeshComponent> Mesh;
        FTransform InRow;
        FVector LocalCenter;
        FVector PickupWorld=FVector::ZeroVector;
        double TravelCm=0.;
    };
    struct FMember
    {
        TWeakObjectPtr<AVehicleProcessModule> Module;
        TWeakObjectPtr<USceneComponent> Parent;
        FName Socket;
        FTransform OriginalLocal;
        FTransform InRow;
        TArray<FSurface> Surfaces;
        double TravelCm = 0.;
    };
    TWeakObjectPtr<AVehicleProcessModule> Frame;
    TArray<FMember> Members;
    double MassKg = 0.;
    int32 PickupCount = 0;
    bool bHeld = false;
    void SampleGrip(bool Held);
    bool Build(AActor* Car, bool Front, FString& Error);
    void Reset();
    bool Contains(const AVehicleProcessModule* Module) const;
    bool CheckVisuals(const FTransform& PhysicalRow, FString& Error) const;
};

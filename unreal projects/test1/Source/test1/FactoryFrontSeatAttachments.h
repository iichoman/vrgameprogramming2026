#pragma once

#include "CoreMinimal.h"

class AActor;
class UStaticMesh;
class UStaticMeshComponent;

/** The original crash BOM filed eight rail/foot rigid patches in Body_InterfaceReview.
 * Keep their faces, but attach them to the seats whose FE nodes they share. */
struct FFactoryFrontSeatAttachments
{
    bool Build(AActor* VehicleFrame,FString& Error);
    void Reset();

    static constexpr double LeftPatchKg=.0217;
    static constexpr double RightPatchKg=.0123;

private:
    TWeakObjectPtr<UStaticMeshComponent> BodyVisual;
    TWeakObjectPtr<UStaticMesh> OriginalMesh;
    TArray<TWeakObjectPtr<UStaticMeshComponent>> SeatPatches;
};

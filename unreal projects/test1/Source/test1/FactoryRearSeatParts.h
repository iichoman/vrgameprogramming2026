#pragma once

#include "CoreMinimal.h"

class AVehicleProcessModule;

/** FE-derived rear seat process groups; scoped to one physical product/run. */
struct FFactoryRearSeatParts
{
    bool Build(AVehicleProcessModule* Assembled, FString& Error);
    void Reset();
    static void Jobs(TArray<FString>& Out);
    static double MassKg(const FString& ModuleId);

private:
    TArray<TWeakObjectPtr<AVehicleProcessModule>> Instances;
    TWeakObjectPtr<AVehicleProcessModule> Original;
    bool bOriginalHidden=false;
    bool bOriginalCollision=false;
};

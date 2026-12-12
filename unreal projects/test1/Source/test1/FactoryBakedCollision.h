#pragma once

#include "CoreMinimal.h"

class UBodySetup;

namespace FactoryBakedCollision
{
    bool IsBaking();
    bool Load(const FString& Key, UBodySetup& Setup);
    bool Write(const FString& Key, const UBodySetup& Setup);
    int32 LoadedCount();
    int32 CookCount();
    void RecordCook();
}

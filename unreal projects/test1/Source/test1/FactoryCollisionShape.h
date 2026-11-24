#pragma once
#include "Components/BoxComponent.h"
#include "FactoryCollisionShape.generated.h"

/** A bounded simple shape with optional cooked convex collision (no render mesh). */
UCLASS(NotBlueprintable)
class TEST1_API UFactoryCollisionShape : public UBoxComponent
{
    GENERATED_BODY()
public:
    void UseWheelCylinder(FVector HalfExtent,double OutwardSign);
    bool UseSurfaceSections(USceneComponent* Visual,const FBox& LocalBounds,double CellCm=8,bool SplitX=false,double HalfSkinCm=.15);
    bool UseComponentHulls(USceneComponent* Visual,const FBox& LocalBounds);
    virtual void UpdateBodySetup() override;
private:
    TArray<TArray<FVector>> ConvexHulls;
    bool bHullDirty=false;
};

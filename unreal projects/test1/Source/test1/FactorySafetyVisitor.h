#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "FactorySafetyVisitor.generated.h"

class ARobotArm;
class UStaticMeshComponent;
class USceneComponent;

/** Operator demonstration: a visible person crosses the edge of one robot's safety zone. */
UCLASS(NotBlueprintable)
class TEST1_API AFactorySafetyVisitor : public AActor
{
    GENERATED_BODY()
public:
    AFactorySafetyVisitor();
    bool BeginVisit(ARobotArm* Arm,double SafetyRadiusCm,const FBox& VehicleBounds);
    virtual void Tick(float DeltaSeconds) override;
    FString Status() const;
private:
    UStaticMeshComponent* Shape(USceneComponent* Parent,const TCHAR* Asset,FVector Size,FVector Offset,FLinearColor Color);
    TWeakObjectPtr<ARobotArm> TargetArm;
    FVector Start,End;
    double Elapsed=0,Duration=0,Radius=0;
    bool bEntered=false,bInside=false;
    UPROPERTY(Transient) TObjectPtr<USceneComponent> VisualRoot;
    UPROPERTY(Transient) TObjectPtr<UStaticMeshComponent> LeftLeg;
    UPROPERTY(Transient) TObjectPtr<UStaticMeshComponent> RightLeg;
};

#pragma once
#include "CoreMinimal.h"
#include "FactoryEquipment.h"
#include "FactoryCabinArm.generated.h"

class UStaticMeshComponent;

/** Overhead transfer robot. Two bridge axes and two fixed-length articulated
 * links position the physics wrist. The endpoint drive represents the motors. */
UCLASS(NotBlueprintable)
class TEST1_API AFactoryCabinArm : public AFactoryEquipment
{
    GENERATED_BODY()
public:
    virtual void Configure(const FFactoryLayoutItem& Item,UStaticMesh* Replacement=nullptr) override;
    static bool IsHandler(const FString& Type){return Type==TEXT("seat_robot")||Type==TEXT("glazing_robot");}
    FTransform Home() const;
    bool Tracks(const FTransform& Shoe) const;
    bool LoadPathClear(const FTransform& Shoe,const AActor* Wrist,FString& Blocker) const;
    void DisplayPose(const FTransform& Shoe);
private:
    bool bGlass=false;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Bridge;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Carriage;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Upper;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Forearm;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Elbow;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Flange;
    UStaticMeshComponent* Block(FVector Position,FVector Size,FLinearColor Color);
    bool Solve(const FTransform& Shoe,FVector& A,FVector& B,FVector& C) const;
};


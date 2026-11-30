#pragma once
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "FactoryPhysicsConstraint.generated.h"

/** Solver events plus independent fixed-connection integrity supervision. */
UCLASS(NotBlueprintable)
class TEST1_API UFactoryPhysicsConstraint : public UPhysicsConstraintComponent
{
    GENERATED_BODY()
public:
    UFactoryPhysicsConstraint();
    UPROPERTY(VisibleAnywhere) bool bSolverBroken=false;
    UPROPERTY(VisibleAnywhere) bool bIntegrityLost=false;
    UPROPERTY(VisibleAnywhere) double AnchorSeparationCm=0;
    // Safety supervision, not a fabricated force measurement or a quality tolerance.
    UPROPERTY(EditAnywhere) double SeparationLimitCm=2;
    UFUNCTION() void RememberBreak(int32 Index){bSolverBroken=true;}
    void ObserveIntegrity();
    virtual void TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick) override;
    static bool Broken(UPhysicsConstraintComponent* C);
};

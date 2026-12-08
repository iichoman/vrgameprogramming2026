#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "FactoryWheelRecovery.generated.h"
class AFactoryPhysicsBody;
class UStaticMeshComponent;
class UPhysicsConstraintComponent;
class ARobotArm;

/** Educational recovery machine. The load is a real rigid body, moved by a
 * force-driven tool with a finite-strength clamp. Operator is a visual proxy. */
UCLASS(NotBlueprintable)
class TEST1_API AFactoryWheelRecovery : public AActor
{
    GENERATED_BODY()
public:
    AFactoryWheelRecovery();
    bool Setup(AFactoryPhysicsBody* Fallen,FVector Outward,FVector Parking,double FloorZ);
    void Advance(double Dt,bool AllowEntry,bool Enabled);
    bool Cleared() const;
    bool Failed() const {return Phase==9;}
    FString Description() const;
    FVector OperatorPosition() const;
    FVector MachinePosition() const;
    bool IsPresent() const {return Phase>=1&&Phase<=7;}
    int32 Phase=0;
    double Stable=0,Elapsed=0;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
private:
    UPROPERTY(Transient) TObjectPtr<AFactoryPhysicsBody> Load;
    UPROPERTY(Transient) TObjectPtr<AFactoryPhysicsBody> Tool;
    UPROPERTY(Transient) TObjectPtr<UPhysicsConstraintComponent> Guide;
    UPROPERTY(Transient) TObjectPtr<UPhysicsConstraintComponent> Clamp;
    UPROPERTY(Transient) TObjectPtr<UStaticMeshComponent> Machine;
    UPROPERTY(Transient) TObjectPtr<UStaticMeshComponent> Operator;
    UPROPERTY(Transient) TObjectPtr<UStaticMeshComponent> Mast;
    UPROPERTY(Transient) TObjectPtr<UStaticMeshComponent> Fork;
    UPROPERTY(Transient) TObjectPtr<USceneComponent> MachineFrame;
    UPROPERTY(Transient) TObjectPtr<USceneComponent> WorkerFrame;
    UPROPERTY(Transient) TObjectPtr<USceneComponent> ForkFrame;
    UPROPERTY(Transient) TObjectPtr<USceneComponent> LeftLeg;
    UPROPERTY(Transient) TObjectPtr<USceneComponent> RightLeg;
    TArray<TWeakObjectPtr<AFactoryPhysicsBody>> Obstacles;
    TArray<TWeakObjectPtr<ARobotArm>> Arms;
    TArray<FVector> ToolPath,WorkerPath;
    FVector PlannedToolGoal=FVector(1.e9),PlannedWorkerGoal=FVector(1.e9);
    FString BlockedReason;
    double BlockedSeconds=0,NextPlanAt=0,NextWorkerPlanAt=0;
    bool LaneClear(FVector A,FVector B,bool Person) const;
    bool FindPath(FVector Start,FVector End,bool Person,TArray<FVector>& Path) const;
    void UpdateAppearance(double Dt,FVector Position);
    FVector Out,Home,Quarantine,Goal;
    double Floor=0,Time=0,TravelHeight=0;
    bool ToolReady=false;
    UStaticMeshComponent* Shape(USceneComponent* Parent,const TCHAR* Asset,FVector Scale,FVector Offset);
    void SetPhase(int32 Next);
    void Drive(FVector Target);
};

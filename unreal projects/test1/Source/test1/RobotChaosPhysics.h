#pragma once
#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "RobotChaosPhysics.generated.h"
class ARobotArm;
class AFactoryPhysicsBody;
class UPhysicsConstraintComponent;

/** Six real rigid links, hinge constraints, bounded SI motor torques; no angle integration. */
UCLASS(NotBlueprintable)
class TEST1_API URobotChaosPhysics : public UActorComponent
{
    GENERATED_BODY()
public:
    URobotChaosPhysics();
    bool Build(ARobotArm* Robot,const TArray<TObjectPtr<USceneComponent>>& Nodes);
    void Clear();
    void ActivatePhysics(bool Enabled);
    bool Ready() const {return Links.Num()==6;}
    bool Active() const {return bActive&&Ready();}
    void ReadState(TArray<double>& Angles,TArray<double>& Velocities) const;
    void SetReference(const TArray<double>& Angles,const TArray<double>& Velocity);
    void SetPayload(class UPrimitiveComponent* Body,double EstimatedMassKg);
    class UPrimitiveComponent* ToolBody() const;
    FTransform TCPWorld() const;
    UPROPERTY(VisibleAnywhere) TArray<double> TorqueNm;
    UPROPERTY(EditAnywhere,Category="Chaos|Servo") double PositionGain=400;
    UPROPERTY(EditAnywhere,Category="Chaos|Servo") double VelocityGain=40;
    UPROPERTY(EditAnywhere,Category="Chaos|Servo") double IntegralGain=400;
    bool IsCalibratedPair(int32 A,int32 B) const {return CalibratedPairs.Contains(FMath::Min(A,B)*6+FMath::Max(A,B));}
    UPROPERTY(Transient) TArray<TObjectPtr<AFactoryPhysicsBody>> Links;
    UPROPERTY(Transient) TObjectPtr<AFactoryPhysicsBody> Base;
    virtual void TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* ThisTick) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
private:
    TWeakObjectPtr<ARobotArm> Arm;
    UPROPERTY(Transient) TArray<TObjectPtr<UPhysicsConstraintComponent>> Joints;
    TSet<int32> CalibratedPairs;
    TArray<double> Reference, Feed, Integral;
    bool bActive=false;
    TWeakObjectPtr<class UPrimitiveComponent> Payload;
    double PayloadMassKg=0;
};

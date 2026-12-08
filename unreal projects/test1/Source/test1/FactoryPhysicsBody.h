#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "FactoryPhysicsBody.generated.h"
class UPrimitiveComponent;
class UBoxComponent;
class UPhysicsConstraintComponent;
class UPhysicalMaterial;

/** Chaos is the sole integrator. The imported scene root is a render/query follower. */
UCLASS(NotBlueprintable)
class TEST1_API AFactoryPhysicsBody : public AActor
{
    GENERATED_BODY()
public:
    AFactoryPhysicsBody();
    UPROPERTY(VisibleAnywhere) TObjectPtr<UBoxComponent> Body;
    UPROPERTY(Transient) TObjectPtr<UPhysicalMaterial> Material;
    UPROPERTY(VisibleAnywhere) FString PartId;
    UPROPERTY(VisibleAnywhere) double MassKg=1;
    UPROPERTY(VisibleAnywhere) FString LastContact;
    UPROPERTY(VisibleAnywhere) FVector LastImpulseNs=FVector::ZeroVector;
    UPROPERTY(VisibleInstanceOnly) FVector LastContactWorldCm=FVector::ZeroVector;
    UPROPERTY(VisibleInstanceOnly) FVector LastContactNormalWorld=FVector::ZeroVector;
    UPROPERTY(VisibleInstanceOnly) double LastContactTimeSeconds=-1.;
    DECLARE_MULTICAST_DELEGATE_ThreeParams(FBlockingContact,AFactoryPhysicsBody&,AActor*,UPrimitiveComponent*);
    FBlockingContact BlockingContact;
    UPROPERTY(VisibleAnywhere) FString ParameterSource=TEXT("가정값 · 실측 보정 필요");
    TWeakObjectPtr<USceneComponent> Visual;
    FTransform ShapeInVisual=FTransform::Identity;
    struct FOpticalLandmark {FVector Point,Normal;};
    const TArray<FOpticalLandmark>& OpticalLandmarks();
    bool PrepareOpticalLandmarks(int32 RayBudget,double Deadline);
    bool Configure(USceneComponent* Root,const FString& Id,double Mass,const FBox& LocalBounds);
    void ConfigureBox(const FTransform& Pose,FVector Extent,double Mass,bool Simulate);
    FTransform VisualPose() const;
    void SyncVisual();
    void EnableDynamics(bool Enable);
    // Only edit/reset may teleport. Production operations use force/constraints.
    void ResetPose(const FTransform& Pose);
    AFactoryPhysicsBody* MakeReplacement(const FTransform& Inlet);
    void TransferVisualTo(AFactoryPhysicsBody& Replacement);
    bool HasFiniteState() const;
    // Plant-side capture gate. A false sensor pose must not attach a distant part.
    bool InCaptureRegion(const FTransform& ContactInPart,const FTransform& OtherWorld,double PositionCm,double AngleDegrees) const;
    virtual void Tick(float Dt) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    static FBox VisibleBounds(USceneComponent* Root);
    static UPhysicsConstraintComponent* Connect(AActor* Owner,UPrimitiveComponent* A,
        UPrimitiveComponent* B,const FTransform& Anchor,double BreakForceN=0,double BreakTorqueNm=0);
    static void Release(UPhysicsConstraintComponent*& Joint);
private:
    TOptional<TArray<FOpticalLandmark>> SurveyedLandmarks;
    int32 NextLandmarkRay=0;
    UFUNCTION() void Contact(UPrimitiveComponent* HitComponent,AActor* OtherActor,UPrimitiveComponent* OtherComponent,FVector Impulse,const FHitResult& Hit);
    struct FVisualCollision {ECollisionEnabled::Type Enabled; ECollisionResponse Optical;};
    TMap<TWeakObjectPtr<UPrimitiveComponent>,FVisualCollision> OriginalCollision;
};

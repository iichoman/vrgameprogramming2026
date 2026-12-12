#pragma once
#include "CoreMinimal.h"
#include "FactoryEquipment.h"
#include "FactoryCabinArm.generated.h"

class UStaticMeshComponent;
class AFactoryPhysicsBody;
class FFactorySeatClearance;

/** Overhead transfer robot. Two bridge axes and two fixed-length articulated
 * links position the physics wrist. The endpoint drive represents the motors. */
UCLASS(NotBlueprintable)
class TEST1_API AFactoryCabinArm : public AFactoryEquipment
{
    GENERATED_BODY()
public:
    AFactoryCabinArm();
    UPROPERTY(VisibleAnywhere,Category="Factory|Sensors") TObjectPtr<class UFactoryWristCamera> WristCamera;
    virtual void Configure(const FFactoryLayoutItem& Item,UStaticMesh* Replacement=nullptr) override;
    static bool IsHandler(const FString& Type){return Type==TEXT("seat_robot")||Type==TEXT("seat_robot_left")||Type==TEXT("seat_robot_right")||Type==TEXT("glazing_robot");}
    static constexpr double SideOffsetCm=445.;
    FTransform WorkFrame() const {return FTransform(FVector(0.,-Side*SideOffsetCm,0.))*GetActorTransform();}
    FTransform Home() const;
    void SetInitialParkForTest(const FTransform& Pose){InitialParkInBase=Pose.GetRelativeTransform(WorkFrame());}
    bool Tracks(const FTransform& Shoe) const;
    bool LoadPathClear(const FTransform& Shoe,const AActor* Wrist,FString& Blocker,
        const AFactoryPhysicsBody* ProjectedPart=nullptr,const FTransform* ProjectedPose=nullptr) const;
    void DisplayPose(const FTransform& Shoe);
    bool NearMovingLinks2D(const FVector& Person) const;
    void GuideForearmThrough(const FVector& WorldCentre,double Side,bool RaisedShoulder=false);
    void ClearAperture(){ApertureSide=0.;UseElbowRoute({});}
    struct FElbowSample
    {
        FTransform Shoe;
        FVector Direction=FVector::ZeroVector;
        FTransform Payload;
        int32 Leg=0;
        FVector Distal=FVector::ZeroVector;
    };
    bool PlanElbow(const FTransform& Shoe,const AActor* Wrist,const AFactoryPhysicsBody& Payload,
        const FTransform& PayloadPose,TArray<FElbowSample>& Samples,FString& Blocker,const FFactorySeatClearance& Scene,int32 Leg,
        const FElbowSample* Hint=nullptr,bool Limited=false) const;
    void SetTrackingLeg(int32 Leg){TrackingLeg=Leg;}
    void UseElbowRoute(TArray<FElbowSample> Samples);
    const TArray<FElbowSample>& GetElbowRoute() const {return ElbowRoute;}
    bool ValidateRoute(const TArray<FElbowSample>& Samples,const FFactorySeatClearance& Scene,FString& Obstacle) const;
private:
    friend struct FFactoryFrontSeatPair;
    mutable TArray<TWeakObjectPtr<AFactoryCabinArm>> Peers;
    mutable bool bPeersCaptured=false;
    TOptional<FTransform> InitialParkInBase;
    UPROPERTY() int32 Side=0;
    bool bGlass=false;
    bool bRaisedShoulder=false;
    FVector ApertureLocal=FVector::ZeroVector;
    double ApertureSide=0.;
    TArray<FElbowSample> ElbowRoute;
    TMap<int32,TArray<int32>> SamplesByLeg;
    int32 TrackingLeg=0;
    bool CheckTransition(const FElbowSample& From,const FElbowSample& To,const FFactorySeatClearance& Scene,FString& Blocker) const;
    bool PlaceLinks(const FVector& C,const FVector& Direction,FVector& A,FVector& B) const;
    bool CheckLinks(const FVector& A,const FVector& B,const FVector& C,const AActor* Wrist,FString& Blocker,
        const AFactoryPhysicsBody* ProjectedPart,const FTransform* ProjectedPose,const FFactorySeatClearance* Scene=nullptr,
        const FVector* Hand=nullptr) const;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Bridge;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Carriage;
    FVector SlideFoot(const FVector& A,const FVector& B) const;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> ShoulderBracket;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> VerticalSlide;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Upper;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Forearm;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> DistalLink;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Elbow;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> Flange;
    UStaticMeshComponent* Block(FVector Position,FVector Size,FLinearColor Color);
    bool Solve(const FTransform& Shoe,FVector& A,FVector& B,FVector& C,FVector* Hand=nullptr) const;
};


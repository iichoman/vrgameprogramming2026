#pragma once
#include "CoreMinimal.h"
#include "Components/StaticMeshComponent.h"
#include "FactoryWristCamera.generated.h"

class AFactoryPhysicsBody;
class ACameraActor;
namespace FactoryOptics {constexpr ECollisionChannel TraceChannel=ECC_GameTraceChannel5;}

// Stored on the individual product operation. The same camera may serve several products.
struct FFactoryWristReading
{
    FTransform ObjectWorld=FTransform::Identity, CameraWorld=FTransform::Identity;
    FTransform EncoderAtExposure=FTransform::Identity;
    FVector CentreInCameraCm=FVector::ZeroVector;
    double ExposedAt=-1., AttemptAt=-1., ResidualMm=0.;
    int32 Visible=0, Attempts=0, StationView=INDEX_NONE,NextView=0;
    double LastStationAttempt=-1.;
    FString CameraId, Reason, ReusedFrom;
    bool Valid() const {return ExposedAt>=0.;}
    FTransform OnMovingFixture(const FTransform& Encoder) const
    {return ObjectWorld.GetRelativeTransform(EncoderAtExposure)*Encoder;}
};

struct FFactoryWristSurvey
{
    FFactoryWristReading Pickup, Chassis;
};

// Wrist-mounted pan/tilt depth camera. CPU pinhole sampling also works with NullRHI.
UCLASS(NotBlueprintable)
class TEST1_API UFactoryWristCamera : public UStaticMeshComponent
{
    GENERATED_BODY()
public:
    UFactoryWristCamera();
    void SetMount(const FTransform& Wrist);
    bool Observe(AFactoryPhysicsBody& Target,const FVector& NominalAim,const FTransform& FixtureEncoder,
        const FString& CameraId,double Clock,FFactoryWristReading& Reading);
    bool ObserveWithStation(AFactoryPhysicsBody& Target,const FVector& Aim,const FTransform& Encoder,
        const FString& Robot,double Clock,FFactoryWristReading& Reading,const FTransform& Station);
    UPROPERTY(EditAnywhere,Category="Factory|Camera",meta=(Units="cm")) FVector LensInWristCm=FVector(0,6,0);
    // Nonzero for a fixed optical window in the host casing (internally steered optics).
    UPROPERTY(EditAnywhere,Category="Factory|Camera",meta=(Units="cm")) FVector WindowOffsetInWristCm=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,Category="Factory|Camera",meta=(ClampMin="15",ClampMax="140")) double HorizontalFovDeg=92.;
    UPROPERTY(EditAnywhere,Category="Factory|Camera",meta=(Units="cm",ClampMin="10")) double MaxRangeCm=850.;
private:
    bool Expose(AFactoryPhysicsBody& Target,const FVector& NominalAim,const FTransform& Encoder,
        const FString& Id,double Clock,FFactoryWristReading& R,const FTransform& Cam);
    bool bFoundStationCameras=false;
    TArray<TWeakObjectPtr<ACameraActor>> StationCameras;
    double Pan=0., Tilt=0., LastHeadTime=-1.;
    FTransform Base=FTransform::Identity;
};

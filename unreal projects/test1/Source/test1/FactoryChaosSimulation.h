#pragma once
#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "FactoryTaskModel.h"
#include "FactoryChaosSimulation.generated.h"
class AFactoryPhysicsBody;
class AFactoryRuntime;
class ARobotArm;
class UPhysicsConstraintComponent;

// Sensor output is separate from the Chaos body used as simulation truth.
// A camera provider can replace the ideal provider without changing the job logic.
struct FFactoryChaosObservation
{
    FTransform Pose=FTransform::Identity;
    FVector VelocityCmPerSecond=FVector::ZeroVector;
    double SampleTime=-1,Confidence=0;
    bool bValid=false,bDetected=false;
    FString Source;
    bool Fresh(double Now,double MaxAge) const
    {return bValid&&bDetected&&SampleTime>=0&&Now>=SampleTime&&Now-SampleTime<=MaxAge;}
};
class IFactoryChaosObservationProvider
{
public:
    virtual ~IFactoryChaosObservationProvider()=default;
    virtual FFactoryChaosObservation Observe(const FString& ObjectId,double SimulationSeconds) const=0;
};

struct FFactoryChaosPart
{
    FString Id,Type;
    TWeakObjectPtr<AFactoryPhysicsBody> Rigid;
    FTransform MountInVehicle,TCPInPart;
    UPhysicsConstraintComponent* Supply=nullptr;
    UPhysicsConstraintComponent* Grip=nullptr;
    UPhysicsConstraintComponent* Mount=nullptr;
    FTransform Measured,MeasuredTarget;
    double SampleTime=-1,SpeedMps=0,ErrorMm=0,ObservationConfidence=0;
    FString ObservationSource;
    bool bMounted=false;
};
struct FFactoryChaosJob
{
    FFactoryTask Task;
    FTransform TargetInVehicle;
    TWeakObjectPtr<ARobotArm> Robot;
    int Stage=0;
    double Elapsed=0,Stable=0;
    bool bCommanded=false,bComplete=false;
};

/** Factory production path: world physics clock, observed state, no internal pose integrator. */
UCLASS(NotBlueprintable)
class TEST1_API UFactoryChaosSimulation : public UActorComponent
{
    GENERATED_BODY()
public:
    UFactoryChaosSimulation();
    bool Start();
    void Stop();
    void Clear();
    bool IsPrepared() const {return Vehicle.IsValid();}
    FString Summary() const;
    void PublishInspection();
    bool PartPose(const FString& Id,FTransform& Pose) const;
    bool WheelCloseupTarget(int32 PreferredIndex,int32& WheelIndex,FVector& Wheel,FVector& Hub,
        FQuat& BodyRotation,FString& Stage) const;
    void SetObservationProvider(TSharedPtr<IFactoryChaosObservationProvider> Provider)
    {ObservationProvider=MoveTemp(Provider);}
    UPROPERTY(EditAnywhere,Category="Chaos|Transport",meta=(Units="kg")) double ChassisMassKg=600;
    UPROPERTY(EditAnywhere,Category="Chaos|Transport",meta=(Units="kg")) double CarriageMassKg=300;
    UPROPERTY(EditAnywhere,Category="Chaos|Transport",meta=(Units="N")) double MotorForceLimitN=12000;
    UPROPERTY(EditAnywhere,Category="Chaos|Transport",meta=(Units="m/s")) double CruiseSpeedMps=.4;
    UPROPERTY(EditAnywhere,Category="Chaos|Grip",meta=(Units="N")) double MechanicalGripCapacityN=1500;
    UPROPERTY(EditAnywhere,Category="Chaos|Grip") double VacuumPressurePa=60000;
    UPROPERTY(EditAnywhere,Category="Chaos|Grip") double VacuumLeakPerSecond=0;
    UPROPERTY(EditAnywhere,Category="Chaos|Sensors") bool bPublishMeasurements=true;
    UPROPERTY(EditAnywhere,Category="Chaos|Sensors") double SamplePeriod=.02;
    UPROPERTY(EditAnywhere,Category="Chaos|Sensors") double MaxSampleAge=.15;
    UPROPERTY(VisibleAnywhere,Category="Chaos|State") int BodyCount=0;
    UPROPERTY(VisibleAnywhere,Category="Chaos|State") int CompletedTasks=0;
    UPROPERTY(VisibleAnywhere,Category="Chaos|State") FString Failure;
    UPROPERTY(VisibleAnywhere,Category="Chaos|State") double AppliedTransportForceN=0;
    UPROPERTY(VisibleAnywhere,Category="Chaos|State") double ActualVacuumPressurePa=0;
    TMap<FString,FFactoryChaosPart> Parts;
    TSharedPtr<IFactoryChaosObservationProvider> ObservationProvider;
    TWeakObjectPtr<AFactoryPhysicsBody> Vehicle,Carriage;
    TArray<TWeakObjectPtr<ARobotArm>> Robots;
    bool bRunning=false;
    double Clock=0;
    virtual void TickComponent(float Dt,ELevelTick TickType,FActorComponentTickFunction* ThisTick) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    // Asynchronous world-stepped integration checks, never a fake loop calling Step().
    void TickChecks(double Dt);
    bool TickCycleCheck();
private:
    AFactoryRuntime* Runtime() const;
    TArray<TWeakObjectPtr<AFactoryPhysicsBody>> Bodies;
    TArray<TPair<TWeakObjectPtr<USceneComponent>,FTransform>> ResetVisuals;
    TArray<UPhysicsConstraintComponent*> Connections;
    TArray<FFactoryChaosJob> Jobs;
    FTransform WheelStation,DoorStation;
    FTransform MeasuredVehicle,MeasuredCarriage;
    FVector MeasuredCarriageVelocity=FVector::ZeroVector;
    FVector CarriageTarget;
    FVector RailAxis=FVector::ForwardVector;
    int Phase=0;
    double PhaseTime=0,StableTime=0,LastSample=-1,VehicleSampleTime=-1,CarriageSampleTime=-1,TotalMassKg=0;
    FString VehicleObservationSource,CarriageObservationSource;
    bool Prepare();
    AFactoryPhysicsBody* AddBody(USceneComponent* Root,const FString& Id,double Mass,FBox Bounds);
    void StepJob(FFactoryChaosJob& Job,double Dt);
    void Fault(const FString& Reason,const FFactoryChaosJob* Job=nullptr);
    bool Move(FFactoryChaosJob& Job,const FTransform& Goal);
    void Sample();
    bool DriveCarriage(double Dt);
    int TestPhase=0;
    double TestTime=0;
    TArray<TWeakObjectPtr<AFactoryPhysicsBody>> TestBodies;
    TArray<TPair<FString,bool>> TestResults;
    TMap<FString,double> TestValues;
    UPhysicsConstraintComponent* TestHold=nullptr;
    UPhysicsConstraintComponent* TestBreak=nullptr;
};

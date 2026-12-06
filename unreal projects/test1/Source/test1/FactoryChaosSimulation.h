#pragma once
#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "FactoryLayoutModel.h"
#include "FactoryTaskModel.h"
#include "FactoryModuleStation.h"
#include "FactoryRearSeatParts.h"
#include "FactoryFrontSeatAttachments.h"
#include "FactorySeatRow.h"
#include "FactoryChaosSimulation.generated.h"
class AFactoryPhysicsBody;
class AFactoryRuntime;
class ARobotArm;
class UPhysicsConstraintComponent;
class FJsonObject;
struct FRobotControlFeedback;

struct FFactoryChaosPart
{
    FString Id,Type;
    TWeakObjectPtr<AFactoryPhysicsBody> Rigid;
    FTransform MountInVehicle,TCPInPart;
    FTransform DoorHingeInPart=FTransform::Identity;
    UPhysicsConstraintComponent* Supply=nullptr;
    UPhysicsConstraintComponent* Grip=nullptr;
    UPhysicsConstraintComponent* Mount=nullptr;
    FTransform Measured,MeasuredTarget;
    double SampleTime=-1,SpeedMps=0,ErrorMm=0;
    FVector PickupPosition = FVector::ZeroVector;
    double GripObservedAt = -1, MountedObservedAt = -1, CarriedDistanceCm = 0;
    uint32 StationToolId = 0;
    FString SensorRobotId;
    FFactoryRobotSettings Settings;
    double EmptyToolTravelCm = 0.;
    double ContactPlanWallSeconds = 0.;
    TArray<FFactorySeatMountPoint> RowDatums;
    FVector FeedGoal=FVector::ZeroVector,FeedAxis=FVector::ForwardVector;
    double FeedIntegral=0.;
    bool bFeedArrived=false;
    bool bMounted=false;
    UPhysicsConstraintComponent* CreateAssemblyMount(AActor* Owner,AFactoryPhysicsBody& Car,const FTransform& Pose) const;
    bool IsRetainedOn(const AFactoryPhysicsBody* Car) const;
};
struct FFactoryChaosJob
{
    FFactoryTask Task;
    FTransform TargetInVehicle;
    FTransform DoorHingeInTarget=FTransform::Identity;
    TWeakObjectPtr<ARobotArm> Robot;
    int Stage=0;
    double Elapsed=0,Stable=0;
    double PlannerWaitSeconds=0;
    bool bCommanded=false,bComplete=false;
    int ResumeStage=-1,RecoveryAttempts=0;
    int LoadedDoorAlignments=0;
    double PreviousAlignmentResidual=0.;
    FTransform RecoveryTarget;
    FVector ReleasedTCPInVehicle=FVector::ZeroVector;
    TOptional<FTransform> WithdrawalEndInVehicle;
    double VerifiedWithdrawalCm=0.;
    bool bHaltedAtWithdrawalEnd=false;
};

// A run owns immutable input conditions; editing the next run must not rewrite evidence.
struct FFactoryExperimentRun
{
    FString Name, Outcome, Process, Reason;
    TMap<FString,double> Conditions;
    TMap<FString,FFactoryRobotSettings> RobotConditions;
    double Seconds=0, PeakCommand=0, PeakObserved=0;
    int32 Completed=0, Required=0;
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
    FString ActiveProcessName() const;
    void PublishInspection();
    bool SaveExperimentSettings(const FString& Filename=TEXT("FactoryExperimentSettings.json"));
    bool LoadExperimentSettings(const FString& Filename=TEXT("FactoryExperimentSettings.json"));
    FString ExperimentSettingsStatus;
    FString ExperimentName=TEXT("실험 1");
    TMap<FString,double> ExperimentBaseline;
    TArray<FFactoryExperimentRun> ExperimentRuns;
    void PinExperimentBaseline();
    bool RestoreExperimentBaseline();
    FString ExperimentDifferenceText() const;
    bool ExportExperimentRuns(const FString& Filename=TEXT("FactoryExperimentRuns.json"));
    void BeginExperimentRun();
    void FinishExperimentRun(const FString& Outcome,const FString& Reason=FString());
    int32 RequiredOperations() const {return OperationCount();}
    FString ExperimentHistoryText() const;
    bool RobotTelemetry(const FString& Id,double& Command,double& Observed,double& Fraction,FString& Stage,bool& Linear) const;
    void RecordExperimentSettings(FJsonObject& Report) const;
    double ContactFriction=.65,ContactRestitution=.05;
    bool PartPose(const FString& Id,FTransform& Pose) const;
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
    TWeakObjectPtr<AFactoryPhysicsBody> Vehicle,Carriage;
    TArray<TWeakObjectPtr<ARobotArm>> Robots;
    bool bRunning=false;
    double Clock=0;
    virtual void TickComponent(float Dt,ELevelTick TickType,FActorComponentTickFunction* ThisTick) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    // Asynchronous world-stepped integration checks, never a fake loop calling Step().
    void TickChecks(double Dt);
    void TickModuleCheck(double Dt);
    void TickDoorCheck(double Dt);
    bool TickCycleCheck();
private:
    int32 ActiveExperimentRun=INDEX_NONE;
    bool PrepareDoorTestInput();
    AFactoryRuntime* Runtime() const;
    TArray<TWeakObjectPtr<AFactoryPhysicsBody>> Bodies;
    TArray<TWeakObjectPtr<AFactoryPhysicsBody>> InstalledBodies;
    bool bUsesMountedChannel = false;
    void RegisterInstalledBody(AFactoryPhysicsBody* NewBody);
    void UnregisterInstalledBody(AFactoryPhysicsBody* Detached);
    void ClearInstalledPairs();
    void UpdateVacuumGrips(double Dt);
    TArray<TPair<TWeakObjectPtr<USceneComponent>,FTransform>> ResetVisuals;
    TArray<UPhysicsConstraintComponent*> Connections;
    TArray<FFactoryChaosJob> Jobs;
    enum class ELineStage : uint8 { DockWheels, Wheels, DockCabin, Cabin, DockDoors, Doors, Inspection, Outfeed };
    ELineStage LineStage = ELineStage::DockWheels;
    FTransform WheelStation,CabinDock,DoorStation;
    // This component owns one product's parts, jobs and station progress.
    // IDs in Parts are local to this vehicle.
    FGuid ProductId;
    FFactoryModuleStation SeatHandler,GlassHandler;
    FFactoryModuleStation& Handler(const FString& Id){return FFactoryModuleStation::UsesGlassArm(Id)?GlassHandler:SeatHandler;}
    const FFactoryModuleStation& Handler(const FString& Id) const {return FFactoryModuleStation::UsesGlassArm(Id)?GlassHandler:SeatHandler;}
    FTransform ModuleDock(const FString& Id) const
    {
        FTransform Dock=CabinDock;
        if(FFactoryModuleStation::UsesGlassArm(Id))Dock.AddToTranslation((DoorStation.GetLocation()-WheelStation.GetLocation())*.23);
        return Dock;
    }
    TMap<FString,double> GroupStart,GroupEnd;
    FFactoryRearSeatParts RearSeatParts;
    FFactorySeatRow FrontRow,RearRow;
    const FFactorySeatRow* SeatRow(const FString& Id) const
    {
        return Id == TEXT("module:Seat_Front_Row") ? &FrontRow : Id == TEXT("module:Seat_Rear_Row") ? &RearRow : nullptr;
    }
    FFactoryFrontSeatAttachments FrontSeatAttachments;
    TArray<FString> ModuleSequence;
    int32 ModuleIndex = 0;
    void TransferTo(const FTransform& Destination, ELineStage DockStage);
    bool InspectProduct(FString& Detail) const;
    void WriteProductResult(bool Passed);
    static void RecordPhysicsSettings(FJsonObject& Report);
    int32 OperationCount() const { return Jobs.Num()+ModuleSequence.Num(); }
    FTransform MeasuredVehicle,MeasuredCarriage;
    FVector MeasuredCarriageVelocity=FVector::ZeroVector;
    FVector CarriageTarget;
    FVector RailAxis=FVector::ForwardVector;

    double PhaseTime=0,StableTime=0,LastSample=-1,TotalMassKg=0;
    bool ConfigureFeed(FFactoryChaosPart& Part,const FTransform& Pickup);
    void AdvanceFeeds(double Dt);
    void AddTransferBed(FVector From,FVector To,double WidthCm);
    TArray<TWeakObjectPtr<UStaticMeshComponent>> TransferBeds;
    double PreparationWallSeconds=0,TransferSeconds=0,AssemblySeconds=0;
    bool Prepare();
    AFactoryPhysicsBody* AddBody(USceneComponent* Root,const FString& Id,double Mass,FBox Bounds);
    void StepJob(FFactoryChaosJob& Job,double Dt);
    void Fault(const FString& Reason,const FFactoryChaosJob* Job=nullptr);
    bool Move(FFactoryChaosJob& Job,const FTransform& Goal);
    bool BeginRecovery(FFactoryChaosJob& Job,const FRobotControlFeedback& Feedback);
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

#pragma once
#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "FactoryLayoutModel.h"
#include "FactoryTaskModel.h"
#include "FactoryModuleStation.h"
#include "FactoryFrontSeatPair.h"
#include "FactoryRearSeatParts.h"
#include "FactoryFrontSeatAttachments.h"
#include "FactorySeatRow.h"
#include "FactoryFoldingBench.h"
#include "FactoryAssemblyPathPlanner.h"
#include "FactoryWristCamera.h"
#include "FactoryCycleProgram.h"
#include "FactoryTransportGrip.h"
#include "FactoryChaosSimulation.generated.h"
class AFactoryPhysicsBody;
class AFactoryRuntime;
class ARobotArm;
class UPhysicsConstraintComponent;
class UProceduralMeshComponent;
class UStaticMeshComponent;
class UMaterialInstanceDynamic;
class AFactoryWheelRecovery;
class AFactorySafetyVisitor;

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
class FJsonObject;
struct FRobotControlFeedback;
struct FFactoryPipeline;
struct FFactorySeatDockPlan;

struct FFactoryChaosPart
{
    FString Id,Type;
    TWeakObjectPtr<AFactoryPhysicsBody> Rigid;
    TWeakObjectPtr<AFactoryFoldingBench> FoldingSeat;
    FTransform MountInVehicle,TCPInPart;
    FTransform DoorHingeInPart=FTransform::Identity;
    UPhysicsConstraintComponent* Supply=nullptr;
    UPhysicsConstraintComponent* Grip=nullptr;
    TWeakObjectPtr<UPhysicsConstraintComponent> LastVacuumJoint;
    double LastVacuumLimitN=-1.;
    FFactoryTransportGrip TransportGrip;
    double LastFastGripUse=-1.;
    UPhysicsConstraintComponent* Mount=nullptr;
    FTransform Measured,MeasuredTarget;
    double SampleTime=-1,SpeedMps=0,ErrorMm=0,ObservationConfidence=0;
    FString ObservationSource;
    FVector PickupPosition = FVector::ZeroVector;
    double GripObservedAt = -1, MountedObservedAt = -1, CarriedDistanceCm = 0;
    uint32 StationToolId = 0;
    FString SensorRobotId;
    bool bSafetyHeld=false;
    int32 SafetyStops=0,SafetyResumes=0;
    double SafetyHoldSeconds=0.;
    int32 TravelScans=0,TravelReturns=0,TravelDetours=0;
    FFactoryRobotSettings Settings;
    FFactoryWristSurvey Vision;
    FTransform SupplyDatum=FTransform::Identity;
    FTransform RecoveryNominalTCP=FTransform::Identity;
    double EmptyToolTravelCm = 0.;
    double ContactPlanWallSeconds = 0.;
    double SeatStationSeconds=0.,TimedCarrySeconds=0.,TimedEmptySeconds=0.,PeakTimedCarryCmS=0.;
    double SeatIngressSeconds=0.,SeatSearchSeconds=0.,SeatRouteEstimate=0.;
    TSharedPtr<FFactorySeatDockPlan> DockPlan;
    int32 DockPlannedSpans=0,DockMatchedBodies=0;
    double DockWorkerSeconds=0.,DockInitializeWallSeconds=0.;
    int32 SeatPlannedPoses=0,SeatGripCandidates=0,SeatEdgeChecks=0;
    // Chosen once per physical workpiece, including retries and recovery.
    TOptional<bool> AutomaticPath;
    FFactoryCycleProgram Candidate;
    TSharedPtr<const FFactoryCycleProgram> Verified;
    bool bHomeConfirmed=false,bInterrupted=false,bNeedsMountRepair=false;
    int32 ReplayedLegs=0,Replacements=0,SkippedDuplicateChecks=0;
    FTransform NominalGrip=FTransform::Identity;
    bool bUsedSeatRoute=false;
    TArray<FFactorySeatMountPoint> RowDatums;
    FVector FeedGoal=FVector::ZeroVector,FeedAxis=FVector::ForwardVector;
    double FeedIntegral=0., FeedStartedAt=0.;
    bool bFeedArrived=false;
    bool bMounted=false;
    double WheelRadiusM=.33,WheelWidthM=.20;
    UPhysicsConstraintComponent* CreateAssemblyMount(AActor* Owner,AFactoryPhysicsBody& Car,const FTransform& Pose) const;
    bool IsRetainedOn(const AFactoryPhysicsBody* Car) const;
};
struct FFactoryChaosLaserReading
{
    FString Source;
    double ExposureTime=-1.;
    FVector Origin=FVector::ZeroVector,MeasuredCenter=FVector::ZeroVector;
    double SampleTime=-1,ResidualMm=0,Confidence=0;
    int32 HitCount=0;
    bool bValid=false;
    FString Failure;
    // Historical samples used by the decision, in world cm. Origins may move per ray.
    TArray<FVector> RayOrigins,RayEnds,HitPoints;
    TArray<bool> RayHits;
};
struct FFactoryDoorInspectionView
{
    FVector Observed=FVector::ZeroVector,Target=FVector::ZeroVector;
    double SampleTime=-1,Age=0,ErrorMm=0,AngleDeg=0,SpeedMps=0,GripGapMm=0;
    bool Fresh=false,Grip=false,Mounted=false;
};
struct FFactoryDoorPickup
{
    FFactoryWristReading ContactView;
    TOptional<FTransform> CorrectedGoal;
    TOptional<FTransform> ReseatGoal;
    FVector TangentTrim=FVector::ZeroVector;
    bool bLiftedForReseat=false;
    double ViewStartedAt=-1., ErrorMm=-1., AngleDegrees=-1.;
    int32 Corrections=0;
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
    FFactoryChaosLaserReading Laser[3]; // Dock hub, pre-insertion hub, mounted wheel.
    int32 ActiveLaserStep=INDEX_NONE,LaserRayIndex=0;
    double LaserRayElapsed=0;
    FVector LaserOrigin=FVector::ZeroVector,LaserAim=FVector::ZeroVector;
    TArray<FVector> LaserCenterSamples;
    int ResumeStage=-1,RecoveryAttempts=0;
    int32 WheelRecoveryPhase=0,WheelReplacementCount=0;
    double WheelRecoverySeconds=0,WheelRecoveryStable=0;
    FString WheelRecoveryStatus;
    int LoadedDoorAlignments=0;
    int32 RouteHits=0,OnlinePlans=0;
    double PreviousAlignmentResidual=0.;
    FTransform RecoveryTarget;
    FVector ReleasedTCPInVehicle=FVector::ZeroVector;
    TOptional<FTransform> WithdrawalEndInVehicle;
    TOptional<FTransform> DoorPadClearanceInVehicle;
    TOptional<FVector> PadClearanceEndInVehicle;
    FRobotMotionTrajectory HomePath;
    double VerifiedWithdrawalCm=0.;
    bool bHaltedAtWithdrawalEnd=false;
    TSharedPtr<FAssemblyPath> AssemblyPath;
    TSharedPtr<FactoryAssemblyPathPlanner::ISearch> PendingAssembly;
    FAssemblyPathInput PathInput;
    double WheelWithdrawalCm() const { return AssemblyPath ? PathInput.Withdrawal : 30.; }
    FString PathCache,ForbiddenPair;
    int32 AvoidanceAttempts=0;
    double SensorHoldAt=-1.;
    double PlanStartWall=-1.,SearchWall=0.,FirstPassedWall=-1.,RetreatAt=-1.,RetentionSeconds=0.;
    int32 ForbiddenContacts=0;
    uint8 CommandedAssemblyLegs=0;
    FDateTime PlanRequestedUtc,PlanPassedUtc;
    FFactoryDoorPickup DoorPickup;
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
    virtual ~UFactoryChaosSimulation() override;
    bool Start();
    bool StageFirstProduct(bool bWaitForOrder=true);
    void RefreshSeatDockPlans();
    bool ResumeProduction(bool ReplacePart=false);
    bool CanRecover() const;
    bool CanReplaceFaultPart() const;
    FString RecoveryTargetText() const;
    bool TryAdmitQueuedVehicle();
    FString LineWorkText() const;
    bool HasActiveLine() const;
    void Stop();
    void Clear();
    bool IsPrepared() const {return Vehicle.IsValid()||Pipeline.IsValid();}
    bool IsStockStaged() const {return bStockStaged;}
    FString Summary() const;
    FString ActiveProcessName() const;
    int32 OperationCount() const { return Jobs.Num()+ModuleSequence.Num(); }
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
    bool WheelCloseupTarget(int32 PreferredIndex,int32& WheelIndex,FVector& Wheel,FVector& Hub,
        FQuat& BodyRotation,FString& Stage,int32* JobStage=nullptr) const;
    bool ActiveWheelLaserVisual(FVector& Origin,FVector& Center,FQuat& Rotation,float& Progress) const;
    FString WheelLaserSummary() const;
    bool ReadWheelLaser(int32 Step,FFactoryChaosLaserReading& Reading,bool& Active) const;
    const UFactoryChaosSimulation* ObservationProduct(bool Door=false) const;
    FString ObservationProductLabel(bool Door=false) const;
    FString WheelRecoverySummary() const;
    bool CanCallSafetyWorker() const;
    bool CallSafetyWorker();
    FString SafetyWorkerSummary() const;
    bool CanResumeWheelRecovery() const;
    void ResumeWheelRecovery();
    UPROPERTY(EditAnywhere,Category="Factory|Safety",meta=(Units="cm",ClampMin="50")) double RecoverySafetyRadiusCm=180.;
    bool DoorCloseupTarget(int32 PreferredIndex,int32& Index,FVector& Door,FVector& Hinge,
        FQuat& VehicleRotation,FString& Stage,int32& JobStage) const;
    FString DoorProgressSummary(int32 PreferredIndex) const;
    bool DoorInspectionFrame(int32 Index,FFactoryDoorInspectionView& View) const;
    FString DoorInspectionSummary(int32 Index) const;
    void StartDoorLaserScan(int32 PreferredIndex=INDEX_NONE);
    bool IsDoorLaserScanning(int32 Index) const;
    FString DoorLaserSummary(bool Detailed=false) const;
    void SetSensorDemo(int32 Mode);
    FString SensorDemoSummary() const;
    void SetObservationProvider(TSharedPtr<IFactoryChaosObservationProvider> Provider)
    {ObservationProvider=MoveTemp(Provider);}
    UPROPERTY(EditAnywhere,Category="Chaos|Transport",meta=(Units="kg")) double ChassisMassKg=600;
    UPROPERTY(EditAnywhere,Category="Chaos|Transport",meta=(Units="kg")) double CarriageMassKg=300;
    UPROPERTY(EditAnywhere,Category="Chaos|Transport",meta=(Units="N")) double MotorForceLimitN=12000;
    UPROPERTY(EditAnywhere,Category="Chaos|Transport",meta=(Units="m/s")) double CruiseSpeedMps=1.8;
    UPROPERTY(EditAnywhere,Category="Chaos|Grip",meta=(Units="N")) double MechanicalGripCapacityN=1500;
    UPROPERTY(EditAnywhere,Category="Chaos|Grip") double VacuumPressurePa=60000;
    UPROPERTY(EditAnywhere,Category="Chaos|Grip") double VacuumLeakPerSecond=0;
    UPROPERTY(EditAnywhere,Category="Chaos|Sensors") bool bPublishMeasurements=true;
    UPROPERTY(EditAnywhere,Category="Chaos|Sensors") double SamplePeriod=.02;
    UPROPERTY(EditAnywhere,Category="Chaos|Sensors") double MaxSampleAge=.15;
    UPROPERTY(EditAnywhere,Category="Chaos|Sensors") bool bEnableFrontLeftLaser=true;
    UPROPERTY(VisibleAnywhere,Category="Chaos|State") int BodyCount=0;
    UPROPERTY(VisibleAnywhere,Category="Chaos|State") int CompletedTasks=0;
    UPROPERTY(VisibleAnywhere,Category="Chaos|State") FString Failure;
    FString FailureTask,FailureEvidence;
    int32 FailureStage=INDEX_NONE;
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
    void TickModuleCheck(double Dt);
    void TickDoorCheck(double Dt);
    bool TickCycleCheck();
private:
    UPROPERTY(Transient) TMap<FString,TObjectPtr<AFactoryWheelRecovery>> WheelRecoveryMachines;
    UPROPERTY(Transient) TObjectPtr<AFactorySafetyVisitor> SafetyVisitor;
    UPROPERTY(Transient) TArray<TObjectPtr<AActor>> RecoveryStockVisuals;
    bool BeginWheelRecovery(FFactoryChaosJob& Job);
    void AdvanceWheelRecovery(FFactoryChaosJob& Job,double Dt);
    bool SupplyRecoveryWheel(FFactoryChaosJob& Job);
    bool RecoveryZoneOccupied(const AActor* Arm) const;
    bool UpdateSafetyHold(FFactoryChaosPart& Part,const AActor& Arm,double Dt);
    AActor* FindSafetyVisitArm(const UFactoryChaosSimulation*& Product) const;
    void ClearWheelRecovery();
    void RefreshSafetyActors();
    void TickWheelRecoveryCheck(double Dt);
    TArray<TWeakObjectPtr<AActor>> SafetyActors;
    double NextSafetyRefresh=0;
    int32 SensorDemoMode=0;
    double SensorDemoStarted=-1;
    double SensorReceivedSample=-1,SensorReceivedAt=-1;
    struct FPendingObservation {FFactoryChaosObservation Reading;double Due=0;};
    TMap<FString,TArray<FPendingObservation>> PendingObservations;
    FFactoryChaosObservation ObserveSensor(const FString& Id);
    int32 ActiveExperimentRun=INDEX_NONE;
    friend struct FFactoryPipeline;
    TSharedPtr<FFactoryPipeline> Pipeline;
    TWeakObjectPtr<UFactoryChaosSimulation> LineOwner;
    UPROPERTY(Transient) TArray<TObjectPtr<UFactoryChaosSimulation>> Following;
    TArray<TWeakObjectPtr<AActor>> ProductVisuals;
    TArray<TWeakObjectPtr<UStaticMeshComponent>> ShippedMeshes;
    TMap<TWeakObjectPtr<UPrimitiveComponent>,ECollisionEnabled::Type> ShippedCollision;
    int32 LineNumber=0;
    double AdmittedAt=0.,DockWaitSeconds=0.;
    bool bShipped=false;
    TOptional<FTransform> WaitingDock;
    void StepProduct(float Dt);
    void ReleaseProductBodies();
    void RetireProduct();
    TWeakObjectPtr<UFactoryChaosSimulation> FaultProduct;
    FString FaultPartId;
    bool bResumeThisProduct=false;
    FVector SuspendedCarriageTarget=FVector::ZeroVector;
    struct FRecoveryEvent { double Time; FString Part,Robot,Action,Reason; };
    TArray<FRecoveryEvent> RecoveryEvents;
    void BeginProgram(FFactoryChaosPart& P,const FString& Port,const FTransform& Base,const FTransform& Target,const FTransform& Tool,const ARobotArm* JointArm=nullptr);
    void FinishProgram(FFactoryChaosPart& P);
    bool ReplaceFeedPart(FFactoryChaosPart& Part,FString& Reason);
    void HoldProduct();
    void BeginLineIfEnabled();
    FString SensorPrefix() const {return LineNumber>0?TEXT("product/")+ProductId.ToString(EGuidFormats::Digits)+TEXT("/"):FString();}
    bool CheckPipelineBatch();
    UFactoryChaosSimulation* LineRoot() { return LineOwner.IsValid()?LineOwner.Get():this; }
    const UFactoryChaosSimulation* LineRoot() const { return LineOwner.IsValid()?LineOwner.Get():this; }
    bool InstallStationTestFixture(const TArray<FString>& Modules);
    AFactoryRuntime* Runtime() const;
    TArray<TWeakObjectPtr<AFactoryPhysicsBody>> Bodies;
    TArray<TWeakObjectPtr<AFactoryPhysicsBody>> InstalledBodies;
    bool bUsesMountedChannel = false;
    ECollisionChannel MountedChannel=ECC_GameTraceChannel2;
    void RegisterInstalledBody(AFactoryPhysicsBody* NewBody);
    void UnregisterInstalledBody(AFactoryPhysicsBody* Detached);
    void ClearInstalledPairs();
    void UpdateVacuumGrips(double Dt);
    TArray<TPair<TWeakObjectPtr<USceneComponent>,FTransform>> ResetVisuals;
    TArray<UPhysicsConstraintComponent*> Connections;
    UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> WheelLaserSheet;
    UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> WheelLaserContour;
    UPROPERTY(Transient) TObjectPtr<UStaticMeshComponent> WheelLaserContact;
    UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> WheelLaserRed;
    UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> WheelLaserWhite;
    UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> WheelLaserTrail;
    double WheelLaserVisualSeconds=0;
    UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> DoorLaserSurface;
    UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> DoorLaserGlow;
    UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> DoorLaserCore;
    struct FDoorLaserState
    {
        int32 Index=INDEX_NONE,Rows=0,Hits=0,Rays=0,Occluded=0;
        double Elapsed=0,Accumulator=0,SampleTime=-1,MinRangeCm=0,MaxRangeCm=0;
        bool Active=false;
        FString Status=TEXT("문 스캔 대기");
        FTransform ScanFrame=FTransform::Identity;
        FVector ScanExtent=FVector::ZeroVector;
        TArray<FVector> Trail; // Target-body local points; remain attached when the door moves.
    } DoorLaser;
    TMap<FString,uint8> DoorLaserAutoStages;
    void UpdateDoorLaserScan(float Dt);
    void ClearDoorLaserScan();
    TWeakObjectPtr<UPhysicsConstraintComponent> ChassisClamp;
    TArray<FFactoryChaosJob> Jobs;
    TSet<TWeakObjectPtr<ARobotArm>> ParkedDoorArms;
    enum class ELineStage : uint8 { DockWheels, Wheels, DockCabin, Cabin, DockDoors, Doors, Inspection, Outfeed };
    ELineStage LineStage = ELineStage::DockWheels;
    ELineStage WaitingStage = ELineStage::DockWheels;
    FTransform WheelStation,CabinDock,GlassDock,DoorStation;
    // This component owns one product's parts, jobs and station progress.
    // IDs in Parts are local to this vehicle.
    FGuid ProductId;
    bool bSplitSeatHandlers=false;
    FFactoryModuleStation SeatHandler,RightSeatHandler,GlassHandler;
    TArray<TWeakObjectPtr<AFactoryPhysicsBody>> OpticalQueue;
    void PrepareNextOpticalSurface();
    FFactoryModuleStation& Handler(const FString& Id){auto* Root=LineRoot();return FFactoryModuleStation::UsesGlassArm(Id)?Root->GlassHandler:(Id==TEXT("module:Seat_Front_R")&&Root->bSplitSeatHandlers?Root->RightSeatHandler:Root->SeatHandler);}
    const FFactoryModuleStation& Handler(const FString& Id) const {auto* Root=LineRoot();return FFactoryModuleStation::UsesGlassArm(Id)?Root->GlassHandler:(Id==TEXT("module:Seat_Front_R")&&Root->bSplitSeatHandlers?Root->RightSeatHandler:Root->SeatHandler);}
    FTransform ModuleDock(const FString& Id) const
    {
        return FFactoryModuleStation::UsesGlassArm(Id)?GlassDock:CabinDock;
    }
    TMap<FString,double> GroupStart,GroupEnd;
    FFactoryRearSeatParts RearSeatParts;
    FFactorySeatRow FrontRow,RearRow;
    TWeakObjectPtr<AFactoryFoldingBench> FoldingBench;
    const FFactorySeatRow* SeatRow(const FString& Id) const
    {
        return Id == TEXT("module:Seat_Front_Row") ? &FrontRow : Id == TEXT("module:Seat_Rear_Row") ? &RearRow : nullptr;
    }
    FFactoryFrontSeatAttachments FrontSeatAttachments;
    TArray<FString> ModuleSequence;
    // A paired step owns two wrists until both mounts and both returns pass.
    // ModuleIndex remains the start of that step for downstream occupancy.
    int32 ModuleIndex = 0;
    FFactoryFrontSeatPair FrontSeats;
    bool IsCurrentModule(int32 Index) const
    {
        return LineStage==ELineStage::Cabin && ModuleSequence.IsValidIndex(Index) &&
            (FrontSeats.Active()?FrontSeats.Pending(Index-ModuleIndex):Index==ModuleIndex);
    }
    void StepCabin(double Dt);
    bool StepCabinPart(FFactoryChaosPart& Part,double Dt,bool PrepareOnly=false);
    void TransferTo(const FTransform& Destination, ELineStage DockStage);
    bool InspectProduct(FString& Detail) const;
    void WriteProductResult(bool Passed);
    static void RecordPhysicsSettings(FJsonObject& Report);
    FTransform TestRackPose=FTransform::Identity;
    void RecordPartMeasurements(FJsonObject& Row,const FFactoryChaosPart& Part) const;
    FTransform MeasuredVehicle,MeasuredCarriage;
    bool ConfirmVehicleDock(const FTransform& Dock,bool CarriageSettled,bool ExitPlane=false);
    FVector MeasuredCarriageVelocity=FVector::ZeroVector;
    FVector CarriageTarget;
    FVector RailAxis=FVector::ForwardVector;

    double PhaseTime=0,StableTime=0,LastSample=-1,VehicleSampleTime=-1,CarriageSampleTime=-1,TotalMassKg=0;
    FString VehicleObservationSource,CarriageObservationSource;
    bool ConfigureFeed(FFactoryChaosPart& Part,const FTransform& Pickup);
    bool ConnectFeedRail(FFactoryChaosPart& Part);
    bool RearDoorPending(const FString& TaskId) const;
    void AdvanceFeeds(double Dt);
    void AddTransferBed(FVector From,FVector To,double WidthCm);
    TArray<TWeakObjectPtr<UStaticMeshComponent>> TransferBeds;
    double PreparationWallSeconds=0,TransferSeconds=0,AssemblySeconds=0;
    double FinalInspectionAt=-1.;
    bool Prepare();
    bool bStockStaged=false;
    bool ApplyCabinRecipe(FString& Error);
    AFactoryPhysicsBody* AddBody(USceneComponent* Root,const FString& Id,double Mass,FBox Bounds);
    void StepJob(FFactoryChaosJob& Job,double Dt);
    void StepRobotJob(FFactoryChaosJob& Job,double Dt);
    bool WheelStationClearForTransfer() const;
    void ReuseLockedChassisView(FFactoryChaosPart& Part) const;
    void Fault(const FString& Reason,const FFactoryChaosJob* Job=nullptr,const FString& PartId=FString());
    bool Move(FFactoryChaosJob& Job,const FTransform& Goal);
    bool AdvanceWheelLaser(FFactoryChaosJob& Job,int32 Step,double Dt);
    void UpdateWheelLaserVisual();
    void ClearWheelLaserVisual();
    void ReleaseObservationVisuals();
    bool ConfirmDoorPickup(FFactoryChaosJob& Job,FFactoryChaosPart& Part,const FTransform& Actual,const FTransform& Command);
    FString SingleWheelCase;
    bool bStockWheelFixture=false;
    FVector DefaultSupplyCentre=FVector::ZeroVector,ShiftedSupplyCentre=FVector::ZeroVector;
    bool PlanWheel(FFactoryChaosJob& Job,FFactoryChaosPart& Part,const FTransform& Mount,const FVector& Out);
    void ObserveWheelContacts(ARobotArm& Arm,AFactoryPhysicsBody& Wheel);
    void WheelContact(AFactoryPhysicsBody& Body,AActor* Other,UPrimitiveComponent* Component);
    void AddWheelCaseJig(const FVector& Supply,const FVector& Mount);
    bool RecordWheelCase(FJsonObject& Report) const;
    bool BeginRecovery(FFactoryChaosJob& Job,const FRobotControlFeedback& Feedback);
    void Sample();
    bool DriveCarriage(double Dt,double AttachedMassKg=-1.);
    int TestPhase=0;
    double TestTime=0;
    TArray<TWeakObjectPtr<AFactoryPhysicsBody>> TestBodies;
    TArray<TPair<FString,bool>> TestResults;
    TMap<FString,double> TestValues;
    UPhysicsConstraintComponent* TestHold=nullptr;
    UPhysicsConstraintComponent* TestBreak=nullptr;
};

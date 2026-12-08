#pragma once
#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "FactoryLayoutModel.h"
#include "FactoryTaskModel.h"
#include "FactoryModuleStation.h"
#include "FactoryRearSeatParts.h"
#include "FactoryFrontSeatAttachments.h"
#include "FactorySeatRow.h"
#include "FactoryFoldingBench.h"
#include "FactoryAssemblyPathPlanner.h"
#include "FactoryWristCamera.h"
#include "FactoryCycleProgram.h"
#include "FactoryChaosSimulation.generated.h"
class AFactoryPhysicsBody;
class AFactoryRuntime;
class ARobotArm;
class UPhysicsConstraintComponent;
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
    UPhysicsConstraintComponent* Mount=nullptr;
    FTransform Measured,MeasuredTarget;
    double SampleTime=-1,SpeedMps=0,ErrorMm=0;
    FVector PickupPosition = FVector::ZeroVector;
    double GripObservedAt = -1, MountedObservedAt = -1, CarriedDistanceCm = 0;
    uint32 StationToolId = 0;
    FString SensorRobotId;
    int32 TravelScans=0,TravelReturns=0,TravelDetours=0;
    FFactoryRobotSettings Settings;
    FFactoryWristSurvey Vision;
    FTransform SupplyDatum=FTransform::Identity;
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
struct FFactoryDoorPickup
{
    FFactoryWristReading ContactView;
    TOptional<FTransform> CorrectedGoal;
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
    int ResumeStage=-1,RecoveryAttempts=0;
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
    TWeakObjectPtr<UPhysicsConstraintComponent> ChassisClamp;
    TArray<FFactoryChaosJob> Jobs;
    TSet<TWeakObjectPtr<ARobotArm>> ParkedDoorArms;
    enum class ELineStage : uint8 { DockWheels, Wheels, DockCabin, Cabin, DockDoors, Doors, Inspection, Outfeed };
    ELineStage LineStage = ELineStage::DockWheels;
    ELineStage WaitingStage = ELineStage::DockWheels;
    FTransform WheelStation,CabinDock,DoorStation;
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
        FTransform Dock=CabinDock;
        if(FFactoryModuleStation::UsesGlassArm(Id))Dock.AddToTranslation((DoorStation.GetLocation()-WheelStation.GetLocation())*.23);
        return Dock;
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
    int32 ModuleIndex = 0;
    void TransferTo(const FTransform& Destination, ELineStage DockStage);
    bool InspectProduct(FString& Detail) const;
    void WriteProductResult(bool Passed) const;
    static void RecordPhysicsSettings(FJsonObject& Report);
    FTransform TestRackPose=FTransform::Identity;
    void RecordPartMeasurements(FJsonObject& Row,const FFactoryChaosPart& Part) const;
    FTransform MeasuredVehicle,MeasuredCarriage;
    bool ConfirmVehicleDock(const FTransform& Dock,bool CarriageSettled);
    FVector MeasuredCarriageVelocity=FVector::ZeroVector;
    FVector CarriageTarget;
    FVector RailAxis=FVector::ForwardVector;

    double PhaseTime=0,StableTime=0,LastSample=-1,TotalMassKg=0;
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
    void ReuseLockedChassisView(FFactoryChaosPart& Part) const;
    void Fault(const FString& Reason,const FFactoryChaosJob* Job=nullptr,const FString& PartId=FString());
    bool Move(FFactoryChaosJob& Job,const FTransform& Goal);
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
    bool DriveCarriage(double Dt);
    int TestPhase=0;
    double TestTime=0;
    TArray<TWeakObjectPtr<AFactoryPhysicsBody>> TestBodies;
    TArray<TPair<FString,bool>> TestResults;
    TMap<FString,double> TestValues;
    UPhysicsConstraintComponent* TestHold=nullptr;
    UPhysicsConstraintComponent* TestBreak=nullptr;
};

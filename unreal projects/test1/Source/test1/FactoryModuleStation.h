#pragma once

#include "CoreMinimal.h"

class AActor;
class AFactoryCabinArm;
class AFactoryPhysicsBody;
class UPhysicsConstraintComponent;
class FJsonObject;
struct FFactoryChaosPart;

enum class EFactoryModuleStep : uint8 { Running, Complete, Failed };

struct FFactorySeatMountPoint
{
    int32 Set;
    FVector Position;
};

struct FFactorySeatDatumReading
{
    int32 RigidSet=0;
    FVector TargetWorld=FVector::ZeroVector;
    double SensedMm=0.,PhysicalMm=0.;
    double ErrorMm() const { return FMath::Max(SensedMm,PhysicalMm); }
};

struct FFactorySeatDatumInspection
{
    static constexpr double LimitMm=5.;
    FFactorySeatDatumReading Points[8];
    int32 Count=0,Worst=0;
    bool bValid=false;
    bool Passed() const { return bValid&&Count>0&&Points[Worst].ErrorMm()<=LimitMm; }
    FString Failure() const;
    static void AppendPoints(const FString& Type,FVector MeshOffset,const FTransform& InRow,TArray<FFactorySeatMountPoint>& Out);
    static FFactorySeatDatumInspection Measure(const FFactoryChaosPart& Part,const AFactoryPhysicsBody* Vehicle,
        double Clock,double MaxAge);
};

/** Cartesian handling assist with an orientable wrist. One instance belongs to
 * one work station and one workpiece at a time; the product owns the mount. */
// Resolves a stationary carried load from a sequence of real Chaos poses.
struct FFactorySeatDwell
{
    FVector PreviousCentres[2]={FVector::ZeroVector,FVector::ZeroVector};
    FQuat PreviousRotations[2]={FQuat::Identity,FQuat::Identity};
    double LastClock=-1.,Duration=0.,UnobservedCm=0.,ObservedEdgeCmS=0.;
    bool Sample(const AFactoryPhysicsBody& Load,const AFactoryPhysicsBody& Tool,double Clock,double Dt,double BudgetCm);
};

struct FFactoryModuleStation
{
    static bool UsesGlassArm(const FString& Id) {return Id.EndsWith(TEXT("Windshield"))||Id.EndsWith(TEXT("RearGlass"));}
    static const TCHAR* Group(const FString& Id) {return UsesGlassArm(Id)?TEXT("고정 유리 장착"):Id.Contains(TEXT("Seat_Front"))?TEXT("전석 조립"):TEXT("후석 조립");}
    static TArray<FString> DefaultPorts(bool Glass, bool AssembleRearSeatAsRow);
    static AFactoryPhysicsBody* CreateParkedTool(AActor* Owner, AFactoryCabinArm& Arm, const FTransform& DriveBase);
    static bool Handles(const FString& ModuleId);
    static bool TracksRigidSeat(const FString& ModuleId);
    static void PrepareAtDock(FFactoryChaosPart& Part,const FTransform& Dock,AFactoryCabinArm& Arm,
        const TMap<const AFactoryPhysicsBody*,FTransform>& BodyFrames,bool AllowRepair);
    static FTransform SupplyPose(const FString& ModuleId, const FTransform& DockedVehicleWorld,
                                 const FTransform& MountInVehicle,const AFactoryPhysicsBody* Load=nullptr);
    static bool PrimeRepeatSeatStart(AActor* Owner,const AFactoryPhysicsBody& Vehicle,const FFactoryChaosPart& Previous,FString& Reason);
    EFactoryModuleStep Step(AActor* Owner, AFactoryPhysicsBody& Vehicle, FFactoryChaosPart& Part,
                            double Dt, double Clock, double MaxAge, double VacuumPa,
                            const FTransform& Dock,const FTransform& CarrierEncoder,bool PrepareOnly=false);
    bool PreparedFor(const FString& Id) const {return bSetupCompleted && PartId==Id;}
    bool WaitingForOtherSeat() const {return bFrontWaiting;}
    void Hold();
    void HoldWithPayload(const FFactoryChaosPart& Part);
    // Drop only the completed job. The mounted part belongs to the product,
    // while the same physical wrist and world drive continue to the next rack.
    void FinishJob();
    bool SaveCycleSeatRoute(const FFactoryChaosPart& Part,const FString& File) const;
    bool CanResumeCheckpoint(FString& Why) const;
    bool ResumeCheckpoint(bool Replacement,FString& Why);
    bool SaveVerifiedRoute(const FFactoryChaosPart& Part) const;
    static bool ProbeIngressWaypoint(AActor* Owner,const AFactoryPhysicsBody& Vehicle,const FFactoryChaosPart& Part,
        int32 Waypoint,const FString& Offsets,FJsonObject& Report,FString& Error);
    void Clear();

    FString Status, Error;
    uint32 ToolInstanceId() const;
    bool IsTraversingWaypoint(int32 Index) const {return Phase==EPhase::Traverse && SeatWaypoint==Index;}
    bool SpeedTelemetry(double& Limit,double& Measured) const;
    double ActiveSpeedFraction=1.;
    double MeasuredRackTravelCm = 0.;
    double RackDistanceCm = 0.;
    // Front attachment datums of the rear cushion, from the measured seat
    // pose. A negative value means no corresponding fit measurement.
    FVector2D CushionAnchorErrorMm=FVector2D(-1.,-1.);

private:
    friend struct FFactoryFrontSeatPair;
    int32 FrontStopBefore=INDEX_NONE;
    bool bFrontWaiting=false;
    double CommandSpeedLimitCmS=0.;
    enum class EPhase : uint8 { RaiseEmpty, CrossAisle, RackStandoff, Approach, Capture, Lift, Entry, Traverse, Upright, Seat, Retain, Retreat, Park, Done, Fault };
    EPhase Phase = EPhase::Approach;
    TWeakObjectPtr<AFactoryCabinArm> Arm;
    TWeakObjectPtr<AFactoryPhysicsBody> Tool;
    TWeakObjectPtr<UPhysicsConstraintComponent> Axes;
    FString PartId;
    FTransform DriveBase, Reference, ToolInPart, GripInPart, Supply, ReleasePose;
    FTransform ParkPose, AboveSupply, PickupStandoff;
    FTransform EmptyStrokeStart;
    double EmptyStrokeFraction=0.;
    bool bEmptyStrokeStarted=false;
    bool bTimedSeatRoute=false;
    bool bReplanAfterPause=false;
    double RouteFeedCmS=0.;
    FFactorySeatDwell RailDwell;
    TArray<FVector> RejectedSeatPads;
    TArray<FTransform> ExitInVehicle;
    TArray<FTransform> IngressInVehicle;
    TArray<FTransform> GlassTransferInVehicle;
    int32 GlassTransferIndex=0,HomeIndex=0;
    bool bSetupCompleted=false;
    TArray<FTransform> HomeWaypoints;
    TOptional<FTransform> DepthVia;
    double DepthHoldStarted=-1.;
    bool bReusedPickup=false,bReusedEntry=false,bReusedHome=false;
    TOptional<EPhase> FaultPhase;
    FTransform LastLinkCheck=FTransform::Identity;
    double LastLinkTime=-1.;
    TOptional<FVector> CushionOffsetInVehicle;
    double CushionPitchDegrees=0.;
    TArray<double> TransitGapsCm;
    double BackDockGapCm=0.;
    TArray<TArray<double>> SeatSectionGapsCm;
    FTransform PlanningVehicle=FTransform::Identity,PlanningStart=FTransform::Identity;
    bool WriteRoute(const FFactoryChaosPart& Part,const FString& File) const;
    bool ReadRoute(const FFactoryChaosPart& Part,const AFactoryPhysicsBody& Vehicle,FTransform& Surface,const FString& File,TArray<FTransform>& PriorIngress,bool* Unchanged=nullptr,bool VariableIngress=false);
    bool bBackingAwayFromPad=false;
    FVector PreviousToolPosition = FVector::ZeroVector;
    bool bReusingTool = false;
    double Elapsed = 0, Stable = 0, MountDeviationSeconds = 0;
    bool bHoldingStop = false;
    bool bHoldingWorker = false;
    int32 DampingAttempts = 0;
    int32 SeatWaypoint = 0;
    int32 RetreatWaypoint = 0;
    double DampingTime = 0, CalmTime = 0;
    double BestGoalDistanceCm = TNumericLimits<double>::Max(), NoProgressSeconds = 0;
    FTransform LeadInPartInVehicle, LeadInToolInVehicle, RetryStartPartInVehicle;
    FString RetryCause, RetryCollider;
    double RetryTimeout = 0.;
    bool bHasLeadIn = false;
    int32 ContactRetries = 0;
    bool bBackingOff = false;
    bool bSeatServo = false;
    bool bLoadVelocityServo=false;
    FVector LoadPositionIntegral=FVector::ZeroVector,LoadAngleIntegral=FVector::ZeroVector;
    void SetLoadVelocityServo(bool Enable);
    void DriveLoadVelocity(const FFactoryChaosPart& Part,const FTransform& Desired,double Dt,const FTransform* PreviousGoal=nullptr,
        double FineCorrection=0.);
    double BolsterDescentHeightCm = 2.;
    double GuideFraction = 0.;
    int32 MeasuredSeatQuarter=0;
    double LastSeatQuarterSeconds=0.;
    int32 RecheckedWaypoint=INDEX_NONE;
    double PreviousRejoinRemainingCm=0.;
    TOptional<FTransform> MeasuredGuideStartInVehicle;
    TSharedPtr<struct FFactorySeatReplan> SeatReplan;
    TOptional<FTransform> DetourInVehicle;
    double DetourExitGapCm=0.,LastReplanClock=-10.,LastBridgeCheckClock=-1.;
    int32 ReplansAtKnot=0;
    FVector DockPositionIntegralCm=FVector::ZeroVector;
    FVector DockRotationIntegralRad=FVector::ZeroVector;
    double SeatAxisLimitN=0, SeatTorqueLimitNm=0, PeakGripLinearImpulseNs=0, PeakGripAngularImpulseNms=0;
    bool Initialize(AActor* Owner, AFactoryPhysicsBody& Vehicle, FFactoryChaosPart& Part);
    EFactoryModuleStep Fail(const FString& Reason);
    void Next(EPhase NewPhase);
    void Drive(const FTransform& Goal, double CmPerSecond, double Dt,double Rate=1.,
        const FTransform* PreviousGuide=nullptr,const FTransform* NextGuide=nullptr);
};

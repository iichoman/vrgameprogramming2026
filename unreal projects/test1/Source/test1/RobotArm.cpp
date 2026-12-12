#include "RobotArm.h"
#include "Async/ParallelFor.h"
#include "FactoryWristCamera.h"
#include "RobotChaosPhysics.h"
#include "FactoryPhysicsBody.h"
#include "DoorGripperGeometry.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/BoxComponent.h"
#include "HAL/PlatformTime.h"
#include "CoreGlobals.h"
#include "Engine/World.h"
#include "Misc/ScopeExit.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "FactoryTaughtRoute.h"
#include "FactoryAssemblyPathPlanner.h"
#include "RobotCommercialProfile.h"

namespace
{
// Explicit test-runner opt-in: a blocking simulation loop cannot advance the
// rendering frame counter. Interactive PIE always retains its frame budget.
bool SynchronousMotionTest()
{
    static const bool Enabled=FApp::IsUnattended()&&FParse::Param(FCommandLine::Get(),TEXT("RobotMotionSynchronousTest"));
    return Enabled;
}
}

bool FRobotMotionRequest::UsesFixedWorkSlices()
{
    static const bool Requested=FParse::Param(FCommandLine::Get(),TEXT("FactoryDeterministicPlanning"))
        ||(FApp::IsUnattended()&&FParse::Param(FCommandLine::Get(),TEXT("nullrhi")));
    return Requested||!FApp::CanEverRender()||IsRunningCommandlet()||SynchronousMotionTest();
}

ARobotArm::ARobotArm()
{
	PrimaryActorTick.bCanEverTick = false;
    ChaosPhysics=CreateDefaultSubobject<URobotChaosPhysics>(TEXT("ChaosArticulation"));
	ArmRoot = CreateDefaultSubobject<USceneComponent>(TEXT("RobotBase"));
	SetRootComponent(ArmRoot);
	ArmRoot->SetMobility(EComponentMobility::Movable);
	for (int32 i=0;i<6;++i)
	{
		auto* Node = CreateDefaultSubobject<USceneComponent>(FName(*FString::Printf(TEXT("JointA%d"),i+1)));
		Node->SetupAttachment(i ? JointNodes[i-1].Get() : ArmRoot.Get());
		Node->SetMobility(EComponentMobility::Movable);
		JointNodes.Add(Node);
	}
    WristCamera=CreateDefaultSubobject<UFactoryWristCamera>(TEXT("WristDepthCamera"));
    WristCamera->SetupAttachment(JointNodes.Last());
    WristCamera->LensInWristCm=FVector(0,8,6);
    WristCamera->SetRelativeLocation(WristCamera->LensInWristCm);
	for (int32 i=0;i<24;++i)
	{
		auto* Mesh = CreateDefaultSubobject<UStaticMeshComponent>(FName(*FString::Printf(TEXT("RobotVisual%02d"),i)));
		Mesh->SetupAttachment(ArmRoot);
		Mesh->SetMobility(EComponentMobility::Movable);
		Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Mesh->SetGenerateOverlapEvents(false);
		Mesh->SetVisibility(false);
		Visuals.Add(Mesh);
		auto* Box = CreateDefaultSubobject<UBoxComponent>(FName(*FString::Printf(TEXT("DropCollision%02d"),i)));
		Box->SetupAttachment(Mesh);
		Box->SetMobility(EComponentMobility::Movable);
		Box->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Box->SetCollisionResponseToAllChannels(ECR_Ignore);
		Box->SetCollisionResponseToChannel(ECC_PhysicsBody,ECR_Block);
		DropCollisionBoxes.Add(Box);
	}
}

void ARobotArm::OnConstruction(const FTransform& Transform) { Super::OnConstruction(Transform); InitializeArm(); }
void ARobotArm::BeginPlay() { Super::BeginPlay(); if (!bInitialized) InitializeArm(); }

bool ARobotArm::InitializeArm()
{
	if(ChaosPhysics)ChaosPhysics->Clear();
    bInitialized = false;
    PendingMotion.Reset();ActiveTrajectory=FRobotMotionTrajectory();
    MotionPath.Reset();MotionDurations.Reset();MotionIndex=0;MotionScene=FRobotMotionScene();SceneAge=0;
    MotionPart.Reset(); bMotionHolding=false; bWheelTool=false; bMotionBlocked=false; PreferredIKSeedDegrees.Reset();
	Definitions.Reset(); Angles.Reset(); Targets.Reset(); Controllers.Reset();
	if (Joints.Num()!=6 || InitialAnglesDegrees.Num()!=6 || MeshBindings.Num()>Visuals.Num()
		|| !GetActorTransform().IsValid() || !GetActorScale3D().Equals(FVector::OneVector,1.e-6))
	{ LastStatus=TEXT("Six calibrated joints, six initial angles, and unit actor scale required."); return false; }
    const auto PreviousSetup=Joints;
    if(!RobotCommercialProfile::Apply(*this,LastStatus))return false;
    bool InitializationCommitted=false;
    ON_SCOPE_EXIT{if(!InitializationCommitted)Joints=PreviousSetup;};
    bool ReferenceEnvelopeChanged=false;
    for(int I=0;I<6;++I)ReferenceEnvelopeChanged|=PreviousSetup[I].MinimumDegrees!=Joints[I].MinimumDegrees||PreviousSetup[I].MaximumDegrees!=Joints[I].MaximumDegrees;
    bool NeedsInitialSolve=false;
	for (int32 i=0;i<6;++i)
	{
		const auto& J=Joints[i];
		FRobotJointDefinition D;
		D.HomeLocal=J.HomeLocalCm; D.AxisLocal=J.AxisLocal;
		D.MinRadians=FMath::DegreesToRadians(J.MinimumDegrees); D.MaxRadians=FMath::DegreesToRadians(J.MaximumDegrees);
		D.MaxVelocityRadians=FMath::DegreesToRadians(J.MaxVelocityDegrees);
		D.MaxAccelerationRadians=FMath::DegreesToRadians(J.MaxAccelerationDegrees);
		const double Q=FMath::DegreesToRadians(InitialAnglesDegrees[i]);
		if (!D.HomeLocal.IsValid() || !D.HomeLocal.GetScale3D().Equals(FVector::OneVector,1.e-6)
			|| D.AxisLocal.ContainsNaN() || D.AxisLocal.IsNearlyZero() || !FMath::IsFinite(Q)
			|| D.MinRadians>=D.MaxRadians
			|| D.MaxVelocityRadians<=0 || D.MaxAccelerationRadians<=0)
		{ LastStatus=TEXT("Invalid joint calibration or initial angle."); return false; }
        NeedsInitialSolve|=Q<D.MinRadians-1.e-8||Q>D.MaxRadians+1.e-8;
        if((Q<D.MinRadians-1.e-8||Q>D.MaxRadians+1.e-8)&&!ReferenceEnvelopeChanged)
        {LastStatus=TEXT("초기 관절 각도가 설정 범위 밖입니다.");return false;}
		D.AxisLocal.Normalize(); Definitions.Add(D); Angles.Add(Q); Targets.Add(Q);
		FRobotJointState Controller; Controller.AngleRadians=Q; Controllers.Add(Controller);
	}
	FTransform Test;
	if (!FRobotKinematics::ForwardKinematics(Definitions,Angles,ToolInLastJointCm,Test))
	{ LastStatus=TEXT("Invalid TCP calibration."); return false; }
    if(NeedsInitialSolve)
    {
        // Reset/configuration only: preserve the requested TCP if a previously
        // saved demo branch lies outside the selected reference envelope.
        FRobotIKSettings Settings;Settings.MaxRestarts=8;Settings.PositionToleranceCm=.01;Settings.OrientationToleranceRadians=.0002;
        auto Sol=FRobotKinematics::SolveInverseKinematics(Definitions,ToolInLastJointCm,Test,Angles,Settings);
        if(!Sol.IsSuccess())
        {
            LastStatus=TEXT("초기 자세가 참조 관절 범위 밖이며 동일 TCP의 IK 해를 찾지 못했습니다.");
            UE_LOG(LogTemp,Warning,TEXT("MOTION_INITIAL_REJECT %s q=%s residual=%.3fcm"),*GetName(),*FString::JoinBy(InitialAnglesDegrees,TEXT(","),[](double Q){return FString::Printf(TEXT("%.2f"),Q);}),Sol.PositionErrorCm);
            return false;
        }
        Angles=Targets=Sol.JointRadians;
        for(int I=0;I<6;++I){InitialAnglesDegrees[I]=FMath::RadiansToDegrees(Angles[I]);Controllers[I].AngleRadians=Angles[I];}
    }
    // A saved demo home can fit A5 while leaving no room for the next pickup.
    // At RESET only, prefer an equivalent wrist configuration with more A5
    // travel. Never assume an imported wrist convention: FK must prove that
    // both position and orientation are unchanged before accepting a branch.
    if(CalibrationSource.StartsWith(TEXT("robot_calibration.json:"))
        &&FMath::Min(Angles[4]-Definitions[4].MinRadians,Definitions[4].MaxRadians-Angles[4])<FMath::DegreesToRadians(15.))
    {
        auto Best=Angles;double BestCost=TNumericLimits<double>::Max();
        for(double A:{-UE_DOUBLE_PI,UE_DOUBLE_PI})for(double B:{-UE_DOUBLE_PI,UE_DOUBLE_PI})
        {
            auto Candidate=Angles;Candidate[3]+=A;Candidate[4]=UE_DOUBLE_PI-Candidate[4];Candidate[5]+=B;
            bool Valid=true;for(int I=0;I<6;++I)Valid&=Candidate[I]>=Definitions[I].MinRadians&&Candidate[I]<=Definitions[I].MaxRadians;
            const double Margin=FMath::Min(Candidate[4]-Definitions[4].MinRadians,Definitions[4].MaxRadians-Candidate[4]);
            FTransform Pose;
            if(!Valid||Margin<FMath::DegreesToRadians(30.)||!FRobotKinematics::ForwardKinematics(Definitions,Candidate,ToolInLastJointCm,Pose)
                ||!Pose.GetLocation().Equals(Test.GetLocation(),.001)||Pose.GetRotation().AngularDistance(Test.GetRotation())>.00001)continue;
            const double Cost=FMath::Abs(Candidate[3])+FMath::Abs(Candidate[5]);
            if(Cost<BestCost){Best=Candidate;BestCost=Cost;}
        }
        if(BestCost<TNumericLimits<double>::Max())
        {
            Angles=Targets=Best;
            for(int I=0;I<6;++I){InitialAnglesDegrees[I]=FMath::RadiansToDegrees(Angles[I]);Controllers[I].AngleRadians=Angles[I];}
        }
    }
	for (int32 i=0;i<Visuals.Num();++i)
	{
		const bool Active=MeshBindings.IsValidIndex(i) && MeshBindings[i].Mesh;
		Visuals[i]->SetVisibility(Active);
		if (!Active) continue;
		const auto& B=MeshBindings[i];
		if (B.JointIndex < -1 || B.JointIndex>5 || !B.RelativePoseCm.IsValid())
		{ LastStatus=TEXT("Invalid mesh-to-joint binding."); return false; }
		Visuals[i]->AttachToComponent(B.JointIndex<0 ? ArmRoot.Get() : JointNodes[B.JointIndex].Get(),FAttachmentTransformRules::KeepRelativeTransform);
		Visuals[i]->SetStaticMesh(B.Mesh); Visuals[i]->SetRelativeTransform(B.RelativePoseCm);
		const FBox Bounds=B.Mesh->GetBoundingBox();
		DropCollisionBoxes[i]->SetBoxExtent(Bounds.GetExtent()*0.85);
		DropCollisionBoxes[i]->SetRelativeLocation(Bounds.GetCenter());
	}
	SegmentDuration=0; SegmentElapsed=0; bInitialized=true; InitializationCommitted=true; UpdateVisuals();
	LastStatus=TEXT("Calibrated. PID velocity servo with simplified motor response."); return true;
}

void ARobotArm::SetDroppedWheelCollision(bool bEnabled)
{
	for(int32 I=0;I<DropCollisionBoxes.Num();++I)
		DropCollisionBoxes[I]->SetCollisionEnabled(bEnabled && MeshBindings.IsValidIndex(I) && MeshBindings[I].Mesh
			? ECollisionEnabled::QueryOnly : ECollisionEnabled::NoCollision);
}

bool ARobotArm::SetInitialAngles(const TArray<double>& Values)
{ InitialAnglesDegrees=Values; return InitializeArm(); }

bool ARobotArm::PrepareChaos(){return bInitialized&&ChaosPhysics&&ChaosPhysics->Build(this,JointNodes);}
void ARobotArm::ReleaseChaos(){if(ChaosPhysics)ChaosPhysics->Clear();}

FTransform ARobotArm::GetTCPWorld() const
{
    if(ChaosPhysics&&ChaosPhysics->Active())return ChaosPhysics->TCPWorld();
	FTransform Local;
	return bInitialized && FRobotKinematics::ForwardKinematics(Definitions,Angles,ToolInLastJointCm,Local)
		? Local*GetActorTransform() : GetActorTransform();
}

void ARobotArm::SetMotionPart(USceneComponent* Part,bool Held,bool WheelTool)
{
    MotionPart=Part;bMotionHolding=Held;bWheelTool=WheelTool;
}
#include "RobotMotionPlanning.inl"

bool ARobotArm::CommandJointDegrees(const TArray<double>& AnglesDegrees)
{
	if (!bInitialized || AnglesDegrees.Num() != Definitions.Num())
	{ LastStatus = TEXT("Invalid joint-space target."); return false; }
	TArray<double> NewTargets;
	for (int32 Index = 0; Index < AnglesDegrees.Num(); ++Index)
	{
		const double Value = FMath::DegreesToRadians(AnglesDegrees[Index]);
		if (!FMath::IsFinite(Value) || Value < Definitions[Index].MinRadians || Value > Definitions[Index].MaxRadians)
		{ LastStatus = TEXT("Joint-space target exceeds calibrated range."); return false; }
		NewTargets.Add(Value);
	}
    return PlanJointMove(NewTargets);
}

FTransform ARobotArm::GetTargetTCPWorld() const
{
	if(PendingMotion)return PendingMotion->Goal;
	FTransform Local;
	return bInitialized && FRobotKinematics::ForwardKinematics(Definitions, MotionPath.IsEmpty()?Targets:MotionPath.Last(), ToolInLastJointCm, Local)
		? Local * GetActorTransform() : GetActorTransform();
}

bool ARobotArm::StepControl(double Dt)
{FRobotControlFeedback Feedback;return StepControlWithFeedback(Dt,Feedback);}

bool ARobotArm::StepControlWithFeedback(double Dt,FRobotControlFeedback& Feedback)
{
    Feedback={};
	if (!bInitialized || !FMath::IsFinite(Dt) || Dt<=0 || Dt>0.1
		|| !FMath::IsFinite(Kp) || !FMath::IsFinite(Ki) || !FMath::IsFinite(Kd) || Kp<0 || Ki<0 || Kd<0
		|| !FMath::IsFinite(MotorResponseSeconds) || MotorResponseSeconds<=0) return false;
    if(ChaosPhysics&&ChaosPhysics->Active())
    {TArray<double> V;ChaosPhysics->ReadState(Angles,V);MeasuredJointSpeedDegPerSec=0.;
        for(int I=0;I<6;++I){Controllers[I].AngleRadians=Angles[I];Controllers[I].VelocityRadians=V[I];
            MeasuredJointSpeedDegPerSec=FMath::Max(MeasuredJointSpeedDegPerSec,FMath::RadiansToDegrees(FMath::Abs(V[I])));}
        PeakMeasuredJointSpeedDegPerSec=FMath::Max(PeakMeasuredJointSpeedDegPerSec,MeasuredJointSpeedDegPerSec);
        AppliedJointTorqueNm=ChaosPhysics->TorqueNm;}
    if(bMotionBlocked)return false;
    SceneAge+=Dt;
    if(SceneAge>=.1){MotionScene.Capture(*this,MotionPart.Get(),bMotionHolding);if(bWheelTool)MotionScene.AddJawEnvelope(*this,!bMotionHolding);SceneAge=0;}
    // Capture already took every world transform this tick.
    const bool SceneChanged=SceneAge==0. || MotionScene.RefreshTransforms();
    SinceGeometry+=Dt;
    // Cold CAD acceleration structures are built off-thread before planning.
    // Hold the current pose until ready, rather than counting asset preparation
    // against the IK budget or accepting unchecked geometry. Headless tests wait.
    if(!MotionScene.PrepareGeometry(FRobotMotionRequest::UsesFixedWorkSlices()))
    {LastStatus=TEXT("충돌 형상 준비 중 · 로봇 대기");return true;}
    if(PendingMotion&&!AdvanceMotionPlanning())return false;
    const auto PreviousAngles=Angles;const auto PreviousControllers=Controllers;
    TArray<double> Reference=Targets,Feed;Feed.Init(0,Targets.Num());
    bool HoldForTracking=false;
    if(ChaosPhysics && ChaosPhysics->Active() && ActiveTrajectory.bLinear)
    {
        const FTransform Actual=GetTCPWorld();
        if(!Actual.IsValid()){Halt();bMotionBlocked=true;LastStatus=TEXT("TCP 실측 자세 무효");return false;}
        // A vacuum pad peeling off an already retained door can relax on
        // its spring. Budget translation AND rotation of the outermost cup
        // inside the existing 5 mm pad window. This never authorizes a
        // loaded approach, a wheel motion or the long open-ended retreat.
        bool OnLine=ActiveTrajectory.InCorridor(Actual);
        const FVector Stroke=ActiveTrajectory.GoalTCP.GetLocation()-ActiveTrajectory.StartTCP.GetLocation();
        if(!OnLine && ActiveTrajectory.bMeasuredRetreat && !ActiveTrajectory.bOpenWithdrawalEnd &&
            !bWheelTool && !bMotionHolding && MotionPart.IsValid() && Stroke.SizeSquared()<=3.*3. && !Stroke.IsNearlyZero())
        {
            const FVector Delta=Actual.GetLocation()-ActiveTrajectory.StartTCP.GetLocation();
            const double Fraction=Delta.Dot(Stroke)/Stroke.SizeSquared();
            const double Across=(Delta-Stroke*Fraction).Size();
            const double Turn=Actual.GetRotation().AngularDistance(ActiveTrajectory.GoalTCP.GetRotation());
            const double Radius=FMath::Sqrt(2.)*DoorGripperGeometry::PadOffsetCm+DoorGripperGeometry::PadRadiusCm;
            OnLine=Fraction>=0. && Fraction<=1. && Turn<=FMath::DegreesToRadians(.5) &&
                Across+2.*Radius*FMath::Sin(.5*Turn)<=.5;
        }
        if(!OnLine)
        {
            const FVector Nearest=FMath::ClosestPointOnSegment(Actual.GetLocation(),ActiveTrajectory.StartTCP.GetLocation(),ActiveTrajectory.GoalTCP.GetLocation());
            const double ErrorMm=10.*FVector::Distance(Actual.GetLocation(),Nearest);
            const double AngleDeg=FMath::RadiansToDegrees(Actual.GetRotation().AngularDistance(ActiveTrajectory.GoalTCP.GetRotation()));
            // Keep the reference still on a small tracking excursion. Gross
            // error stops on the first sample; persistent error enters recovery.
            TrackingDeviationSeconds=TrackingDeviationSeconds<0.?0.:TrackingDeviationSeconds+Dt;
            if(ErrorMm>5. || AngleDeg>2. || TrackingDeviationSeconds>=.15)
            {
                Feedback.bTrackingDeviation=true;Feedback.LateralErrorMm=ErrorMm;Feedback.AngleErrorDegrees=AngleDeg;
                const FString Detail=FString::Printf(TEXT("실제 TCP 직선 이동 이탈 · %.2f mm / %.3f도 · 연속 %.3f초"),ErrorMm,AngleDeg,TrackingDeviationSeconds);
                UE_LOG(LogTemp,Warning,TEXT("MOTION_PHYSICS_STOP %s elapsed=%.4f duration=%.4f actual=%s start=%s goal=%s %s"),*GetName(),SegmentElapsed,SegmentDuration,*Actual.ToString(),*ActiveTrajectory.StartTCP.ToString(),*ActiveTrajectory.GoalTCP.ToString(),*Detail);
                Halt();bMotionBlocked=true;LastStatus=Detail;return false;
            }
            HoldForTracking=true;
        }
        else TrackingDeviationSeconds=-1.;
    }
    double CommandStep=HoldForTracking?0.:Dt;
    if(ActiveTrajectory.Samples.Num()>1)
    {
        ActiveTrajectory.Reference(SegmentElapsed+CommandStep,Reference,Feed);
        if(HoldForTracking)Feed.Init(0.,Reference.Num());
        if(ChaosPhysics && ChaosPhysics->Active() && bMotionHolding && !bWheelTool && !HoldForTracking && SegmentElapsed<SegmentDuration)
        {
            // Limit the sampled advance of the OUTERMOST vacuum pad, including wrist
            // rotation. On a slow frame the solver still gets the full physics step.
            // Reserve half of the 2 cm grip separation limit for tracking dynamics.
            // A constant distance per render tick made the commanded
            // pad velocity jump as the opposite arm entered/exited planning.
            // Bound the physical rate as well, including wrist rotation.
            const double MaxPadStepCm=FMath::Min(1.,Dt*22.);
            const double Radius=FMath::Sqrt(2.)*DoorGripperGeometry::PadOffsetCm+DoorGripperGeometry::PadRadiusCm;
            TArray<double> Prior,Ignored;
            ActiveTrajectory.Reference(SegmentElapsed,Prior,Ignored);
            FTransform Start,End;
            if(!FRobotKinematics::ForwardKinematics(Definitions,Prior,ToolInLastJointCm,Start) ||
                !FRobotKinematics::ForwardKinematics(Definitions,Reference,ToolInLastJointCm,End))return false;
            auto PadAdvance=[&](){return FVector::Dist(Start.GetLocation(),End.GetLocation())+
                Radius*Start.GetRotation().AngularDistance(End.GetRotation());};
            if(PadAdvance()>MaxPadStepCm)
            {
                double Low=0.,High=Dt;
                for(int32 I=0;I<7;++I)
                {
                    const double Mid=(Low+High)*.5;
                    ActiveTrajectory.Reference(SegmentElapsed+Mid,Reference,Feed);
                    if(!FRobotKinematics::ForwardKinematics(Definitions,Reference,ToolInLastJointCm,End))return false;
                    if(PadAdvance()<=MaxPadStepCm)Low=Mid;else High=Mid;
                }
                CommandStep=Low;
                ActiveTrajectory.Reference(SegmentElapsed+CommandStep,Reference,Feed);
                for(double& Speed:Feed)Speed*=CommandStep/Dt;
            }
        }
    }
    SegmentElapsed+=CommandStep;

    CommandedJointSpeedDegPerSec=0.;
    for(const double Rate:Feed)CommandedJointSpeedDegPerSec=FMath::Max(CommandedJointSpeedDegPerSec,FMath::RadiansToDegrees(FMath::Abs(Rate)));
    PeakCommandedJointSpeedDegPerSec=FMath::Max(PeakCommandedJointSpeedDegPerSec,CommandedJointSpeedDegPerSec);
	if(ChaosPhysics&&ChaosPhysics->Active())
    {
        if(ActiveTrajectory.bMeasuredRetreat)
        {
            // The unloaded arm bends as its pad unloads. Correct measured
            // cross-track and attitude before sending the nominal joint target.
            const FTransform Actual=GetTCPWorld();
            const FVector Start=ActiveTrajectory.StartTCP.GetTranslation();
            const FVector Axis=(ActiveTrajectory.GoalTCP.GetTranslation()-Start).GetSafeNormal();
            const FVector Delta=Start-Actual.GetTranslation();
            const FVector Lateral=Delta-Axis*Delta.Dot(Axis);
            FTransform Nominal;
            if(!FRobotKinematics::ForwardKinematics(Definitions,Reference,ToolInLastJointCm,Nominal))return false;
            FTransform Trim=Nominal*GetActorTransform();
            Trim.AddToTranslation(.85*Lateral.GetClampedToMaxSize(.2));
            const FQuat Error=ActiveTrajectory.GoalTCP.GetRotation()*Actual.GetRotation().Inverse();
            Trim.SetRotation((FQuat::Slerp(FQuat::Identity,Error,.85)*Trim.GetRotation()).GetNormalized());
            FRobotIKSettings Settings;
            Settings.MaxRestarts=0;Settings.MaxIterations=12;
            Settings.PositionToleranceCm=.015;Settings.OrientationToleranceRadians=FMath::DegreesToRadians(.03);
            auto Sol=FRobotKinematics::SolveInverseKinematics(Definitions,ToolInLastJointCm,Trim.GetRelativeTransform(GetActorTransform()),Reference,Settings);
            if(Sol.IsSuccess())
            {
                bool Nearby=true;
                for(int32 J=0;J<Reference.Num();++J)
                {
                    FRobotMotionPlanner::ClosestEquivalent(Definitions[J],Reference[J],Sol.JointRadians[J]);
                    Nearby &= FMath::Abs(Reference[J]-Sol.JointRadians[J])<=FMath::DegreesToRadians(1.);
                }
                if(Nearby)Reference=MoveTemp(Sol.JointRadians);
            }
        }
        if((HoldForTracking || bFollowingTaughtRoute || ActiveTrajectory.bMeasuredRetreat || ActiveTrajectory.bAssemblyPath) && ActiveTrajectory.Samples.Num()>1 && !PendingMotion)
        {
            FString Contact;
            bool Reuse=bVerifiedTransit && !SceneChanged && SinceGeometry<1./30. &&
                CheckedCommand.Num()==6 && CheckedActual.Num()==6;
            for(int32 J=0;Reuse && J<6;++J)
                Reuse=FMath::Abs(Reference[J]-CheckedCommand[J])<=FMath::DegreesToRadians(.015) &&
                    FMath::Abs(Angles[J]-CheckedActual[J])<=FMath::DegreesToRadians(.015) &&
                    FMath::Abs(Angles[J]-Reference[J])<=FMath::DegreesToRadians(.20);
            if(Reuse)
            {
                const double Now=GetWorld()->GetTimeSeconds();
                for(const auto& Link:ChaosPhysics->Links)
                    if(!Link || (Link->LastContactTimeSeconds>=0. && Now-Link->LastContactTimeSeconds<.1)){Reuse=false;break;}
            }
            if(Reuse)++DuplicateChecksSkipped;
            else {CheckedCommand=Reference;CheckedActual=Angles;SinceGeometry=0.;}
            // Keep measured geometry every step, including on fast programs.
            // A controller hold can set the command to the exact measured pose.
            const bool Same=Reference==Angles;
            if(!Reuse && (!MotionScene.Clear(*this,Reference,Contact)||(!Same && (HoldForTracking||ActiveTrajectory.bMeasuredRetreat||ActiveTrajectory.bAssemblyPath)&&!MotionScene.Clear(*this,Angles,Contact))))
            {
                Halt();bMotionBlocked=true;LastStatus=TEXT("동작 중 경로 간섭 · ")+Contact;return false;
            }
        }
        ChaosPhysics->SetReference(Reference,Feed);
        CurrentAnglesDegrees.Reset();TargetAnglesDegrees.Reset();
        for(int I=0;I<6;++I){CurrentAnglesDegrees.Add(FMath::RadiansToDegrees(Angles[I]));TargetAnglesDegrees.Add(FMath::RadiansToDegrees(Targets[I]));}
        // Actual motion belongs to Chaos. Never roll back a physical pose when a planner rejects a goal.
        return true;
    }
    FRobotJointControllerSettings Settings; Settings.Kp=Kp; Settings.Ki=Ki; Settings.Kd=Kd; Settings.VelocityResponseSeconds=MotorResponseSeconds;
    TArray<FTransform> JointFrames;FTransform TCP;
    if(bTorqueDynamics&&!FRobotKinematics::ForwardKinematics(Definitions,Angles,ToolInLastJointCm,TCP,&JointFrames))return false;
    AppliedJointTorqueNm.SetNumZeroed(6);
    for (int32 i=0;i<6;++i)
    {
        const double Goal=Reference[i];
        if(bTorqueDynamics)
        {
            const auto Frame=JointFrames[i]*GetActorTransform();
            const FVector Axis=Frame.TransformVectorNoScale(Definitions[i].AxisLocal);
            double Load=FVector::DotProduct(Axis,FVector::CrossProduct((ForcePointWorldCm-Frame.GetLocation())/100,ToolReactionForceN)+ToolReactionTorqueNm);
            if(LinkMassKg.Num()!=6||LinkCOMCm.Num()!=6||JointInertiaKgM2.Num()!=6||JointDriveLimitNm.Num()!=6)return false;
            double Inertia=JointInertiaKgM2[i];
            for(int Link=i;Link<6;++Link)
            {
                if(!FMath::IsFinite(LinkMassKg[Link])||LinkMassKg[Link]<=0||LinkCOMCm[Link].ContainsNaN())return false;
                const FVector R=((JointFrames[Link]*GetActorTransform()).TransformPosition(LinkCOMCm[Link])-Frame.GetLocation())/100;
                Load+=FVector::DotProduct(Axis,FVector::CrossProduct(R,FVector(0,0,-9.81*LinkMassKg[Link])));
                Inertia+=LinkMassKg[Link]*FVector::CrossProduct(R,Axis).SizeSquared();
            }
            if(!FRobotTorquePlant::Step(Definitions[i],Goal,Feed[i],Inertia,
                JointDriveLimitNm[i]*TorqueLimitScale,Load,Dt,Controllers[i],AppliedJointTorqueNm[i]))return false;
        }
        else if (!FRobotJointController::Step(Definitions[i],Settings,Goal,Feed[i],Dt,Controllers[i])) return false;
		Angles[i]=Controllers[i].AngleRadians;
	}
    FString Collision;
    FTransform ActualTCP;FRobotKinematics::ForwardKinematics(Definitions,Angles,ToolInLastJointCm,ActualTCP);
    const bool InCorridor=ActiveTrajectory.InCorridor(ActualTCP*GetActorTransform());
    if(!InCorridor||!MotionScene.Clear(*this,Angles,Collision))
    {
        if(!InCorridor)Collision=TEXT("삽입 자세/직선 허용 오차 초과 · 강제 체결 차단");
        Angles=PreviousAngles;Controllers=PreviousControllers;Halt();bMotionBlocked=true;
        for(auto& C:Controllers)C.VelocityRadians=0;
        LastStatus=TEXT("운행 중 간섭 정지 · ")+Collision;
        UE_LOG(LogTemp,Warning,TEXT("MOTION_STOP %s %s"),*GetName(),*LastStatus);return false;
    }
    UpdateVisuals(); return true;
}

void ARobotArm::Halt()
{
    if(ChaosPhysics&&ChaosPhysics->Active()){TArray<double> V;ChaosPhysics->ReadState(Angles,V);TArray<double> Zero;Zero.Init(0,6);ChaosPhysics->SetReference(Angles,Zero);}
    PendingMotion.Reset();ActiveTrajectory=FRobotMotionTrajectory();
	MotionPath.Reset();
    Targets=Angles; SegmentStart=Angles; SegmentDuration=0; SegmentElapsed=0;
	for (auto& C:Controllers) { if(!bTorqueDynamics)C.VelocityRadians=0; C.IntegralErrorSeconds=0; }
	LastStatus=TEXT("Stopped: simulated drive hold. Reset required."); UpdateVisuals();
}

bool ARobotArm::IsAtJointTarget(double ToleranceDegrees) const
{
	return !IsMotionPlanning()&&!bMotionBlocked&&MotionIndex+1>=MotionPath.Num()&&SegmentSettled(ToleranceDegrees);
}

void ARobotArm::EndPlay(const EEndPlayReason::Type Reason)
{
    PendingMotion.Reset();ActiveTrajectory=FRobotMotionTrajectory();MotionScene=FRobotMotionScene();
    Super::EndPlay(Reason);
}

bool ARobotArm::SegmentSettled(double ToleranceDegrees) const
{
	if (!bInitialized || Angles.Num()!=Targets.Num() || SegmentElapsed<SegmentDuration) return false;
	for (int32 i=0;i<Angles.Num();++i)
		if (FMath::Abs(Angles[i]-Targets[i])>FMath::DegreesToRadians(ToleranceDegrees)
			|| FMath::Abs(Controllers[i].VelocityRadians)>FMath::DegreesToRadians(0.2)) return false;
	return true;
}

void ARobotArm::UpdateVisuals()
{
    if(ChaosPhysics&&ChaosPhysics->Active())return;
	CurrentAnglesDegrees.Reset(); TargetAnglesDegrees.Reset();
	for (int32 i=0;i<Angles.Num();++i)
	{
		FTransform Relative=Definitions[i].HomeLocal;
		Relative.SetRotation((Relative.GetRotation()*FQuat(Definitions[i].AxisLocal,Angles[i])).GetNormalized());
		JointNodes[i]->SetRelativeTransform(Relative);
		CurrentAnglesDegrees.Add(FMath::RadiansToDegrees(Angles[i])); TargetAnglesDegrees.Add(FMath::RadiansToDegrees(MotionPath.IsEmpty()?Targets[i]:MotionPath.Last()[i]));
	}
}

bool ARobotArm::PreviewTCP(double Horizon,FTransform& Out) const
{
    if(PendingMotion || ActiveTrajectory.Samples.Num()<2 || SegmentDuration<=0.)return false;
    TArray<double> Q,V;
    ActiveTrajectory.Reference(FMath::Min(SegmentElapsed+Horizon,SegmentDuration),Q,V);
    if(!FRobotKinematics::ForwardKinematics(Definitions,Q,ToolInLastJointCm,Out))return false;
    Out=Out*GetActorTransform();return true;
}

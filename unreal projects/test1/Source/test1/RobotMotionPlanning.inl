// The pose-lattice search returns irregularly spaced joint knots.
// Reallocate time on the exact same chords, braking to zero at each corner.
// The old duration is retained unless the analytic velocity and acceleration
// bounds of the nested profile allow a shorter traversal.
static bool RetimeEmptyPickup(FRobotMotionTrajectory& Path,const TArray<FRobotJointDefinition>& Joints)
{
    const int32 Count=Path.Samples.Num()-1;
    if(Count<2 || Count>32 || Path.bLinear || Path.Duration<6. || Joints.Num()!=6)return false;
    TArray<int32,TInlineAllocator<32>> Intervals;
    int32 Total=0;
    for(int32 K=0;K<Count;++K)
    {
        const auto& A=Path.Samples[K];const auto& B=Path.Samples[K+1];
        if(A.Num()!=6 || B.Num()!=6)return false;
        double Seconds=.05;
        for(int32 J=0;J<6;++J)
        {
            const double V=Joints[J].MaxVelocityRadians,Acc=Joints[J].MaxAccelerationRadians;
            const double D=FMath::Abs(B[J]-A[J]);
            if(!(V>0.) || !(Acc>0.) || !FMath::IsFinite(D))return false;
            Seconds=FMath::Max3(Seconds,1.5*D/V,FMath::Sqrt(6.*D/Acc));
        }
        if(!FMath::IsFinite(Seconds) || Seconds>=Path.Duration)return false;
        const int32 N=FMath::Clamp(FMath::CeilToInt(Seconds*160.),12,640);
        Intervals.Add(N);Total+=N;
        if(Total>2048)return false;
    }
    constexpr double Peak=4./3.,RampAccel=16./3.;
    double Duration=.5;
    for(int32 K=0;K<Count;++K)
    {
        const double Scale=double(Total)/Intervals[K];
        // Smoothstep has maximum slope 1.5, maximum second derivative 6.
        // Chain rule includes the acceleration of the global ramp as well.
        for(int32 J=0;J<6;++J)
        {
            const double D=FMath::Abs(Path.Samples[K+1][J]-Path.Samples[K][J]);
            const double Speed=1.5*D*Scale*Peak;
            const double Accel=D*(6.*FMath::Square(Scale*Peak)+1.5*Scale*RampAccel);
            Duration=FMath::Max3(Duration,Speed/Joints[J].MaxVelocityRadians,
                FMath::Sqrt(Accel/Joints[J].MaxAccelerationRadians));
        }
    }
    Duration*=1.08;
    if(!FMath::IsFinite(Duration) || Duration>=Path.Duration*.96)return false;
    TArray<TArray<double>> Refined;
    Refined.Reserve(Total+1);Refined.Add(Path.Samples[0]);
    for(int32 K=0;K<Count;++K)
    {
        const auto& A=Path.Samples[K];const auto& B=Path.Samples[K+1];
        for(int32 Step=1;Step<Intervals[K];++Step)
        {
            const double T=double(Step)/Intervals[K],U=T*T*(3.-2.*T);
            auto& Q=Refined.Add_GetRef(A);
            for(int32 J=0;J<6;++J)Q[J]=FMath::Lerp(A[J],B[J],U);
        }
        Refined.Add(B);
    }
    UE_LOG(LogTemp,Display,TEXT("FAST_EMPTY_LATTICE edges=%d samples=%d from_s=%.3f to_s=%.3f"),
        Count,Refined.Num(),Path.Duration,Duration);
    Path.Samples=MoveTemp(Refined);Path.Duration=Duration;Path.bCruiseProfile=true;Path.bSmoothStroke=false;
    return true;
}

// Included once by RobotArm.cpp. Only immutable geometry and joint arrays
// cross the worker boundary. Live queries and commands stay on the game thread.
bool ARobotArm::QueueTCPMotion(const FTransform& World,bool bLinear)
{
    if(!bInitialized||!World.IsValid()||!World.GetScale3D().Equals(FVector::OneVector,1.e-6))
    {LastStatus=TEXT("유효하지 않은 TCP 이동 요청");return false;}
    FTransform From=GetTCPWorld();
    bFollowingTaughtRoute=false;bVerifiedTransit=false;CheckedCommand.Reset();CheckedActual.Reset();
    if(ChaosPhysics&&ChaosPhysics->Active())
    {
        TArray<double> Velocity;ChaosPhysics->ReadState(Angles,Velocity);
        FTransform KinematicStart;
        if(!FRobotKinematics::ForwardKinematics(Definitions,Angles,ToolInLastJointCm,KinematicStart))return false;
        // IK paths live on the calibrated joint manifold. Solver constraint error
        // is observed separately; it must not make the very first waypoint an
        // impossible six-DOF pose. No physical body or measured TCP is changed.
        From=KinematicStart*GetActorTransform();
    }
    if(bLinear&&FMath::RadiansToDegrees(From.GetRotation().AngularDistance(World.GetRotation()))>.5)
    {LastStatus=TEXT("직선 삽입 차단 · 장착 바깥에서 먼저 각도를 맞추세요.");return false;}
    PendingMotion=MakeShared<FRobotMotionRequest>();auto& R=*PendingMotion;
    R.RequestedWall=FPlatformTime::Seconds();
    R.Base=GetActorTransform();R.From=From;R.Goal=World;R.Start=Angles;R.bLinear=bLinear;
    // Preserve the TCP attitude/IK branch on transfers as well as short moves.
    // The wheelbase exceeds the old 220 cm cutoff: a joint chord could flip
    // the wrist even though the two rack poses had equal attitude.
    R.bPreferStraight=FMath::RadiansToDegrees(From.GetRotation().AngularDistance(World.GetRotation()))<5;
    R.Seeds.Add(Angles);
    if(PreferredIKSeedDegrees.Num()==6)
    {auto Seed=PreferredIKSeedDegrees;for(auto& Q:Seed)Q=FMath::DegreesToRadians(Q);R.Seeds.Add(Seed);}
    for(double Offset:{-PI/2,PI/2})
    {auto Seed=Angles;Seed[0]=FMath::Clamp(Seed[0]+Offset,Definitions[0].MinRadians,Definitions[0].MaxRadians);R.Seeds.Add(Seed);}
    if(bLinear)R.Phase=FRobotMotionRequest::EPhase::Build;
    MotionPath.Reset();MotionDurations.Reset();ActiveTrajectory=FRobotMotionTrajectory();
    SegmentStart=Angles;
    // Keep the previous motor position reference while the next path is being
    // planned. Replacing it with measured angles changes the loaded servo's
    // equilibrium and makes the TCP drift away from the captured path start.
    if(!(ChaosPhysics&&ChaosPhysics->Active()))Targets=Angles;
    SegmentDuration=SegmentElapsed=0;bMotionBlocked=false;
    PlannedWaypoints=0;PlannedMotionSeconds=0;LastIKIterations=0;
    MotionScene.Capture(*this,MotionPart.Get(),bMotionHolding);SceneAge=0;
    if(bWheelTool)MotionScene.AddJawEnvelope(*this,!bMotionHolding);
    UE_LOG(LogTemp,Verbose,TEXT("MOTION_REQUEST %s base=%s from=%s goal=%s angle=%.2f joints=%s"),*GetName(),*GetActorLocation().ToString(),*From.GetLocation().ToString(),*World.GetLocation().ToString(),FMath::RadiansToDegrees(From.GetRotation().AngularDistance(World.GetRotation())),*FString::JoinBy(Angles,TEXT(","),[](double Q){return FString::Printf(TEXT("%.2f"),FMath::RadiansToDegrees(Q));}));
    LastStatus=bLinear?TEXT("자세 유지 직선 경로 계산 중"):TEXT("현재 자세 기준 이동 경로 계산 중");
    return true; // Request accepted; IsAtJointTarget stays false until execution settles.
}
bool ARobotArm::CommandUnloadedRetreat(const FTransform& World,double PeakSpeedCmPerSecond,bool OpenEnd)
{
    if(!ChaosPhysics || !ChaosPhysics->Active())return CommandLinearTCPWorld(World,PeakSpeedCmPerSecond);
    const FTransform Actual=GetTCPWorld();
    if(Actual.GetRotation().AngularDistance(World.GetRotation())>FMath::DegreesToRadians(.5))
    {LastStatus=TEXT("빈 공구가 해제 시점의 자세에서 0.5도 이상 벗어났습니다.");return false;}
    TArray<double> MeasuredAngles,Velocity;
    ChaosPhysics->ReadState(MeasuredAngles,Velocity);
    FTransform Nominal;
    if(!FRobotKinematics::ForwardKinematics(Definitions,MeasuredAngles,ToolInLastJointCm,Nominal))return false;
    Nominal=Nominal*GetActorTransform();
    // Measure unloaded flange deflection at release. IK receives a translated
    // stroke on its joint manifold, and the watchdog observes the physical stroke.
    const FTransform SensorInFK=Actual.GetRelativeTransform(Nominal);
    if(SensorInFK.GetTranslation().Size()>1. || SensorInFK.GetRotation().AngularDistance(FQuat::Identity)>FMath::DegreesToRadians(2.))
    {LastStatus=TEXT("무부하 TCP 실측과 관절 모델의 편차가 보정 범위를 벗어났습니다.");return false;}
    if(!CommandLinearTCPWorld(SensorInFK.Inverse()*World,PeakSpeedCmPerSecond))return false;
    PendingMotion->bOpenWithdrawalEnd=OpenEnd;
    PendingMotion->MeasuredFrom=Actual;
    PendingMotion->MeasuredGoal=World;
    return true;
}
bool ARobotArm::CommandTCPWorld(const FTransform& World){return QueueTCPMotion(World,false);}
bool ARobotArm::CommandLinearTCPWorld(const FTransform& World){return QueueTCPMotion(World,true);}
bool ARobotArm::CommandLinearTCPWorld(const FTransform& World,double PeakSpeedCmPerSecond)
{
    if(!FMath::IsFinite(PeakSpeedCmPerSecond)||PeakSpeedCmPerSecond<=0){LastStatus=TEXT("직선 이동 속도가 유효하지 않습니다.");return false;}
    if(!QueueTCPMotion(World,true))return false;
    PendingMotion->LinearPeakSpeedCmPerSecond=PeakSpeedCmPerSecond;return true;
}
bool ARobotArm::CommandAssemblyTrajectory(const FRobotMotionTrajectory& Leg,const FTransform& Goal,bool UnloadedRetreat,bool OpenEnd)
{
    if(Leg.Samples.Num()<2)return false;
    const double LinearPeak=Leg.bLinear?1.875*FVector::Distance(Leg.StartTCP.GetLocation(),Leg.GoalTCP.GetLocation())/FMath::Max(.001,Leg.Duration):5.;
    if(!(UnloadedRetreat?CommandUnloadedRetreat(Goal,FMath::Max(.01,LinearPeak),OpenEnd):QueueTCPMotion(Goal,Leg.bLinear)))return false;
    auto& R=*PendingMotion;
    if(Leg.bLinear)R.LinearPeakSpeedCmPerSecond=FMath::Max(.01,LinearPeak);
    R.bAssemblyPath=true;R.bTriedTaughtRoute=true;R.AssemblyDuration=Leg.Duration;
    R.Trial=Leg;R.Trial.bAssemblyPath=true;
    if(!FactoryTaughtRoute::FitToMeasurement(R.Trial,R,Definitions,ToolInLastJointCm))
    {
        LastStatus=TEXT("실측과 생성 경로의 연결 자세 불일치");PendingMotion.Reset();return false;
    }
    R.Phase=FRobotMotionRequest::EPhase::Check;
    return true;
}
bool ARobotArm::TryKnownMotion(const FRobotMotionTrajectory& Motion,const FTransform& Goal,bool Rehearsed,bool ExactJointGoal)
{
    if(Motion.bLinear || Motion.Samples.Num()<2 || !Motion.GoalTCP.Equals(Goal,.02) || !FMath::IsFinite(Motion.Duration) || Motion.Duration<=0.)return false;
    TArray<double> Actual=Angles,V;
    if(ChaosPhysics && ChaosPhysics->Active())ChaosPhysics->ReadState(Actual,V);
    if(Actual.Num()!=6 || Motion.Samples[0].Num()!=6)return false;
    for(int32 J=0;J<6;++J)
        if(FMath::Abs(Motion.Samples[0][J]-Actual[J])>FMath::DegreesToRadians(Rehearsed?.25:3.))return false;
    if(!QueueTCPMotion(Goal,false))return false;
    auto& R=*PendingMotion;
    R.bAssemblyPath=true;R.bTriedTaughtRoute=true;R.bVerifiedReplay=Rehearsed;
    if(ExactJointGoal){R.bJointOnly=true;R.bPreferStraight=false;R.Goals={Motion.Samples.Last()};}
    R.AssemblyDuration=Motion.Duration;R.Trial=Motion;R.Trial.bAssemblyPath=true;
    R.Trial.Samples[0]=R.Start;R.Trial.StartTCP=R.From;R.Phase=FRobotMotionRequest::EPhase::Check;
    return true;
}

void ARobotArm::MonitorFastTransit(const FFactoryTransportLoad& Load)
{
    if(PendingMotion && ChaosPhysics && ChaosPhysics->Active())
    {
        PendingMotion->bMonitorFastTransit=true;
        PendingMotion->TransitLoad=Load;
    }
}

bool ARobotArm::AtFactoryHome() const
{
    if(!IsAtJointTarget(.5) || InitialAnglesDegrees.Num()!=6 || !ChaosPhysics || !ChaosPhysics->Active())return false;
    TArray<double> Q,V;
    ChaosPhysics->ReadState(Q,V);
    if(Q.Num()!=6 || V.Num()!=6)return false;
    for(int32 I=0;I<6;++I)
        if(FMath::Abs(FMath::RadiansToDegrees(Q[I])-InitialAnglesDegrees[I])>.5 || FMath::Abs(FMath::RadiansToDegrees(V[I]))>.3)return false;
    return true;
}

bool ARobotArm::PlanJointMove(const TArray<double>& Goal)
{
    FTransform TCP;
    if(!FRobotKinematics::ForwardKinematics(Definitions,Goal,ToolInLastJointCm,TCP)||!QueueTCPMotion(TCP*GetActorTransform(),false))return false;
    auto& R=*PendingMotion;R.bJointOnly=true;R.bPreferStraight=false;R.Goals={Goal};R.Phase=FRobotMotionRequest::EPhase::Build;
    return true;
}

bool ARobotArm::AdvanceMotionPlanning()
{
    if(!PendingMotion)return true;
    // Share a bounded search budget between all arms. A low frame rate
    // should not turn a few milliseconds of geometry work into seconds of waits.
    // Commandlet/manual pre-BeginPlay tests have no rendering frame to yield to.
    static uint64 BudgetFrame=MAX_uint64;static double FrameUsed=0;
    const bool LimitFrame=!FRobotMotionRequest::UsesFixedWorkSlices()&&GetWorld()&&GetWorld()->HasBegunPlay();
    if(LimitFrame&&BudgetFrame!=GFrameCounter){BudgetFrame=GFrameCounter;FrameUsed=0;}
    // Looking up an existing program is not online search. A different arm's
    // unfinished search must not starve this one-shot admission check.
    // A candidate that is already built has finite edges and a finite
    // preview. Drain more than one or two CAD samples per rendered frame
    // on the factory arms, without enlarging the budget for IK searches.
    const bool Validating=ChaosPhysics && ChaosPhysics->Active() &&
        (PendingMotion->Phase==FRobotMotionRequest::EPhase::Check ||
         PendingMotion->Phase==FRobotMotionRequest::EPhase::Preview);
    const bool EmptyApproach=Validating && !bWheelTool && !bMotionHolding && bGuardApproach;
    const double FrameBudget=EmptyApproach?FMath::Clamp(.52*FApp::GetDeltaTime(),.014,.028):
        Validating?FMath::Clamp(.36*FApp::GetDeltaTime(),.007,.018):
        FMath::Clamp(.20*FApp::GetDeltaTime(),.004,.012);
    if(LimitFrame && FrameUsed>=FrameBudget && !PendingMotion->bMonitorFastTransit)return true;
    const double Begin=FPlatformTime::Seconds();
    const double BudgetEnd=Begin+(LimitFrame?FMath::Min((Validating?.50:.45)*FrameBudget,FMath::Max(0.,FrameBudget-FrameUsed)):.0015);
    ON_SCOPE_EXIT{if(LimitFrame)FrameUsed+=FPlatformTime::Seconds()-Begin;};
    auto& R=*PendingMotion;
    auto Install=[&]()
    {
        bVerifiedTransit=R.bVerifiedReplay;
        if(R.bRecheckingTaughtRoute)
        {
            bFollowingTaughtRoute=true;
            ++TaughtRouteHits;
        }
        ActiveTrajectory=MoveTemp(R.Trial);
        ActiveTrajectory.bOpenWithdrawalEnd=R.bOpenWithdrawalEnd;
        TrackingDeviationSeconds=-1.;
        if(R.MeasuredGoal.IsSet())
        {
            ActiveTrajectory.bMeasuredRetreat=true;
            ActiveTrajectory.StartTCP=R.MeasuredFrom.GetValue();
            ActiveTrajectory.GoalTCP=R.MeasuredGoal.GetValue();
        }
        ActiveTrajectory.Duration/=FMath::Clamp(FactorySpeedFraction,.1,1.);
        MotionPath=ActiveTrajectory.Samples;
        Targets=MotionPath.Last();SegmentStart=Angles;SegmentElapsed=0;SegmentDuration=ActiveTrajectory.Duration;
        PlannedMotionSeconds=SegmentDuration;PlannedWaypoints=MotionPath.Num()-1;MotionIndex=MotionPath.Num()-1;
        if(!bTorqueDynamics)for(auto& Controller:Controllers)Controller.IntegralErrorSeconds=0;
        bMotionBlocked=false;
    };
    auto AdmitFastTransit=[&](const FString& Program,bool Shipped)
    {
        if(!R.bMonitorFastTransit)return false;
        R.bMonitorFastTransit=false;
        if(R.Trial.bLinear!=R.bLinear || R.Trial.Samples.Num()<2 || !R.Base.Equals(GetActorTransform(),1.e-6))return false;
        TArray<double> Actual,Velocity;
        ChaosPhysics->ReadState(Actual,Velocity);
        if(Actual.Num()!=6 || R.Trial.Samples[0].Num()!=6)return false;
        for(int32 I=0;I<6;++I)
            if(FMath::Abs(Actual[I]-R.Trial.Samples[0][I])>FMath::DegreesToRadians(.5))return false;

        FRobotMotionTrajectory Candidate=R.Trial;
        Candidate.Samples[0]=Actual;
        if(R.bLinear)
        {
            // Refit changed measured starts. Check the complete tool line at the
            // planner's original angular resolution without repeating the CAD/PID rehearsal.
            int32 Remaining=4096;TArray<double> Q;Q.SetNumUninitialized(6);
            for(int32 E=0;E+1<Candidate.Samples.Num();++E)
            {
                const auto& A=Candidate.Samples[E];const auto& B=Candidate.Samples[E+1];
                if(A.Num()!=6 || B.Num()!=6)return false;
                double Travel=0.;for(int32 J=0;J<6;++J)Travel+=FMath::Abs(B[J]-A[J]);
                const int32 Steps=FMath::Max(1,FMath::CeilToInt(Travel/FMath::DegreesToRadians(.25)));
                if(Steps+1>Remaining)return false;
                Remaining-=Steps+1;
                for(int32 K=0;K<=Steps;++K)
                {
                    for(int32 J=0;J<6;++J)Q[J]=FMath::Lerp(A[J],B[J],double(K)/Steps);
                    FTransform TCP;
                    if(!FRobotKinematics::ForwardKinematics(Definitions,Q,ToolInLastJointCm,TCP) ||
                       !Candidate.InCorridor(TCP*R.Base,.05,.5))return false;
                }
            }
        }
        Candidate.SetDuration(Definitions,R.bLinear?R.LinearPeakSpeedCmPerSecond:10.);
        const double Recorded=FMath::Max(R.Trial.Duration,R.AssemblyDuration);
        // Old .route files contain the teaching speed as well as the geometry.
        // A freshly checked linear stroke follows the CURRENT sensor-rate and
        // joint limits. Preserve the minimum duration set by an online planner.
        const double NominalDuration=FMath::Max(Candidate.Duration,Recorded);
        if(!R.bLinear || !Shipped)Candidate.Duration=NominalDuration;
        double GripUse=-1.;
        const bool OpenTravel=!R.bLinear && !bGuardApproach &&
            FVector::DistSquared(R.From.GetLocation(),R.Goal.GetLocation())>FMath::Square(50.);
        // Retime the same knots, never a shortcut through them. For a multi-
        // segment curve bound both the ramp and slope changes. A sharp corner
        // must also fit one 60 Hz servo update or the slower profile wins.
        if(OpenTravel && Candidate.Samples.Num()==2)Candidate.SetCruiseDuration(Definitions);
        else if(OpenTravel && Candidate.Samples.Num()>2)
        {
            constexpr double Rate=4./3., RampAccel=16./3.;
            const int32 N=Candidate.Samples.Num()-1;
            double Seconds=.25;
            for(int32 K=0;K<N;++K)
            {
                const auto& A=Candidate.Samples[K];const auto& B=Candidate.Samples[K+1];
                if(A.Num()!=6 || B.Num()!=6)return false;
                for(int32 J=0;J<6;++J)
                {
                    const double V=Definitions[J].MaxVelocityRadians,Acc=Definitions[J].MaxAccelerationRadians;
                    if(!(V>0. && Acc>0.))return false;
                    const double Slope=FMath::Abs(B[J]-A[J])*N;
                    Seconds=FMath::Max3(Seconds,Rate*Slope/V,FMath::Sqrt(RampAccel*Slope/Acc));
                    if(K>0)
                    {
                        const double Jump=FMath::Abs(B[J]-2.*A[J]+Candidate.Samples[K-1][J])*N;
                        const double Delta=60.*Rate*Jump;
                        Seconds=FMath::Max(Seconds,(Delta+FMath::Sqrt(Delta*Delta+4.*Acc*RampAccel*Slope))/(2.*Acc));
                    }
                }
            }
            if(FMath::IsFinite(Seconds) && Seconds<Candidate.Duration)
            {Candidate.Duration=Seconds;Candidate.bCruiseProfile=true;}
        }
        if(bWheelTool && bGuardApproach && !bMotionHolding && !R.bLinear &&
            !Shipped && R.bAssemblyPath && R.TransitLoad.MassKg==0. &&
            FVector::Distance(R.From.GetLocation(),R.Goal.GetLocation())>50.)
            RetimeEmptyPickup(Candidate,Definitions);
        if(Candidate.Duration<NominalDuration && R.TransitLoad.MassKg!=0.)
        {
            GripUse=Candidate.CruiseGripUse(Definitions,ToolInLastJointCm,R.Base,R.TransitLoad,FactorySpeedFraction);
            if(!FMath::IsFinite(GripUse) || GripUse>1.){Candidate.bCruiseProfile=false;Candidate.Duration=NominalDuration;}
        }
        TArray<double> Ahead,Feed;
        Candidate.Reference(FMath::Min(.15,Candidate.Duration),Ahead,Feed);
        FString Blocker;
        if(!MotionScene.Clear(*this,Actual,Blocker) || !MotionScene.Clear(*this,Ahead,Blocker) ||
           !MotionScene.Clear(*this,Candidate.Samples.Last(),Blocker))
        {
            UE_LOG(LogTemp,Display,TEXT("FAST_TRANSIT_FALLBACK robot=%s route=%s obstacle=%s"),*GetName(),*Program,*Blocker);
            return false;
        }
        Candidate.bAssemblyPath=true; // Check measured links and the next command during motion.
        R.Trial=MoveTemp(Candidate);R.bVerifiedReplay=true;
        const bool CountShipped=Shipped && !R.bRecheckingTaughtRoute;
        const double RequestedWall=R.RequestedWall;
        Install();
        if(CountShipped){bFollowingTaughtRoute=true;++TaughtRouteHits;}
        UE_LOG(LogTemp,Display,TEXT("FAST_TRANSIT_READY robot=%s route=%s wait_wall_ms=%.2f duration_s=%.3f cruise=%d grip_use=%.3f"),
            *GetName(),*Program,1000.*(FPlatformTime::Seconds()-RequestedWall),SegmentDuration,ActiveTrajectory.bCruiseProfile,GripUse);
        LastStatus=TEXT("고속 이송 · 실측 경로 감시");PendingMotion.Reset();return true;
    };
    if(R.bTriedTaughtRoute && R.bAssemblyPath && R.Phase==FRobotMotionRequest::EPhase::Check &&
       AdmitFastTransit(TEXT("verified"),false))return true;
    if(!R.bTriedTaughtRoute)
    {
        R.bTriedTaughtRoute=true;
        TArray<double> ApproachPosture;
        const bool GuardedPickup=bGuardApproach && !R.bLinear && !R.bJointOnly;
        FString TaughtId=FactoryRouteId;
        bool Taught=FactoryTaughtRoute::Load(TaughtId,R,Definitions,ToolInLastJointCm,GuardedPickup?&ApproachPosture:nullptr);
        if(!Taught && GuardedPickup && !TaughtId.IsEmpty())
        {
            // The previous operation can release at the hub or finish at home.
            // Both programs must match the measured base, target, TCP and six joints.
            TaughtId+=TEXT("_from_home");
            Taught=FactoryTaughtRoute::Load(TaughtId,R,Definitions,ToolInLastJointCm,nullptr,true);
        }
        if(Taught && GuardedPickup)
        {
            const double RecordedDuration=R.Trial.Duration;
            R.Trial.Samples[0]=R.Start;
            R.Trial.SetDuration(Definitions);
            R.Trial.Duration=FMath::Max(RecordedDuration,R.Trial.Duration);
        }
        if(Taught)
        {
            if(R.bMonitorFastTransit)
            {
                if(AdmitFastTransit(TaughtId,true))return true;
                R.bRecheckingTaughtRoute=true;
            }
            if(R.bRecheckingTaughtRoute || bGuardApproach)
            {
                // The same 0.25 degree edge samples are already serviced by Check.
                // Rechecking them synchronously first stalled the entire frame.
                R.bPresetEdgesOnly=!R.bRecheckingTaughtRoute;
                R.bRecheckingTaughtRoute=true;
                if(!ApproachPosture.IsEmpty())R.Seeds.Insert(MoveTemp(ApproachPosture),0);
                R.bAssemblyPath=true;R.AssemblyDuration=R.Trial.Duration;
                R.Trial.bAssemblyPath=true;R.Phase=FRobotMotionRequest::EPhase::Check;
                return true;
            }
            Install();bFollowingTaughtRoute=true;++TaughtRouteHits;
            UE_LOG(LogTemp,Display,TEXT("FACTORY_TAUGHT_ROUTE %s"),*TaughtId);
            PendingMotion.Reset();LastStatus=TEXT("검증 경로 · PID 추종");return true;
        }
        R.bMonitorFastTransit=false;R.bRecheckingTaughtRoute=false;
        if(!ApproachPosture.IsEmpty())R.Seeds.Insert(MoveTemp(ApproachPosture),0);
        ++PlannedRouteCount;
    }
    auto Reject=[&](const FString& Detail)
    {
        LastStatus=(R.bLinear?TEXT("직선 삽입 차단 · 회전 우회 없음 · "):TEXT("이동 경로 차단 · "))+Detail;
        UE_LOG(LogTemp,Warning,TEXT("MOTION_REJECT %s phase=%d route=%d work=%u active_wall_s=%.3f %s"),
            *GetName(),int(R.Phase),R.Route,R.PlanningOperations,R.ElapsedPlanning+FPlatformTime::Seconds()-Begin,*LastStatus);
        PendingMotion.Reset();bMotionBlocked=true;return false;
    };
    if(!R.Base.Equals(GetActorTransform(),1.e-6))return Reject(TEXT("계산 중 로봇 기준 좌표 변경"));
    // Clock time paces the UI only. A scheduling delay cannot turn a valid
    // geometric path into an obstruction. Limit actual solver operations.
    uint32 SliceOperations=0;
    FRobotIKSettings IK;IK.MaxRestarts=0;IK.MaxIterations=100;IK.PositionToleranceCm=.005;IK.OrientationToleranceRadians=.0001;
    auto Normalize=[&](TArray<double>& Q,const TArray<double>& Near)
    {
        for(int J=0;J<Q.Num();++J)
        {
            FRobotMotionPlanner::ClosestEquivalent(Definitions[J],Near[J],Q[J]);
        }
    };
    auto NextCandidate=[&](){
        if(R.bRecheckingTaughtRoute || R.bVerifiedReplay || (R.bAssemblyPath && R.bJointOnly))
        {
            if(R.bRecheckingTaughtRoute)
            {
                UE_LOG(LogTemp,Display,TEXT("FACTORY_PRESET_REPLAN robot=%s route=%s reason=%s"),*GetName(),*FactoryRouteId,*R.Failure);
                if(bGuardApproach && WristCamera){WristCamera->AvoidanceState=R.Failure;++WristCamera->Detours;}
                ++PlannedRouteCount;
                R.bPresetEdgesOnly=false;
                R.bRecheckingTaughtRoute=false;
            }
            R.bVerifiedReplay=false;R.bAssemblyPath=false;R.bTriedTaughtRoute=true;
            R.AssemblyDuration=0.;R.Route=-1;R.SeedIndex=0;R.GoalIndex=0;
            if(!R.bJointOnly)R.Goals.Reset();
            R.Trial=FRobotMotionTrajectory();
            R.Phase=(R.bJointOnly || R.bLinear)?FRobotMotionRequest::EPhase::Build:FRobotMotionRequest::EPhase::Seeds;
            return;
        }
        UE_LOG(LogTemp,Verbose,TEXT("MOTION_CANDIDATE %s route=%d sample=%d/%d %s"),*GetName(),R.Route,R.Sample,R.Steps,*R.Failure);R.Trial=FRobotMotionTrajectory();R.Phase=FRobotMotionRequest::EPhase::Build;};
    auto StartPreview=[&]()
    {
        R.PreviewState=Controllers;R.PreviewTime=0;
        R.PreviewGeometryAngles.Reset();
        if(!bTorqueDynamics)for(auto& C:R.PreviewState)C.IntegralErrorSeconds=0;
        R.Trial.Duration=R.NominalDuration*FMath::Pow(1.5,R.Scale);
        R.Phase=FRobotMotionRequest::EPhase::Preview;
    };
    // A single frame-local snapshot for both joint-edge checks and 120 Hz
    // prediction. Never retain it across a frame, scene change or new job.
    constexpr int32 BatchWidth=10;
    using FSampleBatch=TArray<TArray<double>,TInlineAllocator<BatchWidth>>;
    const bool BatchDoor=LimitFrame && !bWheelTool && ChaosPhysics && ChaosPhysics->Active() &&
        FPlatformMisc::NumberOfCores()>=4 && !MotionScene.DepthObstacle.IsValid() &&
        MotionScene.IsGeometryReady();
    // Preserve the optical survey of the pickup. Guarded legs prohibit tool
    // contact even with the selected load. Workers own no scene objects.
    const bool CheckPickup=MotionScene.bGuardApproach;
    TSharedPtr<const FRobotMotionScene::FFrozenCheck,ESPMode::ThreadSafe> Frozen;
    auto CheckBatch=[&](const FSampleBatch& Qs)
    {
        const int32 Count=Qs.Num();
        if(!BatchDoor || Count<3)
        {
            for(const auto& Q:Qs)if(!MotionScene.Clear(*this,Q,R.Failure))return false;
            return true;
        }
        if(!Frozen)
        {
            MotionScene.FreezeForPlanning(*this);
            Frozen=MoveTemp(MotionScene.PlanningGeometry);
        }
        bool Passed[BatchWidth]={};
        if(Frozen)ParallelFor(Count,[&](int32 Index)
        {
            FString LocalIssue;
            const TOptional<bool> Verdict=(*Frozen)(Qs[Index],CheckPickup,!CheckPickup,LocalIssue);
            Passed[Index]=Verdict.IsSet() && Verdict.GetValue();
        },EParallelForFlags::Unbalanced);
        // Reconcile uncertain volumes and potential contacts in order on
        // the live scene. A blocked sample rejects the whole candidate.
        for(int32 Index=0;Index<Count;++Index)
            if(!Passed[Index] && !MotionScene.Clear(*this,Qs[Index],R.Failure))return false;
        return true;
    };
    // Each iteration performs one IK solve or a bounded group of samples.
    // A single geometry query can exceed the soft slice; no multi-second nested
    // search or complete 120 Hz simulation runs inside an EnterMove call.
    do
    {
        if(R.PlanningOperations>=FRobotMotionRequest::MaxRequestOperations)
            return Reject(TEXT("경로 탐색 작업 한도 도달 · 경로 검사 미완료. ")+R.Failure);
        ++R.PlanningOperations;
        ++SliceOperations;
        if(R.Phase==FRobotMotionRequest::EPhase::Seeds)
        {
            if(R.SeedIndex<R.Seeds.Num())
            {
                auto Sol=FRobotKinematics::SolveInverseKinematics(Definitions,ToolInLastJointCm,R.Goal.GetRelativeTransform(R.Base),R.Seeds[R.SeedIndex++],IK);
                LastIKIterations+=Sol.Iterations;
                if(Sol.IsSuccess())
                {
                    Normalize(Sol.JointRadians,R.Start);
                    const bool Duplicate=R.Goals.ContainsByPredicate([&](const auto& Q)
                    {for(int J=0;J<6;++J)if(FMath::Abs(Q[J]-Sol.JointRadians[J])>.001)return false;return true;});
                    if(!Duplicate)R.Goals.Add(MoveTemp(Sol.JointRadians));
                }
                continue;
            }
            // Rank by configured travel time, with a small cost for needless
            // base/wrist winding. Current-branch Cartesian travel gets first
            // refusal for nearby empty-gripper pickups with the same attitude.
            auto Cost=[&](const TArray<double>& Q)
            {return FRobotMotionPlanner::Duration(Definitions,R.Start,Q)+.15*(FMath::Abs(Q[0]-R.Start[0])+FMath::Abs(Q[5]-R.Start[5]));};
            R.Goals.Sort([&](const auto& A,const auto& B){return Cost(A)<Cost(B);});
            R.Phase=FRobotMotionRequest::EPhase::Build;
        }
        if(R.Phase==FRobotMotionRequest::EPhase::Build)
        {
            if(R.bAssemblyPath)return Reject(R.Failure);
            if(R.Trial.Samples.IsEmpty())
            {
                ++R.Route;R.Trial.StartTCP=R.From;R.Trial.GoalTCP=R.Goal;R.Trial.bLinear=R.bLinear;
                R.Trial.Samples.Add(R.Start);R.Stops={R.From};R.Stop=1;R.Sample=1;R.Steps=0;
                int Direct=INDEX_NONE,Detour=INDEX_NONE;
                if(R.bLinear)
                {if(R.Route>0)return Reject(R.Failure);R.Stops.Add(R.Goal);}
                else if(R.bJointOnly)
                {if(R.Route>0)return Reject(R.Failure);Direct=0;}
                else
                {
                    const int Straight=R.bPreferStraight?0:R.Goals.Num();
                    if(R.Route==Straight)R.Stops.Add(R.Goal);
                    else if(R.Route<=R.Goals.Num())Direct=R.Route-(R.bPreferStraight?1:0);
                    else Detour=R.Route-R.Goals.Num()-1;
                    if(Detour==0 && bGuardApproach && !bMotionHolding && MotionPart.IsValid() && R.GoalIndex<R.Goals.Num())
                    {
                        // A free-space pickup may need a different elbow path even when its
                        // registered target is unchanged. Try each observed IK branch.
                        const auto& End=R.Goals[R.GoalIndex++];
                        --R.Route; // All joint branches precede the Cartesian fallback.
                        R.Trial={};R.Failure.Reset();
                        const bool EndClear=MotionScene.Clear(*this,End,R.Failure);
                        const bool Found=EndClear && FactoryAssemblyPathPlanner::PlanDepthBypass(
                            *this,*MotionPart.Get(),false,bWheelTool,R.Goal,End,R.Trial,R.Failure);
                        UE_LOG(LogTemp,Display,TEXT("PRESET_PICKUP_BRIDGE robot=%s route=%s branch=%d/%d end_clear=%d found=%d detail=%s"),
                            *GetName(),*FactoryRouteId,R.GoalIndex,R.Goals.Num(),EndClear,Found,*R.Failure);
                        if(Found)
                        {
                            R.Trial.Samples[0]=R.Start;R.Trial.StartTCP=R.From;
                            R.Edge=R.EdgeSample=R.EdgeSteps=0;R.Phase=FRobotMotionRequest::EPhase::Check;
                        }
                        else R.Trial={};
                        continue;
                    }
                    if(Detour>=12)return Reject(R.Failure.IsEmpty()?TEXT("도달 가능한 충돌 없는 경로 없음"):R.Failure);
                }
                if(Direct!=INDEX_NONE)
                {
                    R.Trial.Samples.Add(R.Goals[Direct]);R.Phase=FRobotMotionRequest::EPhase::Check;
                    R.Edge=R.EdgeSample=R.EdgeSteps=0;continue;
                }
                if(Detour!=INDEX_NONE)
                {
                    FTransform A=R.From,B=R.Goal;
                    if(Detour<4)
                    {
                        const double Lifts[]={15.,30.,60.,90.};
                        const double Height=FMath::Max(A.GetLocation().Z,B.GetLocation().Z)+Lifts[Detour];
                        auto P=A.GetLocation();P.Z=Height;A.SetLocation(P);P=B.GetLocation();P.Z=Height;B.SetLocation(P);
                    }
                    else
                    {
                        const FVector Side=FVector::CrossProduct((B.GetLocation()-A.GetLocation()).GetSafeNormal2D(),FVector::UpVector);
                        const double Offsets[]={30.,-30.,60.,-60.,100.,-100.,150.,-150.};
                        const FVector Offset=Side*Offsets[Detour-4]+FVector(0,0,20);
                        A.AddToTranslation(Offset);B.AddToTranslation(Offset);
                    }
                    R.Stops.Append({A,B,R.Goal});
                }
            }
            if(R.Stop>=R.Stops.Num())
            {R.Edge=R.EdgeSample=R.EdgeSteps=0;R.Phase=FRobotMotionRequest::EPhase::Check;continue;}
            const FTransform& A=R.Stops[R.Stop-1];const FTransform& B=R.Stops[R.Stop];
            if(!R.Steps)R.Steps=FMath::Max(1,FMath::CeilToInt(FMath::Max(
                FVector::Distance(A.GetLocation(),B.GetLocation())/(R.bLinear?1.:15.),
                FMath::RadiansToDegrees(A.GetRotation().AngularDistance(B.GetRotation()))/5.)));
            const double T=double(R.Sample)/R.Steps;
            const FTransform Pose(R.bLinear?R.Goal.GetRotation():FQuat::Slerp(A.GetRotation(),B.GetRotation(),T),FMath::Lerp(A.GetLocation(),B.GetLocation(),T));
            auto Sol=FRobotKinematics::SolveInverseKinematics(Definitions,ToolInLastJointCm,Pose.GetRelativeTransform(R.Base),R.Trial.Samples.Last(),IK);
            LastIKIterations+=Sol.Iterations;
            if(!Sol.IsSuccess()){R.Failure=FString::Printf(TEXT("연속 자세 IK: %s · 위치 오차 %.3fcm / 각도 오차 %.3f도 · 관절 %s"),FRobotKinematics::StatusText(Sol.Status),Sol.PositionErrorCm,FMath::RadiansToDegrees(Sol.OrientationErrorRadians),*FString::JoinBy(Sol.JointRadians,TEXT(","),[](double Q){return FString::Printf(TEXT("%.1f"),FMath::RadiansToDegrees(Q));}));NextCandidate();continue;}
            Normalize(Sol.JointRadians,R.Trial.Samples.Last());
            R.Trial.Samples.Add(MoveTemp(Sol.JointRadians));
            if(++R.Sample>R.Steps){++R.Stop;R.Sample=1;R.Steps=0;}
            continue;
        }
        if(R.Phase==FRobotMotionRequest::EPhase::Check)
        {
            if(R.Edge+1>=R.Trial.Samples.Num())
            {
                R.Trial.SetDuration(Definitions,R.bLinear?R.LinearPeakSpeedCmPerSecond:10.);
                // A single unloaded joint chord can coast between ramps. Its
                // acceleration and velocity limits also apply on a return.
                // Preserve any recorded/planner floor and all guarded strokes.
                if(!R.bLinear && !bMotionHolding && !bGuardApproach && !R.bAssemblyPath &&
                    ChaosPhysics && ChaosPhysics->Active() && R.Trial.Samples.Num()==2 &&
                    FVector::DistSquared(R.From.GetLocation(),R.Goal.GetLocation())>FMath::Square(50.))
                    R.Trial.SetCruiseDuration(Definitions);
                // Linear strokes keep the measured task-specific TCP cap.
                if(R.bLinear&&ChaosPhysics&&ChaosPhysics->Active())
                    R.Trial.Duration=FMath::Max(R.Trial.Duration,1.875*FVector::Distance(R.From.GetLocation(),R.Goal.GetLocation())/R.LinearPeakSpeedCmPerSecond);
                if(R.bPresetEdgesOnly)
                {
                    R.Trial.Duration=FMath::Max(R.Trial.Duration,R.AssemblyDuration);
                    Install();PendingMotion.Reset();LastStatus=TEXT("검증 경로 · PID 추종");return true;
                }
                if(R.bVerifiedReplay)
                {
                    // All edges have cleared the current CAD scene. Keep the proven
                    // duration; only the duplicate offline PID rehearsal is skipped.
                    R.Trial.Duration=FMath::Max(R.Trial.Duration,R.AssemblyDuration);
                    Install();PendingMotion.Reset();LastStatus=TEXT("왕복 검증 구간 재사용");return true;
                }
                // Time the final loaded approach before rehearsal. Leave
                // headroom for the controller to settle across frame changes.
                if(!R.bLinear && bMotionHolding && !bWheelTool && !R.bAssemblyPath &&
                    ChaosPhysics && ChaosPhysics->Active())
                {
                    const double PadArc=FVector::Dist(R.From.GetLocation(),R.Goal.GetLocation())+
                        25.*R.From.GetRotation().AngularDistance(R.Goal.GetRotation());
                    if(PadArc>5. && PadArc<55.)
                        R.Trial.Duration=FMath::Max(R.Trial.Duration,1.875*PadArc/21.);
                }
                if(R.bLinear && !bWheelTool && !R.bAssemblyPath && FactoryRouteId.IsEmpty() &&
                    ChaosPhysics && ChaosPhysics->Active() && (bMotionHolding || R.bOpenWithdrawalEnd))
                {
                    // Short pad release, correction and recovery strokes keep
                    // their original profiles. Rehearse the retimed path.
                    if(R.LinearPeakSpeedCmPerSecond>=5. && R.Trial.RetimeDoorStroke(Definitions,R.LinearPeakSpeedCmPerSecond))
                        UE_LOG(LogTemp,Display,TEXT("DOOR_SMOOTH_STROKE held=%d duration=%.3f peak_cm_s=%.2f"),
                            bMotionHolding,R.Trial.Duration,R.LinearPeakSpeedCmPerSecond);
                }
                R.NominalDuration=FMath::Max(R.Trial.Duration,R.AssemblyDuration);R.Scale=0;StartPreview();continue;
            }
            const auto& A=R.Trial.Samples[R.Edge];const auto& B=R.Trial.Samples[R.Edge+1];
            if(!R.EdgeSteps)
            {double Travel=0;for(int J=0;J<6;++J)Travel+=FMath::Abs(B[J]-A[J]);R.EdgeSteps=FMath::Max(1,FMath::CeilToInt(Travel/FMath::DegreesToRadians(.25)));}
            FSampleBatch Samples;
            bool InBounds=true;
            const int32 Count=BatchDoor?FMath::Min3(BatchWidth,R.EdgeSteps-R.EdgeSample+1,
                int32(FRobotMotionRequest::MaxRequestOperations-R.PlanningOperations+1)):1;
            for(int32 N=0;N<Count;++N)
            {
                if(N){++SliceOperations;++R.PlanningOperations;}
                auto Q=A;for(int J=0;J<6;++J)Q[J]=FMath::Lerp(A[J],B[J],double(R.EdgeSample)/R.EdgeSteps);
                if(R.bLinear)
                {
                    FTransform TCP;FRobotKinematics::ForwardKinematics(Definitions,Q,ToolInLastJointCm,TCP);
                    const FTransform WorldTCP=TCP*R.Base;
                    if(!R.Trial.InCorridor(WorldTCP,.05,ChaosPhysics&&ChaosPhysics->Active()?.5:.1))
                    {
                        const double OffsetMm=10.*FMath::PointDistToSegment(WorldTCP.GetLocation(),R.From.GetLocation(),R.Goal.GetLocation());
                        const double AngleDeg=FMath::RadiansToDegrees(WorldTCP.GetRotation().AngularDistance(R.Goal.GetRotation()));
                        R.Failure=FString::Printf(TEXT("직선/자세 유지 오차 초과 · 구간 %d 표본 %d/%d · %.3fmm / %.3f도"),R.Edge,R.EdgeSample,R.EdgeSteps,OffsetMm,AngleDeg);
                        InBounds=false;break;
                    }
                }
                Samples.Add(MoveTemp(Q));
                ++R.EdgeSample;
            }
            if(!InBounds || !CheckBatch(Samples)){NextCandidate();continue;}
            if(R.EdgeSample>R.EdgeSteps){++R.Edge;R.EdgeSample=1;R.EdgeSteps=0;}
            continue;
        }
        if(R.Phase==FRobotMotionRequest::EPhase::Preview)
        {
            constexpr double Dt=1./120.;R.PreviewTime+=Dt;
            TArray<double> Ref,Feed,Q;R.Trial.Reference(R.PreviewTime,Ref,Feed);Q.SetNum(6);
            FRobotJointControllerSettings Settings;Settings.Kp=Kp;Settings.Ki=Ki;Settings.Kd=Kd;Settings.VelocityResponseSeconds=MotorResponseSeconds;
            bool Safe=true,Settled=R.PreviewTime>=R.Trial.Duration+.2;
            TArray<FTransform> Frames;FTransform TCP;
            // Chaos owns the real plant. Its articulated response cannot be
            // certified by the former scalar joint integrator. Preview the
            // kinematic reference; observe actual insertion error at runtime.
            if(ChaosPhysics&&ChaosPhysics->Active())
            {Q=Ref;Settled=R.PreviewTime>=R.Trial.Duration;}
            else
            {
            TArray<double> Before;for(const auto& C:R.PreviewState)Before.Add(C.AngleRadians);
            if(bTorqueDynamics)FRobotKinematics::ForwardKinematics(Definitions,Before,ToolInLastJointCm,TCP,&Frames);
            for(int J=0;J<6;++J)
            {
                double Torque=0,Load=0;
                if(bTorqueDynamics)
                {
                    const auto Frame=Frames[J]*R.Base;const FVector Axis=Frame.TransformVectorNoScale(Definitions[J].AxisLocal);
                    Load=FVector::DotProduct(Axis,FVector::CrossProduct((ForcePointWorldCm-Frame.GetLocation())/100,ToolReactionForceN)+ToolReactionTorqueNm);
                }
                Safe&=bTorqueDynamics?FRobotTorquePlant::Step(Definitions[J],Ref[J],Feed[J],J<3?40:4,(J<3?4000:400)*TorqueLimitScale,Load,Dt,R.PreviewState[J],Torque)
                    :FRobotJointController::Step(Definitions[J],Settings,Ref[J],Feed[J],Dt,R.PreviewState[J]);
                Q[J]=R.PreviewState[J].AngleRadians;
                Settled&=FMath::Abs(Q[J]-R.Trial.Samples.Last()[J])<FMath::DegreesToRadians(.05)
                    &&FMath::Abs(R.PreviewState[J].VelocityRadians)<FMath::DegreesToRadians(.1);
            }
            }
            FRobotKinematics::ForwardKinematics(Definitions,Q,ToolInLastJointCm,TCP);
            if(!R.Trial.InCorridor(TCP*R.Base)){Safe=false;R.Failure=TEXT("PID 예측에서 삽입 각도/직선 허용 오차 초과");}
            // In the Chaos branch Q is exactly Ref. All joint edges were
            // swept in Check, and live tracking checks both command and actual
            // in an assembly. Keep FK/line checks; avoid a second mesh sweep.
            const bool SweptReference=R.bAssemblyPath && ChaosPhysics && ChaosPhysics->Active();
            if(Safe && !SweptReference)
            {
                // Do not repeat expensive CAD intersection tests at effectively
                // identical settling poses. Servo/corridor checks still run at
                // 120 Hz, and actual execution checks geometry on EVERY step.
                // Preview sampling is finer than the .25-degree path check.
                const auto WorldTCP=TCP*R.Base;double Travel=0;
                if(R.PreviewGeometryAngles.Num()==Q.Num())
                    for(int J=0;J<Q.Num();++J)Travel+=FMath::Abs(Q[J]-R.PreviewGeometryAngles[J]);
                if(R.PreviewGeometryAngles.IsEmpty()||Settled||Travel>=FMath::DegreesToRadians(.1)
                    ||FVector::Distance(WorldTCP.GetLocation(),R.PreviewGeometryTCP.GetLocation())>=.1)
                {
                    FSampleBatch Samples;
                    Samples.Add(Q);
                    R.PreviewGeometryAngles=Q;R.PreviewGeometryTCP=WorldTCP;
                    // Chaos previews exactly the reference. Collect the same
                    // samples in order; every 120 Hz TCP corridor test remains.
                    for(int32 K=1;BatchDoor && !Settled && K<24 && Samples.Num()<BatchWidth &&
                        R.PlanningOperations<FRobotMotionRequest::MaxRequestOperations;++K)
                    {
                        ++SliceOperations;++R.PlanningOperations;R.PreviewTime+=Dt;
                        R.Trial.Reference(R.PreviewTime,Ref,Feed);
                        FTransform Ahead;
                        if(!FRobotKinematics::ForwardKinematics(Definitions,Ref,ToolInLastJointCm,Ahead) ||
                            !R.Trial.InCorridor(Ahead*R.Base))
                        {R.Failure=TEXT("PID 예측에서 삽입 각도/직선 허용 오차 초과");Safe=false;break;}
                        Settled=R.PreviewTime>=R.Trial.Duration;
                        double Arc=0.;
                        for(int32 J=0;J<6;++J)Arc+=FMath::Abs(Ref[J]-R.PreviewGeometryAngles[J]);
                        const FTransform At=Ahead*R.Base;
                        if(Settled || Arc>=FMath::DegreesToRadians(.1) ||
                           FVector::Dist(At.GetLocation(),R.PreviewGeometryTCP.GetLocation())>=.1)
                        {
                            Samples.Add(Ref);R.PreviewGeometryAngles=Ref;R.PreviewGeometryTCP=At;
                        }
                    }
                    Safe=Safe && CheckBatch(Samples);
                }
            }
            if(!Safe||(!Settled&&R.PreviewTime>R.Trial.Duration+3))
            {if(++R.Scale<4)StartPreview();else NextCandidate();continue;}
            if(Settled)
            {
                // Keep the full continuous reference. No waypoint stop/start
                // cycle and no geometry shortcut that can cut an insertion arc.
                if(!R.bAssemblyPath)FactoryTaughtRoute::Bake(FactoryRouteId,R);
                Install();
                UE_LOG(LogTemp,Display,TEXT("MOTION_READY %s linear=%d route=%d work=%u active_wall_s=%.3f duration=%.3f wrist_delta=%.2f"),
                    *GetName(),R.bLinear,R.Route,R.PlanningOperations,R.ElapsedPlanning+FPlatformTime::Seconds()-Begin,SegmentDuration,FMath::RadiansToDegrees(Targets[5]-R.Start[5]));
                if(!bTorqueDynamics)for(auto& C:Controllers)C.IntegralErrorSeconds=0;
                PendingMotion.Reset();bMotionBlocked=false;
                LastStatus=FString::Printf(TEXT("%s · PID 추종 %.2f초"),ActiveTrajectory.bLinear?TEXT("자세 유지 직선 이동"):TEXT("연속 경로 이동"),SegmentDuration);
                return true;
            }
        }
    // Interactive slices are bounded by actual CPU time. Cheap reference steps
    // can use the remainder of their slice instead of waiting a render frame.
    }while(LimitFrame?FPlatformTime::Seconds()<BudgetEnd:SliceOperations<FRobotMotionRequest::MaxSliceOperations);
    R.ElapsedPlanning+=FPlatformTime::Seconds()-Begin;
    return true;
}

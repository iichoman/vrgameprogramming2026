// Included once by RobotArm.cpp. Planning owns no UObject and runs only on the
// game thread; scene/physics queries are never sent to an unsafe worker thread.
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
bool ARobotArm::CommandUnloadedRetreat(const FTransform& World,double PeakSpeedCmPerSecond)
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
bool ARobotArm::CommandAssemblyTrajectory(const FRobotMotionTrajectory& Leg,const FTransform& Goal,bool UnloadedRetreat)
{
    if(Leg.Samples.Num()<2)return false;
    const double LinearPeak=Leg.bLinear?1.875*FVector::Distance(Leg.StartTCP.GetLocation(),Leg.GoalTCP.GetLocation())/FMath::Max(.001,Leg.Duration):5.;
    if(!(UnloadedRetreat?CommandUnloadedRetreat(Goal,FMath::Max(.01,LinearPeak)):QueueTCPMotion(Goal,Leg.bLinear)))return false;
    auto& R=*PendingMotion;
    if(Leg.bLinear)R.LinearPeakSpeedCmPerSecond=FMath::Max(.01,LinearPeak);
    R.bAssemblyPath=true;R.bTriedTaughtRoute=true;R.AssemblyDuration=Leg.Duration;
    R.Trial=Leg;R.Trial.bAssemblyPath=true;R.Trial.StartTCP=R.From;R.Trial.GoalTCP=R.Goal;
    FRobotIKSettings IK;IK.MaxRestarts=0;IK.MaxIterations=100;IK.PositionToleranceCm=.005;IK.OrientationToleranceRadians=.0001;
    auto RejectCorrection=[&](){LastStatus=TEXT("실측과 생성 경로의 연결 자세 불일치");PendingMotion.Reset();return false;};
    const int32 Last=Leg.Samples.Num()-1;
    for(int32 I=0;I<6;++I)
        if(FMath::Abs(R.Start[I]-Leg.Samples[0][I])>FMath::DegreesToRadians(5.))return RejectCorrection();
    R.Trial.Samples[0]=R.Start;
    for(int32 I=1;I<=Last;++I)
    {
        if(!Leg.bLinear&&I!=Last)continue;
        FTransform Target=R.Goal;
        if(Leg.bLinear)Target.Blend(R.From,R.Goal,double(I)/Last);
        auto Sol=FRobotKinematics::SolveInverseKinematics(Definitions,ToolInLastJointCm,Target.GetRelativeTransform(R.Base),Leg.Samples[I],IK);
        if(!Sol.IsSuccess())return RejectCorrection();
        for(int32 J=0;J<6;++J)
            if(!FRobotMotionPlanner::ClosestEquivalent(Definitions[J],Leg.Samples[I][J],Sol.JointRadians[J])
                ||FMath::Abs(Sol.JointRadians[J]-Leg.Samples[I][J])>FMath::DegreesToRadians(5.))return RejectCorrection();
        R.Trial.Samples[I]=MoveTemp(Sol.JointRadians);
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
    // Fixed-step catch-up must not multiply planning cost in a slow render
    // frame. Share a 4 ms soft budget across arms, with 1.5 ms per work slice.
    // Commandlet/manual pre-BeginPlay tests have no rendering frame to yield to.
    static uint64 BudgetFrame=MAX_uint64;static double FrameUsed=0;
    const bool LimitFrame=!FRobotMotionRequest::UsesFixedWorkSlices()&&GetWorld()&&GetWorld()->HasBegunPlay();
    if(LimitFrame&&BudgetFrame!=GFrameCounter){BudgetFrame=GFrameCounter;FrameUsed=0;}
    if(LimitFrame&&FrameUsed>=.004)return true;
    const double Begin=FPlatformTime::Seconds(),BudgetEnd=Begin+(LimitFrame?FMath::Min(.0015,.004-FrameUsed):.0015);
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
    if(!R.bTriedTaughtRoute)
    {
        R.bTriedTaughtRoute=true;
        auto SafeInCurrentScene=[&]()
        {
            if(!bGuardApproach)return true;
            FString Hit;
            for(int32 I=1;I<R.Trial.Samples.Num();++I)
                if(!FRobotMotionPlanner::Edge(R.Trial.Samples[I-1],R.Trial.Samples[I],
                    [&](const TArray<double>& Q){return MotionScene.Clear(*this,Q,Hit);}))
                {
                    WristCamera->AvoidanceState=Hit;++WristCamera->Detours;R.Trial={};
                    UE_LOG(LogTemp,Display,TEXT("DEPTH_REPLAN robot=%s preset=%s obstacle=%s"),*GetName(),*FactoryRouteId,*Hit);
                    return false;
                }
            return true;
        };
        TArray<double> ApproachPosture;
        const bool GuardedPickup=bGuardApproach && !R.bLinear && !R.bJointOnly;
        FString TaughtId=FactoryRouteId;
        bool Taught=FactoryTaughtRoute::Load(TaughtId,R,Definitions,GuardedPickup?&ApproachPosture:nullptr);
        if(!Taught && GuardedPickup && !TaughtId.IsEmpty())
        {
            // The previous operation can release at the hub or finish at home.
            // Both programs must match the measured base, target, TCP and six joints.
            TaughtId+=TEXT("_from_home");
            Taught=FactoryTaughtRoute::Load(TaughtId,R,Definitions,nullptr,true);
        }
        if(Taught && GuardedPickup)
        {
            const double RecordedDuration=R.Trial.Duration;
            R.Trial.Samples[0]=R.Start;
            R.Trial.SetDuration(Definitions);
            R.Trial.Duration=FMath::Max(RecordedDuration,R.Trial.Duration);
        }
        if(Taught && SafeInCurrentScene())
        {
            if(R.bRecheckingTaughtRoute)
            {
                R.bAssemblyPath=true;R.AssemblyDuration=R.Trial.Duration;
                R.Trial.bAssemblyPath=true;R.Phase=FRobotMotionRequest::EPhase::Check;
                return true;
            }
            Install();bFollowingTaughtRoute=true;++TaughtRouteHits;
            UE_LOG(LogTemp,Display,TEXT("FACTORY_TAUGHT_ROUTE %s"),*TaughtId);
            PendingMotion.Reset();LastStatus=TEXT("검증 경로 · PID 추종");return true;
        }
        R.bRecheckingTaughtRoute=false;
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
                ++PlannedRouteCount;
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
    // Each iteration performs one IK solve, collision sample or servo step.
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
                // A measured assembly/withdrawal uses a conservative 50 mm/s
                // peak TCP speed. Slower physical motion, unchanged tolerances.
                if(R.bLinear&&ChaosPhysics&&ChaosPhysics->Active())
                    R.Trial.Duration=FMath::Max(R.Trial.Duration,1.875*FVector::Distance(R.From.GetLocation(),R.Goal.GetLocation())/R.LinearPeakSpeedCmPerSecond);
                if(R.bVerifiedReplay)
                {
                    // All edges have cleared the current CAD scene. Keep the proven
                    // duration; only the duplicate offline PID rehearsal is skipped.
                    R.Trial.Duration=FMath::Max(R.Trial.Duration,R.AssemblyDuration);
                    Install();PendingMotion.Reset();LastStatus=TEXT("왕복 검증 구간 재사용");return true;
                }
                R.NominalDuration=FMath::Max(R.Trial.Duration,R.AssemblyDuration);R.Scale=0;StartPreview();continue;
            }
            const auto& A=R.Trial.Samples[R.Edge];const auto& B=R.Trial.Samples[R.Edge+1];
            if(!R.EdgeSteps)
            {double Travel=0;for(int J=0;J<6;++J)Travel+=FMath::Abs(B[J]-A[J]);R.EdgeSteps=FMath::Max(1,FMath::CeilToInt(Travel/FMath::DegreesToRadians(.25)));}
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
                    NextCandidate();continue;
                }
            }
            if(!MotionScene.Clear(*this,Q,R.Failure)){NextCandidate();continue;}
            if(++R.EdgeSample>R.EdgeSteps){++R.Edge;R.EdgeSample=R.EdgeSteps=0;}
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
            if(Safe)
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
                    Safe=MotionScene.Clear(*this,Q,R.Failure);
                    R.PreviewGeometryAngles=Q;R.PreviewGeometryTCP=WorldTCP;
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

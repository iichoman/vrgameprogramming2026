#include "FactoryAssemblyPathPlanner.h"
#include "RobotArm.h"
#include "Algo/Reverse.h"
#include "Components/SceneComponent.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"
#include "RobotChaosPhysics.h"

bool FactoryAssemblyPathPlanner::ConnectLayers(const TArray<int32>& Layers,TFunctionRef<double(int32,int32)> Estimate,
    TFunctionRef<double(int32,int32)> Cross,int32 MaxChecks,TArray<int32>& Path,double& Seconds,int32& Checks)
{
    const int32 N=Layers.Num();
    Path.Reset();Seconds=0.;Checks=0;
    if(N<2 || N>384 || MaxChecks<1)return false;
    TArray<double> Costs,ToGoal;
    TBitArray<> Checked(false,N*N);
    TArray<int32> Next;
    Costs.Init(-1.,N*N);Next.SetNum(N);ToGoal.SetNum(N);
    for(int32 I=0;I<N-1;++I)
        for(int32 J=I+1;J<N;++J)
            if(Layers[J]>Layers[I])Costs[I*N+J]=Estimate(I,J);
    for(;;)
    {
        ToGoal.Last()=0.;
        for(int32 I=N-2;I>=0;--I)
        {
            ToGoal[I]=TNumericLimits<double>::Max();Next[I]=INDEX_NONE;
            for(int32 J=I+1;J<N;++J)
            {
                const double Edge=Costs[I*N+J];
                if(Edge>=0. && ToGoal[J]+Edge<ToGoal[I]){ToGoal[I]=ToGoal[J]+Edge;Next[I]=J;}
            }
        }
        if(Next[0]==INDEX_NONE)return false;
        TArray<int32> Trial{0};
        for(int32 I=0;I!=N-1;){I=Next[I];Trial.Add(I);}
        bool Reprice=false;
        for(int32 K=Trial.Num()-1;K>0;--K)
        {
            const int32 I=Trial[K-1],J=Trial[K],Key=I*N+J;
            if(Checked[Key])continue;
            if(Checks>=MaxChecks)return false;
            ++Checks;Checked[Key]=true;
            const double Actual=Cross(I,J);
            if(!FMath::IsFinite(Actual) || Actual<0.){Costs[Key]=-1.;Reprice=true;break;}
            if(Actual>Costs[Key]+1.e-6){Costs[Key]=Actual;Reprice=true;}
        }
        if(!Reprice){Path=MoveTemp(Trial);Seconds=ToGoal[0];return true;}
    }
}

namespace
{
using FJointPose=TArray<double>;
using FLeg=FRobotMotionTrajectory;

FTransform Offset(FTransform Pose,const FVector& Distance)
{
    Pose.AddToTranslation(Distance);
    return Pose;
}

FTransform FK(const ARobotArm& Arm,const FJointPose& Q)
{
    FTransform TCP;
    FRobotKinematics::ForwardKinematics(Arm.GetDefinitions(),Q,Arm.ToolInLastJointCm,TCP);
    return TCP*Arm.GetActorTransform();
}

bool Solve(const ARobotArm& Arm,const FTransform& Goal,const FJointPose& Seed,FJointPose& Q)
{
    FRobotIKSettings S;
    S.MaxRestarts=0;S.MaxIterations=100;S.PositionToleranceCm=.005;S.OrientationToleranceRadians=.0001;
    auto Result=FRobotKinematics::SolveInverseKinematics(Arm.GetDefinitions(),Arm.ToolInLastJointCm,
        Goal.GetRelativeTransform(Arm.GetActorTransform()),Seed,S);
    if(!Result.IsSuccess())return false;
    for(int32 I=0;I<Seed.Num();++I)
        if(!FRobotMotionPlanner::ClosestEquivalent(Arm.GetDefinitions()[I],Seed[I],Result.JointRadians[I]))return false;
    Q=MoveTemp(Result.JointRadians);
    return true;
}

bool Cartesian(const ARobotArm& Arm,const FJointPose& Start,const FTransform& Goal,bool Axial,FLeg& Leg)
{
    Leg={};Leg.StartTCP=FK(Arm,Start);Leg.GoalTCP=Goal;Leg.bLinear=Axial;
    const double Distance=FVector::Distance(Leg.StartTCP.GetLocation(),Goal.GetLocation());
    const double Angle=FMath::RadiansToDegrees(Leg.StartTCP.GetRotation().AngularDistance(Goal.GetRotation()));
    const int32 N=FMath::Max(1,FMath::CeilToInt(FMath::Max(Distance/(Axial?1.:5.),Angle/3.)));
    if(N>2000 || (Axial && Angle>.5))return false;
    Leg.Samples.Add(Start);
    for(int32 I=1;I<=N;++I)
    {
        FTransform Target;Target.Blend(Leg.StartTCP,Goal,double(I)/N);
        FJointPose Next;
        if(!Solve(Arm,Target,Leg.Samples.Last(),Next))return false;
        Leg.Samples.Add(MoveTemp(Next));
    }
    return true;
}

bool ClearLeg(const ARobotArm& Arm,const FRobotMotionScene& Scene,const FLeg& Leg,FString& Why)
{
    for(int32 I=1;I<Leg.Samples.Num();++I)
    {
        if(!FRobotMotionPlanner::Edge(Leg.Samples[I-1],Leg.Samples[I],[&](const FJointPose& Q)
        {
            if(Leg.bLinear && !Leg.InCorridor(FK(Arm,Q),.05,.5)){Why=TEXT("축 삽입 직선 이탈");return false;}
            return Scene.Clear(Arm,Q,Why);
        }))return false;
    }
    return Leg.Samples.Num()>1;
}

void Reverse(FLeg& Leg)
{
    Algo::Reverse(Leg.Samples);Swap(Leg.StartTCP,Leg.GoalTCP);
}

// Search a local SE(3) lattice connecting the two known IK branches. The
// lattice basis comes from this transfer, not from station/world coordinates.
// Edge checks use joint interpolation, including the rotating payload.
bool WorkspaceBridge(const ARobotArm& Arm,const FRobotMotionScene& Scene,const FJointPose& Start,
    const FJointPose& End,double RadiusCm,FLeg& Leg)
{
    struct FNode {FIntVector Grid;int32 Roll,Parent;FJointPose Q;double Cost,Score;bool Closed=false;};
    const FTransform From=FK(Arm,Start),To=FK(Arm,End);
    const FVector Delta=To.GetLocation()-From.GetLocation();
    const double Length=Delta.Size();
    if(Length<1.)return false;
    const FVector Along=Delta/Length;
    FVector Side=FVector::CrossProduct(FVector::UpVector,Along).GetSafeNormal();
    if(Side.IsNearlyZero())Side=From.GetUnitAxis(EAxis::X);
    const FVector Up=FVector::CrossProduct(Along,Side).GetSafeNormal();
    const double Step=FMath::Clamp(RadiusCm*.65,10.,30.);
    const int32 Columns=FMath::Max(1,FMath::CeilToInt(Length/Step));
    const auto& Joints=Arm.GetDefinitions();
    auto Duration=[&](const FJointPose& A,const FJointPose& B){return FRobotMotionPlanner::Duration(Joints,A,B);};
    FString Blocker;
    auto StateClear=[&](const FJointPose& Q){return Scene.Clear(Arm,Q,Blocker);};
    TArray<FNode> Nodes;Nodes.Add({FIntVector::ZeroValue,0,INDEX_NONE,Start,0.,Duration(Start,End)});
    const double Deadline=FPlatformTime::Seconds()+1.5;
    for(int32 Iteration=0;Iteration<96 && FPlatformTime::Seconds()<Deadline;++Iteration)
    {
        int32 Best=INDEX_NONE;
        for(int32 I=0;I<Nodes.Num();++I)
            if(!Nodes[I].Closed && (Best==INDEX_NONE||Nodes[I].Score<Nodes[Best].Score))Best=I;
        if(Best==INDEX_NONE)break;
        Nodes[Best].Closed=true;
        const FNode Current=Nodes[Best];
        if(Best!=0 && FRobotMotionPlanner::Edge(Current.Q,End,StateClear))
        {
            Leg={};Leg.StartTCP=From;Leg.GoalTCP=To;Leg.Samples.Add(End);
            for(int32 I=Best;I!=INDEX_NONE;I=Nodes[I].Parent)Leg.Samples.Add(Nodes[I].Q);
            Algo::Reverse(Leg.Samples);
            return true;
        }
        for(const FIntVector D:{FIntVector(1,0,0),FIntVector(0,0,1),FIntVector(0,1,0),
            FIntVector(0,-1,0),FIntVector(0,0,-1),FIntVector::ZeroValue})
        {
            const FIntVector G=Current.Grid+D;
            if(G.X>Columns||FMath::Abs(G.Y)>4||FMath::Abs(G.Z)>4)continue;
            const bool Turn=D==FIntVector::ZeroValue;
            for(int32 Sign=Turn?-1:0;Sign<=(Turn?1:0);Sign+=2)
            {
                const int32 Roll=Current.Roll+Sign;
                if(FMath::Abs(Roll)>2)continue;
                const double T=double(G.X)/Columns;
                FTransform Target;Target.Blend(From,To,T);Target.AddToTranslation(Step*(Side*G.Y+Up*G.Z));
                Target.SetRotation((FQuat(Along,FMath::DegreesToRadians(15.*Roll))*Target.GetRotation()).GetNormalized());
                FJointPose Q;
                if(!Solve(Arm,Target,Current.Q,Q))continue;
                const double Cost=Current.Cost+Duration(Current.Q,Q);
                const int32 Known=Nodes.IndexOfByPredicate([&](const FNode& N)
                {
                    if(N.Grid!=G||N.Roll!=Roll)return false;
                    for(int32 I=0;I<Q.Num();++I)if(FMath::Abs(Q[I]-N.Q[I])>.1)return false;
                    return true;
                });
                if(Known!=INDEX_NONE && Nodes[Known].Cost<=Cost)continue;
                if(!FRobotMotionPlanner::Edge(Current.Q,Q,StateClear))continue;
                FNode Added{G,Roll,Best,Q,Cost,Cost+2.*Duration(Q,End)};
                if(Known==INDEX_NONE)Nodes.Add(MoveTemp(Added));else Nodes[Known]=MoveTemp(Added);
            }
        }
    }
    return false;
}

bool Connect(const ARobotArm& Arm,const FRobotMotionScene& Scene,const FJointPose& Start,const FJointPose& End,
    double RadiusCm,FLeg& Leg,FString& FirstBlock,FString& Method)
{
    const auto From=FK(Arm,Start),To=FK(Arm,End);
    if(Cartesian(Arm,Start,To,false,Leg))
    {
        // The branch at the join belongs to the reverse approach.
        Leg.Samples.Last()=End;
        if(ClearLeg(Arm,Scene,Leg,FirstBlock)){Method=TEXT("cartesian");return true;}
    }
    Leg={};Leg.StartTCP=From;Leg.GoalTCP=To;Leg.Samples={Start,End};
    FString Why;
    if(ClearLeg(Arm,Scene,Leg,Why)){Method=TEXT("joint_chord");return true;}
    if(FirstBlock.IsEmpty())FirstBlock=Why;
    if(WorkspaceBridge(Arm,Scene,Start,End,RadiusCm,Leg)){Method=TEXT("pose_lattice");return true;}
    TArray<FJointPose> Path;
    if(!FRobotMotionPlanner::Plan(Arm.GetDefinitions(),Start,End,[&](const FJointPose& Q){return Scene.Clear(Arm,Q,Why);},Path))return false;
    Leg={};Leg.StartTCP=From;Leg.GoalTCP=To;Leg.Samples.Add(Start);Leg.Samples.Append(Path);
    TArray<int32> Layers,Shortcut;
    for(int32 I=0;I<Leg.Samples.Num();++I)Layers.Add(I);
    auto Duration=[&](int32 I,int32 J){return FRobotMotionPlanner::Duration(Arm.GetDefinitions(),Leg.Samples[I],Leg.Samples[J]);};
    double Cost;int32 Checks;
    if(FactoryAssemblyPathPlanner::ConnectLayers(Layers,Duration,[&](int32 I,int32 J)
        {return FRobotMotionPlanner::Edge(Leg.Samples[I],Leg.Samples[J],[&](const FJointPose& Q){return Scene.Clear(Arm,Q,Why);})?Duration(I,J):-1.;},
        96,Shortcut,Cost,Checks))
    {
        TArray<FJointPose> Shortened;
        for(int32 I:Shortcut)Shortened.Add(Leg.Samples[I]);
        Leg.Samples=MoveTemp(Shortened);
    }
    Method=TEXT("bidirectional_joint");
    return true;
}

// Duration for the same quintic progress law that the servo executes.
// The peak acceleration bound includes the curvature of the carried COM path.
bool TimeLeg(const ARobotArm& Arm,const FAssemblyPathInput& In,const FTransform& Grip,int32 Index,FLeg& L)
{
    L.SetDuration(Arm.GetDefinitions());
    if(Index==FAssemblyPath::Insert)
        L.Duration=FMath::Max(L.Duration,1.875*In.Insertion/5.);
    if(Index<FAssemblyPath::Lift || Index>FAssemblyPath::Insert)return true;
    const int32 N=L.Samples.Num()-1;
    const double ForceRoom=In.CapacityN-In.MassKg*In.Gravity;
    if(ForceRoom<=0.)return false;
    FVector PreviousCOM=FVector::ZeroVector,PreviousDelta=FVector::ZeroVector,PreviousOmega=FVector::ZeroVector;
    FQuat PreviousAttitude=FQuat::Identity;
    for(int32 I=0;I<=N;++I)
    {
        const FTransform Wrist=FK(Arm,L.Samples[I]),Part=Grip.Inverse()*Wrist;
        const FVector COM=Part.TransformPosition(In.PartCentre)*.01,Lever=COM-Wrist.GetLocation()*.01;
        const double MomentRoom=In.CapacityN*In.MomentArmM-In.MassKg*In.Gravity*Lever.Size2D();
        if(MomentRoom<=0.)return false;
        if(I>0)
        {
            auto Rotation=Part.GetRotation()*PreviousAttitude.Inverse();Rotation.EnforceShortestArcWith(FQuat::Identity);
            const FVector Omega=Rotation.ToRotationVector()*N;
            const FVector Delta=(COM-PreviousCOM)*N;
            double A=6.*Delta.Size(),Alpha=6.*Omega.Size();
            if(I>1){A+=3.516*N*(Delta-PreviousDelta).Size();Alpha+=3.516*N*(Omega-PreviousOmega).Size();}
            const double F=In.MassKg*A;
            const double M=F*Lever.Size()+In.MassKg*FMath::Square(In.RadiusM)*Alpha;
            L.Duration=FMath::Max3(L.Duration,FMath::Sqrt(F/ForceRoom),FMath::Sqrt(M/MomentRoom));
            PreviousDelta=Delta;PreviousOmega=Omega;
        }
        PreviousCOM=COM;PreviousAttitude=Part.GetRotation();
    }
    return true;
}
}

namespace
{
bool ConnectHome(const ARobotArm& Arm,const FRobotMotionScene& Installed,const FJointPose& Start,FLeg& Leg,FString& Why)
{
    if(Arm.InitialAnglesDegrees.Num()!=6)return false;
    FRobotMotionScene Scene=Installed;
    Scene.Contact.Reset(); // After release and retreat, even fingertips must clear the installed part.
    FJointPose Home=Arm.InitialAnglesDegrees;
    for(double& Q:Home)Q=FMath::DegreesToRadians(Q);
    FString Method;
    if(!Connect(Arm,Scene,Start,Home,30.,Leg,Why,Method))return false;
    Leg.SetDuration(Arm.GetDefinitions());
    return true;
}
constexpr uint32 AssemblyCacheVersion=0x41535006;

TArray<double> RecipeKey(const FAssemblyPathInput& I)
{
    return {I.Outward.X,I.Outward.Y,I.Outward.Z,I.PartCentre.X,I.PartCentre.Y,I.PartCentre.Z,
        I.PickupClearance,I.Lift,I.Entry,I.Insertion,I.Withdrawal,I.MassKg,I.CapacityN,I.MomentArmM,I.RadiusM,I.Gravity,I.TravelRate,I.ApproachRate,I.ReturnRate};
}

bool ArchiveAssemblyPath(FArchive& Ar,FAssemblyPath& Path,FTransform& Base,FTransform& Pickup,FTransform& Mount,TArray<double>& Key)
{
    uint32 Tag=AssemblyCacheVersion;Ar<<Tag;
    if(Tag!=AssemblyCacheVersion)return false;
    Ar<<Base<<Pickup<<Mount<<Path.GripInPart<<Path.Selected;
    for(auto& Value:Key)Ar<<Value;
    if(Ar.IsLoading())Path.Legs.SetNum(FAssemblyPath::Count);
    for(auto& L:Path.Legs)
    {
        Ar<<L.StartTCP<<L.GoalTCP<<L.bLinear;
        int32 Count=L.Samples.Num();Ar<<Count;
        if(Count<2||Count>4096)return false;
        if(Ar.IsLoading())L.Samples.SetNum(Count);
        for(auto& Q:L.Samples)
        {
            if(Ar.IsLoading())Q.SetNum(6);
            if(Q.Num()!=6)return false;
            for(double& Joint:Q){Ar<<Joint;if(!FMath::IsFinite(Joint))return false;}
        }
    }
    return !Ar.IsError();
}

double AssemblyRate(const FAssemblyPathInput& In,int32 Leg)
{
    return FMath::Clamp(Leg>=FAssemblyPath::Withdraw?In.ReturnRate:
        (Leg==FAssemblyPath::Pickup||Leg==FAssemblyPath::Insert||Leg==FAssemblyPath::Align)?In.ApproachRate:In.TravelRate,.1,1.);
}

bool Evaluate(const ARobotArm& Arm,const FAssemblyPathInput& In,FAssemblyPath& Path,
    const FRobotMotionScene& Empty,const FRobotMotionScene& Loaded,const FRobotMotionScene& Installed,FString& Why)
{
    Path.EstimatedSeconds=0.;
    Path.EstimatedFromGrip=0.;
    FRobotMotionScene Approach=Empty;Approach.bGuardApproach=true;
    FRobotMotionScene HomeScene=Installed;HomeScene.Contact.Reset();
    for(int32 I=0;I<Path.Legs.Num();++I)
    {
        const auto& Scene=I==FAssemblyPath::Home?HomeScene:I==FAssemblyPath::Approach?Approach:I==FAssemblyPath::Pickup?Empty:I>=FAssemblyPath::Withdraw?Installed:Loaded;
        auto& L=Path.Legs[I];
        if(!ClearLeg(Arm,Scene,L,Why)||!TimeLeg(Arm,In,Path.GripInPart,I,L))
        {Why=FString::Printf(TEXT("leg=%d %s"),I,Why.IsEmpty()?TEXT("grip load/moment"):*Why);return false;}
        const double Seconds=L.Duration/AssemblyRate(In,I);
        Path.EstimatedSeconds+=Seconds;
        if(I>=FAssemblyPath::Lift)Path.EstimatedFromGrip+=Seconds;
    }
    return true;
}
}

bool FactoryAssemblyPathPlanner::PlanHomeAfterWithdrawal(ARobotArm& Arm,USceneComponent& Part,const FTransform& Installed,
    const FTransform& Withdrawn,bool Wheel,FRobotMotionTrajectory& Leg,FString& Why,const FRobotMotionTrajectory* Prior)
{
    FRobotMotionScene Scene;
    Scene.Capture(Arm,&Part,false,nullptr,&Installed);
    if(Wheel)Scene.AddJawEnvelope(Arm,true);
    if(!Scene.PrepareGeometry(true)){Why=TEXT("복귀 구간 충돌 형상 누락");return false;}
    Scene.Contact.Reset();
    if(Prior && Prior->Samples.Num()>1 && Prior->Samples.Last().Num()==6 && Arm.InitialAnglesDegrees.Num()==6 &&
        FVector::Dist(Prior->StartTCP.GetLocation(),Withdrawn.GetLocation())<=1. &&
        Prior->StartTCP.GetRotation().AngularDistance(Withdrawn.GetRotation())<=FMath::DegreesToRadians(1.))
    {
        bool AtHome=true;
        for(int I=0;I<6;++I)AtHome &= FMath::Abs(FMath::RadiansToDegrees(Prior->Samples.Last()[I])-Arm.InitialAnglesDegrees[I])<.05;
        if(AtHome && ClearLeg(Arm,Scene,*Prior,Why)){Leg=*Prior;return true;}
    }
    FJointPose Home=Arm.InitialAnglesDegrees;
    if(Home.Num()!=6){Why=TEXT("대기 관절 자세 누락");return false;}
    for(double& Angle:Home)Angle=FMath::DegreesToRadians(Angle);
    if(!Scene.Clear(Arm,Home,Why)){Why=TEXT("대기 자세 간섭 · ")+Why;return false;}
    // Cartesian withdrawal specifies a tool pose, not a unique elbow and wrist posture.
    // Check the endpoints before spending the search budget on their connecting edges.
    const FJointPose Current=Arm.GetAnglesRadians();
    TArray<FJointPose> Seeds{Current};
    if(Arm.PreferredIKSeedDegrees.Num()==6)
    {
        FJointPose Preferred=Arm.PreferredIKSeedDegrees;
        for(double& Angle:Preferred)Angle=FMath::DegreesToRadians(Angle);
        Seeds.Add(MoveTemp(Preferred));
    }
    for(double Side:{-1.,1.})
    {
        auto& Elbow=Seeds.Add_GetRef(Current);
        Elbow[1]+=Side*.7;Elbow[2]-=Side*1.4;
        auto& Wrist=Seeds.Add_GetRef(Current);
        Wrist[3]+=Side*PI;Wrist[4]*=-1.;Wrist[5]-=Side*PI;
    }
    TArray<FJointPose> Tried;
    for(const auto& Seed:Seeds)
    {
        FJointPose Q;
        if(!Solve(Arm,Withdrawn,Seed,Q))continue;
        if(Tried.ContainsByPredicate([&](const FJointPose& Other)
        {
            for(int I=0;I<6;++I)if(FMath::Abs(Other[I]-Q[I])>.01)return false;
            return true;
        }))continue;
        Tried.Add(Q);
        FString Obstacle;
        if(Scene.Clear(Arm,Q,Obstacle) && ConnectHome(Arm,Scene,Q,Leg,Obstacle))return true;
        if(Why.IsEmpty())Why=Obstacle;
    }
    if(Why.IsEmpty())Why=TEXT("퇴피 끝점 역기구학 실패");
    return false;
}

bool FactoryAssemblyPathPlanner::PlanDepthBypass(ARobotArm& Arm,USceneComponent& Visual,bool Held,bool Wheel,
    const FTransform& Goal,const TArray<double>& End,FRobotMotionTrajectory& Leg,FString& Why)
{
    if(!Arm.ChaosPhysics || !Arm.ChaosPhysics->Ready())return false;
    TArray<double> Start,Velocity;Arm.ChaosPhysics->ReadState(Start,Velocity);
    FRobotMotionScene Scene;Scene.Capture(Arm,&Visual,Held);
    if(Wheel)Scene.AddJawEnvelope(Arm,!Held);
    TArray<double> Q=End;FString Method;
    if(Q.Num()!=6 && !Solve(Arm,Goal,Start,Q))return false;
    if(!Scene.PrepareGeometry(true)||!Connect(Arm,Scene,Start,Q,35.,Leg,Why,Method))return false;
    Leg.SetDuration(Arm.GetDefinitions());Leg.GoalTCP=Goal;
    return Leg.Samples.Num()>1;
}

bool FactoryAssemblyPathPlanner::PlanLiveHome(ARobotArm& Arm,bool Wheel,FRobotMotionTrajectory& Leg,FString& Why)
{
    FRobotMotionScene Scene;
    Scene.Capture(Arm,nullptr,false);
    if(Wheel)Scene.AddJawEnvelope(Arm,true);
    return Scene.PrepareGeometry(true) && ConnectHome(Arm,Scene,Arm.GetAnglesRadians(),Leg,Why);
}

bool FAssemblyPath::Save(const FString& Filename,const FAssemblyPathInput& Input,const FTransform& Base) const
{
    FAssemblyPath Copy=*this;
    auto B=Base,P=Input.Pickup,M=Input.Mount;
    TArray<uint8> Bytes;FMemoryWriter Writer(Bytes);
    auto Key=RecipeKey(Input);
    if(!ArchiveAssemblyPath(Writer,Copy,B,P,M,Key))return false;
    IFileManager::Get().MakeDirectory(*FPaths::GetPath(Filename),true);
    const FString Tmp=Filename+FGuid::NewGuid().ToString(EGuidFormats::Digits)+TEXT(".tmp");
    return FFileHelper::SaveArrayToFile(Bytes,*Tmp)&&IFileManager::Get().Move(*Filename,*Tmp,true);
}

bool FactoryAssemblyPathPlanner::Plan(ARobotArm& Arm,USceneComponent& Visual,const FAssemblyPathInput& In,
    const FString& CacheFile,FAssemblyPath& Best,FString& Failure)
{
    using P=FAssemblyPath;
    TArray<double> Start=Arm.GetAnglesRadians(),Velocity;
    if(Arm.ChaosPhysics&&Arm.ChaosPhysics->Active())Arm.ChaosPhysics->ReadState(Start,Velocity);
    if(Start.Num()!=6||In.Grasps.IsEmpty()||In.CapacityN<=In.MassKg*In.Gravity)
    {Failure=TEXT("invalid arm state or insufficient grip force");return false;}
    FRobotMotionScene Empty,Installed;
    Empty.Capture(Arm,&Visual,false);Empty.AddJawEnvelope(Arm,true);
    auto ApproachScene=Empty;ApproachScene.bGuardApproach=true;Empty.bGuardApproach=false;
    Installed.Capture(Arm,&Visual,false,nullptr,&In.Mount);Installed.AddJawEnvelope(Arm,true);
    if(!Empty.PrepareGeometry(true)||!Installed.PrepareGeometry(true)){Failure=TEXT("CAD geometry unavailable");return false;}
    auto CaptureLoad=[&](const FTransform& Grip,FRobotMotionScene& Loaded)
    {Loaded.Capture(Arm,&Visual,true,&Grip);Loaded.AddJawEnvelope(Arm,false);return Loaded.PrepareGeometry(true);};
    TArray<uint8> Bytes;Best={};
    if(In.CandidateRank==0&&IFileManager::Get().FileSize(*CacheFile)>0 && IFileManager::Get().FileSize(*CacheFile)<4*1024*1024 && FFileHelper::LoadFileToArray(Bytes,*CacheFile))
    {
        FMemoryReader Reader(Bytes);FTransform B,S,M;P Cached;
        const auto Expected=RecipeKey(In);auto Actual=Expected;
        if(ArchiveAssemblyPath(Reader,Cached,B,S,M,Actual)&&Reader.AtEnd()&&B.Equals(Arm.GetActorTransform(),.02)
            &&S.Equals(In.Pickup,.02)&&M.Equals(In.Mount,.02)&&In.Grasps.IsValidIndex(Cached.Selected)
            &&In.Grasps[Cached.Selected].Equals(Cached.GripInPart,.0001))
        {
            auto& First=Cached.Legs[0];
            bool SameStart=First.StartTCP.Equals(FK(Arm,Start),.1);
            for(int32 I=0;I<Actual.Num();++I)SameStart&=FMath::IsNearlyEqual(Actual[I],Expected[I],.0001);
            for(const auto& Leg:Cached.Legs)for(const auto& Q:Leg.Samples)for(int32 I=0;I<6;++I)
                SameStart&=Q[I]>=Arm.GetDefinitions()[I].MinRadians && Q[I]<=Arm.GetDefinitions()[I].MaxRadians;
            const auto& End=Cached.Legs[FAssemblyPath::Home].Samples.Last();
            SameStart &= Arm.InitialAnglesDegrees.Num()==End.Num();
            for(int32 Axis=0;SameStart && Axis<End.Num();++Axis)
                SameStart=FMath::Abs(End[Axis]-FMath::DegreesToRadians(Arm.InitialAnglesDegrees[Axis]))<1.e-5;
            First.Samples[0]=Start;First.StartTCP=FK(Arm,Start);
            FRobotMotionScene Loaded;FString Why;
            if(SameStart&&CaptureLoad(Cached.GripInPart,Loaded)&&Evaluate(Arm,In,Cached,Empty,Loaded,Installed,Why))
            {Cached.bCacheHit=true;Cached.Qualified=1;Cached.TransferMethod=TEXT("revalidated_cache");Best=MoveTemp(Cached);return true;}
        }
    }
    int32 Tested=0;
    TArray<P> Ranked;
    for(int32 G=0;G<In.Grasps.Num();++G)
    {
        const auto Grip=In.Grasps[G];FRobotMotionScene Loaded;
        if(!CaptureLoad(Grip,Loaded)){Failure=TEXT("payload geometry unavailable");return false;}
        const FTransform Pick=Grip*In.Pickup,Mount=Grip*In.Mount;
        const FVector PickNormal=In.Pickup.TransformVectorNoScale(In.Mount.InverseTransformVectorNoScale(In.Outward));
        const auto Before=Offset(Pick,PickNormal*In.PickupClearance+FVector::UpVector*(In.Lift*.55));
        for(int32 Branch=0;Branch<2;++Branch)
        {
            ++Tested;P Trial;Trial.GripInPart=Grip;Trial.Selected=G;Trial.Legs.SetNum(P::Count);
            auto& L=Trial.Legs;
            FString Why;int32 Stage=P::Withdraw;
            auto Generate=[&]()
            {
                auto Seed=Start;
                if(Branch)
                {
                    if(Arm.PreferredIKSeedDegrees.Num()==6)
                    {Seed=Arm.PreferredIKSeedDegrees;for(auto& Q:Seed)Q=FMath::DegreesToRadians(Q);}
                    else
                    {
                        // Solve the alternate elbow posture within this arm's calibrated limits.
                        for(int32 Axis:{1,2,4})Seed[Axis]=FMath::Clamp(-Seed[Axis]+(Axis==2?.65:-.35),
                            Arm.GetDefinitions()[Axis].MinRadians,Arm.GetDefinitions()[Axis].MaxRadians);
                    }
                }
                FJointPose Mounted,ApproachQ;
                if(!Solve(Arm,Mount,Seed,Mounted))return false;
                // Both reverse probes start at exactly this installed joint configuration.
                if(!Cartesian(Arm,Mounted,Offset(Mount,In.Outward*In.Withdrawal),true,L[P::Withdraw])
                    ||!ClearLeg(Arm,Installed,L[P::Withdraw],Why))return false;
                Stage=P::Home;
                if(!ConnectHome(Arm,Installed,L[P::Withdraw].Samples.Last(),L[P::Home],Why))return false;
                Stage=P::Insert;
                if(!Cartesian(Arm,Mounted,Offset(Mount,In.Outward*In.Insertion),true,L[P::Insert])
                    ||!ClearLeg(Arm,Loaded,L[P::Insert],Why))return false;
                Stage=P::Align;
                if(!Cartesian(Arm,L[P::Insert].Samples.Last(),Offset(Mount,In.Outward*In.Entry),false,L[P::Align]))return false;
                Reverse(L[P::Insert]);Reverse(L[P::Align]);
                Stage=P::Approach;
                if(!Solve(Arm,Before,Seed,ApproachQ))return false;
                FString Ignore,Method;
                if(!Connect(Arm,ApproachScene,Start,ApproachQ,In.RadiusM*100.,L[P::Approach],Ignore,Method)){Why=Ignore;return false;}
                Trial.ApproachMethod=Method;Trial.ApproachBlocker=Ignore;
                Stage=P::Pickup;if(!Cartesian(Arm,ApproachQ,Pick,false,L[P::Pickup]))return false;
                Stage=P::Lift;if(!Cartesian(Arm,L[P::Pickup].Samples.Last(),Offset(Pick,FVector::UpVector*In.Lift),false,L[P::Lift]))return false;
                Stage=P::Transfer;
                if(!Connect(Arm,Loaded,L[P::Lift].Samples.Last(),L[P::Align].Samples[0],In.RadiusM*100.,L[P::Transfer],Trial.DirectBlocker,Trial.TransferMethod))
                {Why=Trial.DirectBlocker;return false;}
                return Evaluate(Arm,In,Trial,Empty,Loaded,Installed,Why);
            };
            if(!Generate())
            {
                const FString Detail=FString::Printf(TEXT("grasp=%d branch=%d stage=%d %s"),G,Branch,Stage,Why.IsEmpty()?TEXT("IK"):*Why);
                if(Failure.IsEmpty()||!Why.IsEmpty())Failure=Detail;
                UE_LOG(LogTemp,Display,TEXT("ASSEMBLY_CANDIDATE rejected %s"),*Detail);continue;
            }
            UE_LOG(LogTemp,Display,TEXT("ASSEMBLY_CANDIDATE grasp=%d branch=%d method=%s estimate_s=%.3f direct_block=%s"),
                G,Branch,*Trial.TransferMethod,Trial.EstimatedSeconds,*Trial.DirectBlocker);
            Ranked.Add(MoveTemp(Trial));
            break; // the second seed is a fallback for this grasp.
        }
    }
    Ranked.StableSort([](const P& A,const P& B){return A.EstimatedSeconds<B.EstimatedSeconds;});
    if(!Ranked.IsValidIndex(In.CandidateRank))return false;
    Best=MoveTemp(Ranked[In.CandidateRank]);Best.Candidates=Tested;Best.Qualified=Ranked.Num();
    return true;
}

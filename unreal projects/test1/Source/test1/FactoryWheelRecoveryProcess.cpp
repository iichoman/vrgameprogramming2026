#include "FactoryChaosSimulation.h"
#include "FactoryWheelRecovery.h"
#include "FactorySafetyVisitor.h"
#include "FactoryCabinArm.h"
#include "FactoryPhysicsBody.h"
#include "FactoryPhysicsConstraint.h"
#include "FactoryRuntime.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "DrawDebugHelpers.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "ImageUtils.h"
#include "Serialization/BufferArchive.h"

bool UFactoryChaosSimulation::BeginWheelRecovery(FFactoryChaosJob& Job)
{
    if(Job.Task.PartType!=TEXT("wheel"))return false;
    auto* P=Parts.Find(Job.Task.PartId);
    if(!P||!P->Rigid.IsValid()||P->bMounted||P->Mount||!Job.Robot.IsValid())return false;
    Job.Robot->Halt();Job.Robot->bMotionBlocked=false;Job.Robot->RecoveryEscapeContact.Reset();Job.Robot->ChaosPhysics->SetPayload(nullptr,0.);
    AFactoryPhysicsBody::Release(P->Grip);AFactoryPhysicsBody::Release(P->Supply);
    Job.bCommanded=false;Job.PendingAssembly.Reset();Job.ActiveLaserStep=INDEX_NONE;
    if(Job.WheelReplacementCount>=1)
    {Job.WheelRecoveryPhase=4;Job.WheelRecoveryStatus=TEXT("재이탈 · 해당 로봇 수동 점검 대기");return true;}
    Job.WheelRecoveryPhase=1;Job.WheelRecoverySeconds=Job.WheelRecoveryStable=0;
    const bool Left=Job.Task.Id.EndsWith(TEXT("fl"))||Job.Task.Id.EndsWith(TEXT("rl"));
    Job.RecoveryTarget=Job.Robot->GetTCPWorld();
    Job.RecoveryTarget.AddToTranslation(WheelStation.GetUnitAxis(EAxis::Y)*(Left?-45.:45.)+FVector(0,0,30.));
    Job.WheelRecoveryStatus=TEXT("작업자 진입 전 · 빈 그리퍼 안전 후퇴");
    UE_LOG(LogTemp,Warning,TEXT("WHEEL_LOCAL_STOP product=%s task=%s grip_N=%.2f friction=%.3f"),
        *ProductId.ToString(),*Job.Task.Id,P->Settings.GripN,P->Settings.Friction);
    return true;
}
bool UFactoryChaosSimulation::RecoveryZoneOccupied(const AActor* Arm) const
{
    if(!Arm)return true;
    const auto* Root=LineRoot();
    const auto NearArm=[&](const FVector& Point)
    {
        if(FVector::Dist2D(Point,Arm->GetActorLocation())<RecoverySafetyRadiusCm+50.)return true;
        if(const auto* Robot=Cast<ARobotArm>(Arm))
        {
            if(FVector::Dist2D(Point,Robot->GetTCPWorld().GetLocation())<110.)return true;
            if(Robot->ChaosPhysics)for(const auto& Link:Robot->ChaosPhysics->Links)
                if(Link && Link->Body && FVector::Dist2D(Point,Link->Body->GetComponentLocation())<100.)return true;
        }
        if(const auto* Cabin=Cast<AFactoryCabinArm>(Arm))return Cabin->NearMovingLinks2D(Point);
        return false;
    };
    auto Scan=[&](const UFactoryChaosSimulation* Product)
    {
        for(const auto& Pair:Product->WheelRecoveryMachines)
        {
            const auto* Rig=Pair.Value.Get();if(!IsValid(Rig))continue;
            // Read current positions, rather than declaring safety from a timer/phase.
            if(NearArm(Rig->OperatorPosition())||NearArm(Rig->MachinePosition()))return true;
        }
        return false;
    };
    if(Scan(Root))return true;
    for(const UFactoryChaosSimulation* P:Root->Following)if(Scan(P))return true;
    // Other tagged operator actors can also enter the same safety zone.
    for(auto Actor:Root->SafetyActors)if(Actor.IsValid()&&NearArm(Actor->GetActorLocation()))return true;
    return false;
}
bool UFactoryChaosSimulation::UpdateSafetyHold(FFactoryChaosPart& Part,const AActor& Arm,double Dt)
{
    const bool Occupied=RecoveryZoneOccupied(&Arm);
    if(Occupied!=Part.bSafetyHeld)
    {
        if(Occupied)++Part.SafetyStops;else ++Part.SafetyResumes;
        UE_LOG(LogTemp,Display,TEXT("FACTORY_SAFETY_%s product=%s robot=%s part=%s t=%.3f"),
            Occupied?TEXT("HOLD"):TEXT("RESUME"),*ProductId.ToString(),*Part.SensorRobotId,*Part.Id,Clock);
        Part.bSafetyHeld=Occupied;
    }
    if(Occupied)Part.SafetyHoldSeconds+=Dt;
    return Occupied;
}
void UFactoryChaosSimulation::RefreshSafetyActors()
{
    if(LineRoot()!=this||GetWorld()->GetTimeSeconds()<NextSafetyRefresh)return;
    NextSafetyRefresh=GetWorld()->GetTimeSeconds()+.1;SafetyActors.Reset();
    for(TActorIterator<AActor> It(GetWorld());It;++It)
        if(It->ActorHasTag(TEXT("FactorySafetyPerson"))&&!It->IsA<AFactoryWheelRecovery>())SafetyActors.Add(*It);
}
bool UFactoryChaosSimulation::SupplyRecoveryWheel(FFactoryChaosJob& Job)
{
    auto* P=Parts.Find(Job.Task.PartId);if(!P||!P->Rigid.IsValid())return false;
    auto* Old=P->Rigid.Get();auto* Source=Old->Visual.Get();if(!Source)return false;
    // A distinct stock body is admitted at the existing conveyor inlet. Do not
    // reset/teleport the rejected body or silently reuse its acquired camera frame.
    FActorSpawnParameters Params;Params.Owner=GetOwner();Params.ObjectFlags|=RF_Transient;
    Params.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    AActor* Stock=GetWorld()->SpawnActor<AActor>(Params);if(!Stock)return false;
    RecoveryStockVisuals.Add(Stock);
    auto* Root=NewObject<USceneComponent>(Stock,NAME_None,RF_Transient);Stock->AddInstanceComponent(Root);
    Stock->SetRootComponent(Root);Root->RegisterComponent();
    FTransform Inlet=P->SupplyDatum;Inlet.AddToTranslation(-P->FeedAxis*35.);
    Root->SetWorldTransform(Inlet);
    TArray<USceneComponent*> Tree;Source->GetChildrenComponents(true,Tree);Tree.Add(Source);
    int32 Meshes=0;
    for(auto* C:Tree)if(auto* Original=Cast<UStaticMeshComponent>(C);Original&&Original->GetStaticMesh()&&Original->IsVisible())
    {
        auto* Copy=NewObject<UStaticMeshComponent>(Stock,NAME_None,RF_Transient);Stock->AddInstanceComponent(Copy);
        Copy->SetupAttachment(Root);Copy->SetStaticMesh(Original->GetStaticMesh());
        Copy->SetRelativeTransform(Original->GetComponentTransform().GetRelativeTransform(Source->GetComponentTransform()));
        for(int32 I=0;I<Original->GetNumMaterials();++I)Copy->SetMaterial(I,Original->GetMaterial(I));
        Copy->SetCollisionEnabled(ECollisionEnabled::QueryOnly);Copy->RegisterComponent();++Meshes;
    }
    if(!Meshes)return false;
    auto* NewBody=AddBody(Root,P->Id+TEXT(".replacement.1"),Old->MassKg,AFactoryPhysicsBody::VisibleBounds(Root));
    if(!NewBody)return false;
    Old->BlockingContact.RemoveAll(this);
    P->Rigid=NewBody;P->Vision=FFactoryWristSurvey();P->SampleTime=-1;
    P->AutomaticPath.Reset();P->Verified.Reset();P->Candidate=FFactoryCycleProgram();
    P->GripObservedAt=P->MountedObservedAt=-1;P->CarriedDistanceCm=0;P->bFeedArrived=false;P->FeedIntegral=0;
    // Original calibrated TCP is retained separately from the capture-updated TCP.
    P->TCPInPart=P->RecoveryNominalTCP;
    if(!ConnectFeedRail(*P))return false;
    const FFactoryRobotSettings Nominal;
    for(auto& Pair:Parts)if(Pair.Value.SensorRobotId==Job.Task.RobotId)
    {Pair.Value.Settings.GripN=Nominal.GripN;Pair.Value.Settings.Friction=Nominal.Friction;}
    ++Job.WheelReplacementCount;++P->Replacements;Job.AssemblyPath.Reset();Job.HomePath={};Job.PendingAssembly.Reset();
    Job.PathInput=FAssemblyPathInput();Job.CommandedAssemblyLegs=0;
    Job.PathCache.Empty();Job.ForbiddenPair.Empty();Job.ForbiddenContacts=0;Job.WithdrawalEndInVehicle.Reset();
    Job.Stage=0;Job.bCommanded=false;Job.Elapsed=Job.Stable=0;
    for(auto& Reading:Job.Laser)Reading=FFactoryChaosLaserReading();
    Job.ActiveLaserStep=INDEX_NONE;LastSample=-1;Sample();BodyCount=Bodies.Num()+Robots.Num()*6;
    UE_LOG(LogTemp,Display,TEXT("WHEEL_REPLACEMENT_SUPPLY task=%s rejected=%s replacement=%s mass_kg=%.2f"),
        *Job.Task.Id,*Old->PartId,*NewBody->PartId,NewBody->MassKg);
    return true;
}
void UFactoryChaosSimulation::AdvanceWheelRecovery(FFactoryChaosJob& Job,double Dt)
{
    if(!Job.Robot.IsValid())return;
    Job.WheelRecoverySeconds+=Dt;
    // BeginWheelRecovery latched the measured stop pose once. Reissuing Halt
    // here would follow the moving arm and continually erase servo settling.
    auto* P=Parts.Find(Job.Task.PartId);if(!P||!P->Rigid.IsValid())return;
    if(Job.WheelRecoveryPhase==4)return;
    if(Job.WheelRecoveryPhase==1 || Job.WheelRecoveryPhase==5 || Job.WheelRecoveryPhase==6 || Job.WheelRecoveryPhase==7)
    {
        const bool PreviouslyHeld=P->bSafetyHeld;
        if(UpdateSafetyHold(*P,*Job.Robot.Get(),Dt))
        {
            if(!PreviouslyHeld){Job.Robot->Halt();Job.bCommanded=false;Job.PendingAssembly.Reset();}
            Job.WheelRecoverySeconds-=Dt;
            return;
        }
    }
    if(Job.WheelRecoveryPhase==7)
    {
        // The recovery lift parks the wrist high above the aisle. Return to the
        // recipe's joint configuration before the first taught pickup segment.
        auto& Arm=*Job.Robot.Get();
        auto Stop=[&](const FString& Why)
        {Arm.Halt();Job.WheelRecoveryPhase=4;Job.WheelRecoveryStatus=TEXT("정비 후 원위치 복귀 중지 · ")+Why;};
        if(!Job.bCommanded)
        {
            Arm.SetMotionPart(nullptr,false,true);Arm.FactoryRouteId.Empty();Arm.FactorySpeedFraction=P->Settings.Return;
            if(!Job.PendingAssembly)Job.PendingAssembly=FactoryAssemblyPathPlanner::BeginHome(Arm,true);
            FAssemblyPath Rejoin;FString Reason;
            const auto Result=Job.PendingAssembly->Advance(Rejoin,Reason);
            if(Result==FactoryAssemblyPathPlanner::EProgress::Pending)return;
            Job.PendingAssembly.Reset();
            if(Result==FactoryAssemblyPathPlanner::EProgress::Failed){Stop(Reason);return;}
            const auto& Home=Rejoin.Legs[FAssemblyPath::Home];
            if(!Arm.TryKnownMotion(Home,Home.GoalTCP,false,true)){Stop(Arm.LastStatus);return;}
            Job.bCommanded=true;
        }
        FRobotControlFeedback Feedback;
        if(!Arm.StepControlWithFeedback(Dt,Feedback)){Stop(Arm.LastStatus);return;}
        Job.WheelRecoveryStable=Arm.AtFactoryHome()?Job.WheelRecoveryStable+Dt:0.;
        if(Job.WheelRecoveryStable>=.2)
        {
            Job.WheelRecoveryPhase=0;Job.bCommanded=false;
            Job.WheelRecoveryStatus=TEXT("안전 구역·원위치 확인 · 자동 재가동 · 새 휠 재시도");
            UE_LOG(LogTemp,Display,TEXT("WHEEL_RECOVERY_RESUME task=%s home_confirmed=1"),*Job.Task.Id);
        }
        else if(Job.WheelRecoverySeconds>FMath::Max(60.,Arm.PlannedMotionSeconds*1.2+5.))Stop(TEXT("복귀 시간 초과"));
        return;
    }
    if(Job.WheelRecoveryPhase==5)
    {
        if(!Job.bCommanded)
        {
            // The released wheel can still overlap the empty gripper for a few
            // physics steps. Let it settle before retrying the collision check.
            if(Job.WheelRecoverySeconds-Job.WheelRecoveryStable<.5)return;
            Job.WheelRecoveryStable=Job.WheelRecoverySeconds;
            Job.Robot->RecoveryEscapeContact=P->Rigid->Visual;
            Job.Robot->SetMotionPart(P->Rigid->Visual.Get(),false,true);Job.Robot->FactoryRouteId.Empty();
            const bool Left=Job.Task.Id.EndsWith(TEXT("fl"))||Job.Task.Id.EndsWith(TEXT("rl"));
            Job.RecoveryTarget=Job.Robot->GetTCPWorld();Job.RecoveryTarget.RemoveScaling();
            // Park above the low cart/mast, rather than retracting into its floor aisle.
            Job.RecoveryTarget.AddToTranslation(WheelStation.GetUnitAxis(EAxis::Y)*(Left?-20.:20.)+FVector(0,0,220.));
            // Recovery after a drop is not the calibrated post-mount linear stroke.
            // Use the normal collision-checked empty-arm planner from observed joints.
            if(!Job.Robot->CommandTCPWorld(Job.RecoveryTarget))
            {
                const FString Reason=Job.Robot->LastStatus;
                if(Job.WheelRecoverySeconds>15.)
                {Job.Robot->RecoveryEscapeContact.Reset();Job.Robot->SetMotionPart(nullptr,false,true);Job.WheelRecoveryPhase=4;Job.WheelRecoveryStatus=TEXT("빈팔 후퇴 경로 확보 실패 · 작업자 진입 금지 · ")+Reason;}
                else
                {Job.Robot->Halt();Job.Robot->bMotionBlocked=false;Job.WheelRecoveryStatus=TEXT("낙하 휠 이격 대기 · 빈팔 후퇴 경로 재확인");}
                return;
            }
            Job.bCommanded=true;
        }
        FRobotControlFeedback Feedback;
        if(!Job.Robot->StepControlWithFeedback(Dt,Feedback))
        {
            const FString Reason=Job.Robot->LastStatus;
            if(Reason.StartsWith(TEXT("이동 경로 차단"))&&Job.WheelRecoverySeconds<=15.)
            {Job.Robot->Halt();Job.Robot->bMotionBlocked=false;Job.bCommanded=false;Job.WheelRecoveryStable=Job.WheelRecoverySeconds;Job.WheelRecoveryStatus=TEXT("낙하 휠 이격 대기 · 빈팔 후퇴 경로 재확인");return;}
            Job.Robot->Halt();Job.Robot->RecoveryEscapeContact.Reset();Job.Robot->SetMotionPart(nullptr,false,true);
            Job.WheelRecoveryPhase=4;Job.WheelRecoveryStatus=TEXT("빈팔 후퇴 실패 · 작업자 진입 금지 · ")+Reason;return;
        }
        if(Job.WheelRecoverySeconds>60.)
        {Job.Robot->Halt();Job.Robot->RecoveryEscapeContact.Reset();Job.Robot->SetMotionPart(nullptr,false,true);Job.WheelRecoveryPhase=4;Job.WheelRecoveryStatus=TEXT("빈팔 후퇴 시간 초과 · 작업자 진입 금지");return;}
        if(Job.Robot->IsAtJointTarget(.8))
        {Job.Robot->Halt();Job.Robot->RecoveryEscapeContact.Reset();Job.Robot->SetMotionPart(nullptr,false,true);Job.bCommanded=false;Job.WheelRecoveryPhase=6;Job.WheelRecoverySeconds=Job.WheelRecoveryStable=0.;}
        return;
    }
    TArray<double> Q,V;Job.Robot->ChaosPhysics->ReadState(Q,V);
    bool Held=!V.IsEmpty();for(double Velocity:V)Held&=FMath::Abs(Velocity)<FMath::DegreesToRadians(5.);
    if(Job.WheelRecoveryPhase==1||Job.WheelRecoveryPhase==6)
    {
        Job.WheelRecoveryStable=Held?Job.WheelRecoveryStable+Dt:0.;
        if(Job.WheelRecoveryStable<.6)
        {
            double Peak=0;for(double Velocity:V)Peak=FMath::Max(Peak,FMath::Abs(FMath::RadiansToDegrees(Velocity)));
            Job.WheelRecoveryStatus=FString::Printf(TEXT("정지 자세 수렴 대기 · 최대 관절 속도 %.2f / 5 °/s · 안정 %.2f / 0.60 s"),Peak,Job.WheelRecoveryStable);
            if(Job.WheelRecoverySeconds>15.)
            {Job.WheelRecoveryPhase=4;Job.WheelRecoveryStatus=TEXT("정지 자세 수렴 실패 · 해당 로봇 점검 필요");}
            return;
        }
        if(Job.WheelRecoveryPhase==1)
        {
            const bool AlreadyClear=FVector::Distance(Job.Robot->GetTCPWorld().GetLocation(),P->Rigid->Body->GetComponentLocation())>=120.;
            Job.WheelRecoveryPhase=AlreadyClear?6:5;Job.WheelRecoveryStable=Job.WheelRecoverySeconds=0.;
            Job.WheelRecoveryStatus=AlreadyClear?TEXT("빈팔과 회수 구역 이격 확인"):TEXT("작업자 진입 전 · 빈 그리퍼 안전 후퇴");return;
        }
        const bool Left=Job.Task.Id.EndsWith(TEXT("fl"))||Job.Task.Id.EndsWith(TEXT("rl"));
        const FVector Out=WheelStation.GetUnitAxis(EAxis::Y)*(Left?-1.:1.);
        const FVector Pick=(P->Rigid->ShapeInVisual*P->SupplyDatum).GetLocation();
        const double Floor=Pick.Z-P->Rigid->Body->GetUnscaledBoxExtent().Z-8.;
        FActorSpawnParameters Params;Params.Owner=GetOwner();Params.ObjectFlags|=RF_Transient;
        auto* Rig=GetWorld()->SpawnActor<AFactoryWheelRecovery>(Params);
        if(!Rig||!Rig->Setup(P->Rigid.Get(),Out,Pick+Out*400.,Floor))
        {if(Rig)Rig->Destroy();Job.WheelRecoveryPhase=4;Job.WheelRecoveryStatus=TEXT("회수 장비 생성 실패 · 해당 로봇 점검 대기");return;}
        WheelRecoveryMachines.Add(Job.Task.Id,Rig);Job.WheelRecoveryPhase=2;
    }
    auto* Entry=WheelRecoveryMachines.Find(Job.Task.Id);auto* Rig=Entry?Entry->Get():nullptr;
    if(!Rig)return;
    Rig->Advance(Dt,Held,bRunning);Job.WheelRecoveryStatus=Rig->Description();
    if(Rig->Failed()){Job.WheelRecoveryPhase=4;return;}
    if(Job.WheelRecoveryPhase==2&&Rig->Cleared())
    {
        if(!SupplyRecoveryWheel(Job)){Job.WheelRecoveryPhase=4;Job.WheelRecoveryStatus=TEXT("새 휠 공급 실패 · 해당 로봇 점검 대기");return;}
        Job.WheelRecoveryPhase=3;
    }
    else if(Job.WheelRecoveryPhase==2&&Rig->Phase==8&&Job.WheelRecoverySeconds>90.)
    {Job.WheelRecoveryPhase=4;Job.WheelRecoveryStatus=TEXT("격리 위치 또는 작업자 퇴장 미확인 · 수동 점검 대기");}
    if(Job.WheelRecoveryPhase==3)
    {
        Job.WheelRecoveryStatus=P->bFeedArrived?TEXT("회수·재공급 완료 · 안전 구역 확인 후 자동 재가동 대기"):TEXT("정비 2000 N / 마찰 0.75 · 새 휠 공급 중");
        if(CanResumeWheelRecovery())ResumeWheelRecovery();
    }
    const bool Occupied=RecoveryZoneOccupied(Job.Robot.Get());
    const FVector Center=Job.Robot->GetActorLocation()+FVector(0,0,3.);
    DrawDebugCircle(GetWorld(),Center,RecoverySafetyRadiusCm,48,Occupied?FColor::Red:FColor::Yellow,false,0,0,2.,
        FVector::ForwardVector,FVector::RightVector,false);
    DrawDebugString(GetWorld(),Center+FVector(0,0,160),Job.WheelRecoveryStatus,nullptr,Occupied?FColor::Red:FColor::Yellow,0,true);
}
bool UFactoryChaosSimulation::CanResumeWheelRecovery() const
{
    if(LineRoot()==this)for(const UFactoryChaosSimulation* P:Following)if(P->CanResumeWheelRecovery())return true;
    if(!bRunning)return false;
    for(const auto& J:Jobs)if(J.WheelRecoveryPhase==3&&!RecoveryZoneOccupied(J.Robot.Get()))
        if(const auto* P=Parts.Find(J.Task.PartId);P&&P->bFeedArrived&&P->SampleTime>=0&&Clock-P->SampleTime<=MaxSampleAge
            &&P->Settings.SensorsConnected&&!UFactoryPhysicsConstraint::Broken(P->Supply)
            &&P->Settings.GripN*P->Settings.Friction*(MechanicalGripCapacityN/1500.)>P->Rigid->MassKg*9.81*2.)return true;
    return false;
}
void UFactoryChaosSimulation::ResumeWheelRecovery()
{
    if(LineRoot()==this)for(UFactoryChaosSimulation* P:Following)P->ResumeWheelRecovery();
    if(!bRunning)return;
    for(auto& J:Jobs)if(J.WheelRecoveryPhase==3&&!RecoveryZoneOccupied(J.Robot.Get()))
        if(const auto* P=Parts.Find(J.Task.PartId);P&&P->bFeedArrived&&P->SampleTime>=0&&Clock-P->SampleTime<=MaxSampleAge
            &&P->Settings.SensorsConnected&&!UFactoryPhysicsConstraint::Broken(P->Supply)
            &&P->Settings.GripN*P->Settings.Friction*(MechanicalGripCapacityN/1500.)>P->Rigid->MassKg*9.81*2.)
        {J.WheelRecoveryPhase=7;J.Robot->bMotionBlocked=false;J.bCommanded=false;J.WheelRecoverySeconds=J.WheelRecoveryStable=0.;
            J.WheelRecoveryStatus=TEXT("안전 구역 비움 확인 · 정비 후 빈팔 원위치 복귀");}
}
FString UFactoryChaosSimulation::WheelRecoverySummary() const
{
    FString Text;
    if(LineRoot()==this)for(const UFactoryChaosSimulation* P:Following)Text+=P->WheelRecoverySummary();
    for(const auto& J:Jobs)if(J.WheelRecoveryPhase||J.WheelReplacementCount)
        Text+=FString::Printf(TEXT("%d호차 %s · %s\n"),FMath::Max(1,LineNumber),*Runtime()->ObjectName(J.Task.RobotId),*J.WheelRecoveryStatus);
    return Text;
}
AActor* UFactoryChaosSimulation::FindSafetyVisitArm(const UFactoryChaosSimulation*& Product) const
{
    const auto* Root=LineRoot();Product=nullptr;
    if(IsValid(Root->SafetyVisitor))return nullptr;
    auto Find=[&](const UFactoryChaosSimulation* P)->AActor*
    {
        if(!P || !P->bRunning || !P->Vehicle.IsValid())return nullptr;
        Product=P;
        if(P->LineStage==ELineStage::Cabin && P->ModuleSequence.IsValidIndex(P->ModuleIndex))
            return P->Runtime()->CabinArmFor(P->ModuleSequence[P->ModuleIndex]);
        for(const auto& Job:P->Jobs)
            if(!Job.bComplete && !Job.WheelRecoveryPhase && Job.bCommanded && Job.Robot.IsValid())return Job.Robot.Get();
        return nullptr;
    };
    if(auto* Arm=Find(Root))return Arm;
    for(const UFactoryChaosSimulation* Other:Root->Following)if(auto* Arm=Find(Other))return Arm;
    Product=nullptr;return nullptr;
}
bool UFactoryChaosSimulation::CanCallSafetyWorker() const
{
    const UFactoryChaosSimulation* Product=nullptr;
    return FindSafetyVisitArm(Product)!=nullptr;
}
bool UFactoryChaosSimulation::CallSafetyWorker()
{
    if(LineRoot()!=this)return LineRoot()->CallSafetyWorker();
    const UFactoryChaosSimulation* TargetProduct=nullptr;
    AActor* Arm=FindSafetyVisitArm(TargetProduct);
    if(!Arm)return false;
    FActorSpawnParameters Params;Params.Owner=GetOwner();Params.ObjectFlags|=RF_Transient;
    Params.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    auto* Visitor=GetWorld()->SpawnActor<AFactorySafetyVisitor>(Params);
    const FBox VehicleBounds=TargetProduct->Vehicle.IsValid()?TargetProduct->Vehicle->Body->Bounds.GetBox():FBox(EForceInit::ForceInit);
    TArray<FBox> Others;
    const auto AddVehicle=[&](const UFactoryChaosSimulation* P)
    {if(P!=TargetProduct && P->Vehicle.IsValid())Others.Add(P->Vehicle->Body->Bounds.GetBox());};
    AddVehicle(this);for(const UFactoryChaosSimulation* Other:Following)AddVehicle(Other);
    if(!Visitor||!Visitor->BeginVisit(Arm,RecoverySafetyRadiusCm,VehicleBounds,Others))
    {if(Visitor)Visitor->Destroy();return false;}
    SafetyVisitor=Visitor;NextSafetyRefresh=0.;RefreshSafetyActors();
    UE_LOG(LogTemp,Display,TEXT("FACTORY_SAFETY_WORKER_CALLED robot=%s"),*Arm->GetName());
    return true;
}
FString UFactoryChaosSimulation::SafetyWorkerSummary() const
{
    if(LineRoot()!=this)return LineRoot()->SafetyWorkerSummary();
    return IsValid(SafetyVisitor)?SafetyVisitor->Status():FString();
}
void UFactoryChaosSimulation::ClearWheelRecovery()
{
    if(!bShipped)
    {
        if(IsValid(SafetyVisitor))SafetyVisitor->Destroy();
        SafetyVisitor=nullptr;SafetyActors.Reset();NextSafetyRefresh=0.;
    }
    for(auto& Pair:WheelRecoveryMachines)if(IsValid(Pair.Value))Pair.Value->Destroy();WheelRecoveryMachines.Reset();
    for(auto Actor:RecoveryStockVisuals)if(IsValid(Actor))Actor->Destroy();RecoveryStockVisuals.Reset();
}

void UFactoryChaosSimulation::TickWheelRecoveryCheck(double Dt)
{
    if(TestPhase==99)return;
    if(TestPhase==0)
    {
        Runtime()->ResetCycle();TestPhase=1;
        if(!Start()){TestValues.Add(TEXT("start_failed"),1.);}
        else
        {
            auto* J=Jobs.FindByPredicate([](const auto& Job){return Job.Task.Id==TEXT("wheel_fl");});
            if(J)
            {
                J->Stage=2;auto* P=Parts.Find(J->Task.PartId);
                P->Settings.GripN=80.;P->Settings.Friction=.15;
                TestValues.Add(TEXT("local_stop"),BeginWheelRecovery(*J)&&bRunning&&Failure.IsEmpty()?1.:0.);
                // Recovery must settle a disturbed arm, not just pass on an already stationary one.
                J->Robot->ChaosPhysics->ToolBody()->AddImpulse(FVector(0,100.,0));
            }
        }
        return;
    }
    Dt=FMath::Min(Dt,1./60.);Clock+=Dt;Sample();AdvanceFeeds(Dt);RefreshSafetyActors();
    auto* J=Jobs.FindByPredicate([](const auto& Job){return Job.Task.Id==TEXT("wheel_fl");});
    if(J&&J->WheelRecoveryPhase)
    {
        AdvanceWheelRecovery(*J,Dt);
        if(const auto* Entry=WheelRecoveryMachines.Find(J->Task.Id);Entry&&IsValid(*Entry))
        {
            if(FParse::Param(FCommandLine::Get(),TEXT("FactoryRecoveryVisual"))&&FApp::CanEverRender()
                &&(*Entry)->Phase>=2&&(*Entry)->Phase<=4&&!TestValues.Contains(TEXT("visual_saved")))
            {
                auto* Target=NewObject<UTextureRenderTarget2D>(this);Target->RenderTargetFormat=RTF_RGBA8;
                Target->InitAutoFormat(960,720);Target->UpdateResourceImmediate(true);
                auto* Capture=NewObject<USceneCaptureComponent2D>(GetOwner(),NAME_None,RF_Transient);
                GetOwner()->AddInstanceComponent(Capture);Capture->TextureTarget=Target;
                Capture->CaptureSource=SCS_FinalColorLDR;Capture->bCaptureEveryFrame=false;Capture->bCaptureOnMovement=false;Capture->FOVAngle=55.;
                const FVector Person=(*Entry)->OperatorPosition(),Cart=(*Entry)->MachinePosition();
                const FVector Out=(Person-Cart).GetSafeNormal2D(),Side=FVector::CrossProduct(Out,FVector::UpVector);
                const FVector Focus=(Person+Cart)*.5+FVector(0,0,35.);
                const FVector Camera=Focus-Side*400.+Out*250.+FVector(0,0,200.);
                Capture->SetWorldLocationAndRotation(Camera,(Focus-Camera).Rotation());Capture->RegisterComponent();Capture->CaptureScene();
                FBufferArchive Bytes;
                if(FImageUtils::ExportRenderTarget2DAsPNG(Target,Bytes))
                {FFileHelper::SaveArrayToFile(Bytes,*(FPaths::ProjectSavedDir()/TEXT("FactoryWheelRecoveryPreview.png")));TestValues.Add(TEXT("visual_saved"),1.);}
                Capture->DestroyComponent();
                if(FParse::Param(FCommandLine::Get(),TEXT("FactoryRecoveryVisualOnly")))
                {TestPhase=99;FPlatformMisc::RequestExitWithStatus(false,TestValues.Contains(TEXT("visual_saved"))?0:1);return;}
            }
            TestValues.Add(FString::Printf(TEXT("phase_%d"),(*Entry)->Phase),1.);
            if(RecoveryZoneOccupied(J->Robot.Get()))TestValues.Add(TEXT("occupied_seen"),1.);
        }
    }
    if(J&&J->WheelReplacementCount>0&&J->WheelRecoveryPhase==0&&J->Stage==0
        &&J->WheelRecoveryStatus.Contains(TEXT("자동 재가동"))
        &&!RecoveryZoneOccupied(J->Robot.Get()))
    {
        const auto* P=Parts.Find(J->Task.PartId);
        TestValues.Add(TEXT("clear_and_stock_verified"),P&&P->bFeedArrived&&P->Rigid.IsValid()?1.:0.);
        TestValues.Add(TEXT("resumed"),1.);
    }
    const bool Done=TestValues.Contains(TEXT("resumed"));
    const bool Failed=!Failure.IsEmpty()||!J||(J&&J->WheelRecoveryPhase==4)||Clock>120.;
    if(!Done&&!Failed)return;
    auto Report=MakeShared<FJsonObject>();
    const bool OK=Done&&TestValues.FindRef(TEXT("local_stop"))==1.&&TestValues.FindRef(TEXT("occupied_seen"))==1.
        &&TestValues.FindRef(TEXT("clear_and_stock_verified"))==1.;
    Report->SetBoolField(TEXT("success"),OK);Report->SetNumberField(TEXT("seconds"),Clock);
    Report->SetStringField(TEXT("failure"),Failure);Report->SetStringField(TEXT("recovery"),WheelRecoverySummary());
    auto Evidence=MakeShared<FJsonObject>();for(const auto& Pair:TestValues)Evidence->SetNumberField(Pair.Key,Pair.Value);
    Report->SetObjectField(TEXT("checks"),Evidence);
    FString Json;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json));
    FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/TEXT("FactoryWheelRecoveryReport.json")));
    TestPhase=99;FPlatformMisc::RequestExitWithStatus(false,OK?0:1);
}

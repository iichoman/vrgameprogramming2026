#include "FactoryChaosSimulation.h"
#include "FactoryPhysicsBody.h"
#include "FactoryPhysicsConstraint.h"
#include "FactoryRuntime.h"
#include "FactoryAssemblyEquipment.h"
#include "AutonomousAssemblyLine.h"
#include "WheelAssemblyCell.h"
#include "DoorAssemblyCell.h"
#include "AssemblyPartPhysicsComponent.h"
#include "CamryAssembly.h"
#include "DoorPoseComponent.h"
#include "VehicleProcessTest.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "EngineUtils.h"
#include "UObject/UObjectIterator.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace
{
class FIdealChaosObservationProvider final : public IFactoryChaosObservationProvider
{
public:
    explicit FIdealChaosObservationProvider(UFactoryChaosSimulation* InSimulation):Simulation(InSimulation){}
    FFactoryChaosObservation Observe(const FString& ObjectId,double Now) const override
    {
        FFactoryChaosObservation Result;
        const auto* S=Simulation.Get();
        if(!S)return Result;
        const AFactoryPhysicsBody* Body=nullptr;
        if(ObjectId==TEXT("vehicle_1"))Body=S->Vehicle.Get();
        else if(ObjectId==TEXT("carriage_1"))Body=S->Carriage.Get();
        else if(const auto* Part=S->Parts.Find(ObjectId))Body=Part->Rigid.Get();
        if(!IsValid(Body)||!IsValid(Body->Body)||!Body->HasFiniteState())return Result;
        // The carriage controller's reference is its solver body center;
        // vehicle and part mounting references use their visual/root frames.
        Result.Pose=ObjectId==TEXT("carriage_1")?Body->Body->GetComponentTransform():Body->VisualPose();
        Result.VelocityCmPerSecond=Body->Body->GetPhysicsLinearVelocity();
        Result.SampleTime=Now;Result.Confidence=1;Result.bValid=Result.bDetected=true;
        Result.Source=TEXT("Chaos 실제 상태 / 이상적 가상 센서");
        return Result;
    }
private:
    TWeakObjectPtr<UFactoryChaosSimulation> Simulation;
};
}

UFactoryChaosSimulation::UFactoryChaosSimulation()
{PrimaryComponentTick.bCanEverTick=true;PrimaryComponentTick.TickGroup=TG_PrePhysics;}
AFactoryRuntime* UFactoryChaosSimulation::Runtime() const {return Cast<AFactoryRuntime>(GetOwner());}
AFactoryPhysicsBody* UFactoryChaosSimulation::AddBody(USceneComponent* Root,const FString& Id,double Mass,FBox Bounds)
{
    if(!Root||!Bounds.IsValid)return nullptr;
    ResetVisuals.Add({Root,Root->GetComponentTransform()});
    FActorSpawnParameters P;P.Owner=GetOwner();P.ObjectFlags|=RF_Transient;
    P.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    auto* B=GetWorld()->SpawnActor<AFactoryPhysicsBody>(P);if(!B)return nullptr;
    if(!B->Configure(Root,Id,Mass,Bounds)){B->Destroy();return nullptr;}
    B->EnableDynamics(true); // Create a dynamic solver body before binding constraints.
    Bodies.Add(B);TotalMassKg+=Mass;return B;
}
void UFactoryChaosSimulation::Clear()
{
    bRunning=false;
    ClearWheelLaserVisual();
    for(auto R:Robots)if(R.IsValid()){R->Halt();R->ReleaseChaos();}Robots.Reset();
    for(auto& P:Parts){AFactoryPhysicsBody::Release(P.Value.Grip);AFactoryPhysicsBody::Release(P.Value.Mount);AFactoryPhysicsBody::Release(P.Value.Supply);}Parts.Reset();
    for(auto* J:Connections)if(IsValid(J)){J->BreakConstraint();J->DestroyComponent();}Connections.Reset();
    for(int I=Bodies.Num()-1;I>=0;--I)if(Bodies[I].IsValid())Bodies[I]->Destroy();Bodies.Reset();Vehicle.Reset();Carriage.Reset();
    // Explicit experiment reset only; never used by Stop/Fault or successful assembly.
    for(auto& P:ResetVisuals)if(P.Key.IsValid())P.Key->SetWorldTransform(P.Value,false,nullptr,ETeleportType::TeleportPhysics);
    ResetVisuals.Reset();Jobs.Reset();BodyCount=CompletedTasks=0;Clock=PhaseTime=StableTime=TotalMassKg=0;
    LastSample=VehicleSampleTime=CarriageSampleTime=-1;VehicleObservationSource.Empty();CarriageObservationSource.Empty();Phase=0;Failure.Empty();
}
bool UFactoryChaosSimulation::Prepare()
{
    auto* R=Runtime();auto* L=R?R->TestAssemblyLine.Get():nullptr;auto* W=L?L->WheelCell.Get():nullptr;
    if(!W||!W->Assembly||!W->TransportCarriage){Failure=TEXT("차체 / 운반대 참조 누락");return false;}
    auto* Car=W->Assembly.Get();
    L->SetActorTickEnabled(false);W->SetActorTickEnabled(false);L->DoorCell->SetActorTickEnabled(false);
    if(L->SecondDoorCell)L->SecondDoorCell->SetActorTickEnabled(false);
    // Old force integrators and playback must not run alongside Chaos.
    for(TObjectIterator<UAssemblyPartPhysicsComponent> It;It;++It)if(It->GetWorld()==GetWorld()){It->bActive=false;It->SetComponentTickEnabled(false);}
    WheelStation=L->WheelStationPose();DoorStation=L->VehicleAtWheelStation;DoorStation.AddToTranslation(L->DoorStationOffsetCm);
    // Same lift height at both stations: the carriage moves along a horizontal rail.
    // A vertical lift actuator is not fabricated by teleporting the body between stations.
    DoorStation.SetLocation(FVector(DoorStation.GetLocation().X,DoorStation.GetLocation().Y,WheelStation.GetLocation().Z));
    FBox ChassisBounds(ForceInit);
    for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)if(It->VehicleFrame==Car&&It->ModuleId.ToString().StartsWith(TEXT("Body_")))
        ChassisBounds+=AFactoryPhysicsBody::VisibleBounds(It->GetRootComponent()).TransformBy(It->GetActorTransform().ToMatrixWithScale()*Car->GetActorTransform().ToInverseMatrixWithScale());
    if(!ChassisBounds.IsValid){Failure=TEXT("차체 충돌 프록시 생성용 형상 누락");return false;}
    // Conservative underbody slab, leaving the cabin/door openings hollow.
    const FVector C=ChassisBounds.GetCenter(),E=ChassisBounds.GetExtent();
    const FBox Slab(FVector(C.X-E.X*.85,C.Y-E.Y*.65,ChassisBounds.Min.Z),FVector(C.X+E.X*.85,C.Y+E.Y*.65,ChassisBounds.Min.Z+10));
    Vehicle=AddBody(Car->GetRootComponent(),TEXT("vehicle_1"),ChassisMassKg,Slab);
    // Imported carriage roots carry non-unit scale. Define a physical skid under
    // the chassis, then convert it into that visual root's local coordinates.
    // An arbitrary local box would inherit e.g. 2x8 scale and cover wheel supplies.
    const FBox SkidInVehicle(FVector(C.X-E.X*.65,C.Y-E.Y*.45,ChassisBounds.Min.Z-15),FVector(C.X+E.X*.65,C.Y+E.Y*.45,ChassisBounds.Min.Z-5));
    const FBox SkidInCarriage=SkidInVehicle.TransformBy(Car->GetActorTransform().ToMatrixWithScale()*W->TransportCarriage->GetActorTransform().ToInverseMatrixWithScale());
    Carriage=AddBody(W->TransportCarriage->GetRootComponent(),TEXT("carriage"),CarriageMassKg,SkidInCarriage);
    if(!Vehicle.IsValid()||!Carriage.IsValid())return false;
    Vehicle->Body->SetCollisionObjectType(ECC_GameTraceChannel2);Vehicle->Body->SetCollisionResponseToChannel(ECC_GameTraceChannel2,ECR_Ignore);
    Carriage->Body->SetCollisionObjectType(ECC_GameTraceChannel2);Carriage->Body->SetCollisionResponseToChannel(ECC_GameTraceChannel2,ECR_Ignore);
    RailAxis=(DoorStation.GetLocation()-WheelStation.GetLocation()).GetSafeNormal();if(RailAxis.IsNearlyZero())RailAxis=FVector::ForwardVector;
    auto* Rail=AFactoryPhysicsBody::Connect(GetOwner(),Carriage->Body,nullptr,FTransform(FRotationMatrix::MakeFromX(RailAxis).ToQuat(),Carriage->GetActorLocation()));
    Rail->SetLinearXLimit(LCM_Free,0);Connections.Add(Rail);
    Connections.Add(AFactoryPhysicsBody::Connect(GetOwner(),Vehicle->Body,Carriage->Body,Vehicle->GetActorTransform(),100000,100000));
    for(auto Support:L->GetLiftSupports())if(Support&&Support->IsVisible())
    {
        auto* B=AddBody(Support,Support->GetName(),10,AFactoryPhysicsBody::VisibleBounds(Support));if(!B)continue;
        B->Body->SetCollisionObjectType(ECC_GameTraceChannel2);B->Body->SetCollisionResponseToChannel(ECC_GameTraceChannel2,ECR_Ignore);
        Connections.Add(AFactoryPhysicsBody::Connect(GetOwner(),B->Body,Carriage->Body,B->GetActorTransform(),100000,50000));
    }
    for(auto& Pair:R->Equipment)if(auto* Equipment=Cast<AFactoryAssemblyEquipment>(Pair.Value.Get()))if(auto* Robot=Equipment->GetArm())
    {
        if(!Robot->PrepareChaos()){Failure=TEXT("관절 강체 생성 실패: ")+Pair.Key;return false;}
        Robot->ChaosPhysics->PrimaryComponentTick.AddPrerequisite(this,PrimaryComponentTick);
        Robots.Add(Robot);
    }
    // Wheels and four doors use the same body/task protocol; arbitrary installed
    // modules below use it too, but receive no fabricated assembly operation.
    for(const auto& S:FactoryTasks::Catalog())
    {
        USceneComponent* Root=nullptr;FTransform Mount,TCP;
        double Mass=25;
        if(S.WheelIndex>=0)
        {Root=W->PhysicalPartRoot(S.WheelIndex);Mount=W->GetMountWorld(S.WheelIndex);TCP=S.WheelIndex<2?W->LeftTCPInWheel:W->RightTCPInWheel;
            Mass=W->WheelProperties.IsValidIndex(S.WheelIndex)?W->WheelProperties[S.WheelIndex].MassKg:18;}
        else
        {
            const bool Right=S.Id.EndsWith(TEXT("fr"))||S.Id.EndsWith(TEXT("rr"));const bool Rear=S.Id.EndsWith(TEXT("rl"))||S.Id.EndsWith(TEXT("rr"));
            const int Index=(Right?2:0)+(Rear?1:0);
            if(!L->DoorModules.IsValidIndex(Index)||!L->DoorModules[Index]){Failure=TEXT("문 모듈 누락: ")+S.Id;return false;}
            Root=Rear?L->DoorModules[Index]->GetRootComponent():(Right?Car->GetRightDoor():Car->GetLeftDoor());
            Mount=Rear?L->DoorModules[Index]->ReferencePoseInVehicle*Car->GetActorTransform():Car->GetDoorPoseController(Right?ECamryDoorSide::Right:ECamryDoorSide::Left)->GetReferencePoseInBody()*Car->GetBodyFrame()->GetComponentTransform();
            TCP=Right&&L->SecondDoorCell?L->SecondDoorCell->TCPInDoorCm:L->DoorCell->TCPInDoorCm;
        }
        auto* B=AddBody(Root,TEXT("part_")+S.Id,Mass,AFactoryPhysicsBody::VisibleBounds(Root));
        if(!B){Failure=TEXT("부품 강체 생성 실패: ")+S.Id;return false;}
        B->PrimaryActorTick.AddPrerequisite(Vehicle.Get(),Vehicle->PrimaryActorTick);
        FFactoryChaosPart P;P.Id=TEXT("part_")+S.Id;P.Type=S.PartType;P.Rigid=B;P.TCPInPart=TCP;
        P.MountInVehicle=Mount.GetRelativeTransform(Car->GetActorTransform());
        P.Supply=AFactoryPhysicsBody::Connect(GetOwner(),B->Body,nullptr,B->GetActorTransform());Parts.Add(P.Id,P);
    }
    for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)if(It->VehicleFrame==Car)
    {
        It->SetActorTickEnabled(false);
        const FString Id=It->ModuleId.ToString();
        if(Id.StartsWith(TEXT("Body_"))||Id.StartsWith(TEXT("Wheel_"))||Id.StartsWith(TEXT("Door_")))continue;
        double Mass=10;
        if(Id.Contains(TEXT("Seat")))Mass=25;else if(Id.Contains(TEXT("Engine")))Mass=160;
        else if(Id.Contains(TEXT("Transmission")))Mass=65;else if(Id.Contains(TEXT("Glass"))||Id.Contains(TEXT("Windshield")))Mass=12;
        auto Bounds=AFactoryPhysicsBody::VisibleBounds(It->GetRootComponent());if(!Bounds.IsValid)continue;
        auto* B=AddBody(It->GetRootComponent(),TEXT("module:")+Id,Mass,Bounds);if(!B)continue;
        B->Body->SetCollisionObjectType(ECC_GameTraceChannel2);B->Body->SetCollisionResponseToChannel(ECC_GameTraceChannel2,ECR_Ignore);
        B->PrimaryActorTick.AddPrerequisite(Vehicle.Get(),Vehicle->PrimaryActorTick);
        FFactoryChaosPart P;P.Id=TEXT("module:")+Id;P.Type=Id;P.Rigid=B;P.bMounted=true;
        P.MountInVehicle=It->GetActorTransform().GetRelativeTransform(Car->GetActorTransform());
        P.Mount=AFactoryPhysicsBody::Connect(GetOwner(),B->Body,Vehicle->Body,B->GetActorTransform(),100000,50000);Parts.Add(P.Id,P);
    }
    // Stored CAD is query-only; proxies supply physical collision without duplicate contacts.
    for(auto B:Bodies)B->EnableDynamics(true);
    for(auto Robot:Robots)Robot->ChaosPhysics->ActivatePhysics(true);
    ActualVacuumPressurePa=VacuumPressurePa;
    BodyCount=Bodies.Num()+Robots.Num()*6;CarriageTarget=Carriage->Body->GetComponentLocation()+WheelStation.GetLocation()-Vehicle->VisualPose().GetLocation();
    return true;
}
bool UFactoryChaosSimulation::Start()
{
    auto* R=Runtime();if(!R||!R->CanEdit())return false;
    if(!FMath::IsFinite(ChassisMassKg)||ChassisMassKg<=0||!FMath::IsFinite(CarriageMassKg)||CarriageMassKg<=0
        ||!FMath::IsFinite(MotorForceLimitN)||MotorForceLimitN<=0||!FMath::IsFinite(CruiseSpeedMps)||CruiseSpeedMps<=0
        ||!FMath::IsFinite(VacuumPressurePa)||VacuumPressurePa<0||!FMath::IsFinite(MechanicalGripCapacityN)||MechanicalGripCapacityN<0
        ||!FMath::IsFinite(VacuumLeakPerSecond)||VacuumLeakPerSecond<0
        ||!FMath::IsFinite(SamplePeriod)||SamplePeriod<=0||!FMath::IsFinite(MaxSampleAge)||MaxSampleAge<SamplePeriod)
    {R->Status=TEXT("질량·구동력·파지력·센서 주기 설정이 유효하지 않습니다.");return false;}
    R->CancelEdit();FString Error;if(!R->ValidateRun(Error)){R->Status=Error;return false;}
    if(R->TestAssemblyLine->SelectedIncidentPreset!=0)
    {R->Status=TEXT("이전 사고 시연은 Chaos에 이관되지 않았습니다. 정상 조건을 선택하세요.");return false;}
    Clear();if(!Prepare()){const FString ErrorSaved=Failure;Clear();R->Status=TEXT("Chaos 초기화 실패 · ")+ErrorSaved;return false;}
    for(const auto& T:R->Layout.Tasks)
    {
        auto* E=Cast<AFactoryAssemblyEquipment>(R->Equipment.FindRef(T.RobotId).Get());
        FFactoryChaosJob J;J.Task=T;if(J.Task.PartId.IsEmpty())J.Task.PartId=TEXT("part_")+T.Id;J.Robot=E?E->GetArm():nullptr;
        const auto* Target=Parts.Find(TEXT("part_")+T.Id);
        if(!Target){Clear();R->Status=TEXT("장착 포트 정의 누락: ")+T.Id;return false;}
        J.TargetInVehicle=Target->MountInVehicle;Jobs.Add(J);
    }
    // Snapshot task ports before assigning source parts, so swapped parts cannot
    // overwrite another task's destination. Source part IDs never own the job.
    for(const auto& J:Jobs)if(auto* P=Parts.Find(J.Task.PartId))P->MountInVehicle=J.TargetInVehicle;
    bRunning=true;R->RunState=EFactoryRunState::Transfer;R->SimulationSeconds=0;
    R->Status=TEXT("Chaos · 힘 구동 차체 반입 / 실제 위치·속도 확인");return true;
}
void UFactoryChaosSimulation::Stop()
{
    bRunning=false;ClearWheelLaserVisual();for(auto R:Robots)if(R.IsValid())R->Halt();
    if(Carriage.IsValid())CarriageTarget=Carriage->Body->GetComponentLocation();
    if(auto* R=Runtime()){R->RunState=EFactoryRunState::Stopped;R->Status=TEXT("정지 · 모터 제동/자세 유지 · 중력과 접촉은 계속 계산");}
}
void UFactoryChaosSimulation::Fault(const FString& Reason,const FFactoryChaosJob* Job)
{
    if(Runtime()->RunState==EFactoryRunState::Fault&&!Failure.IsEmpty())return;
    Stop();Failure=Reason;auto* R=Runtime();R->RunState=EFactoryRunState::Fault;
    R->Status=TEXT("Chaos 중단 · ")+Reason;
    FFactoryIssue I;I.Id=TEXT("chaos.failure");I.Summary=TEXT("물리 공정 중단");I.Detail=Reason;
    I.Remedy=TEXT("실제 부품 위치·센서·파지력·로봇 가동범위를 확인하세요. 원인 제거 후 실험을 초기화하세요.");
    if(Job){I.RobotId=Job->Task.RobotId;I.PartId=Job->Task.PartId;I.TaskId=Job->Task.Id;I.Objects={I.RobotId,I.PartId};}
    else I.Objects={TEXT("vehicle_1")};R->Inspection().InteractionIssue=I;
}
bool UFactoryChaosSimulation::Move(FFactoryChaosJob& J,const FTransform& Goal)
{
    if(!J.Robot.IsValid())return false;
    if(!J.bCommanded)
    {
        J.bCommanded=true;
        const bool Accepted=(J.Stage==5||J.Stage==8)?J.Robot->CommandLinearTCPWorld(Goal):J.Robot->CommandTCPWorld(Goal);
        if(!Accepted){Fault(J.Task.Id+TEXT(" · 경로 계획 실패: ")+J.Robot->LastStatus,&J);return false;}
    }
    // A contact-limited pickup need not reach the unloaded joint target. The
    // pickup stage below instead requires actual TCP proximity and low speed.
    if(J.Stage==1)return !J.Robot->IsMotionPlanning();
    return J.Robot->IsAtJointTarget(J.Stage==4?.15:.5);
}
bool UFactoryChaosSimulation::AdvanceWheelLaser(FFactoryChaosJob& J,int32 Step,double Dt)
{
    if(!bEnableFrontLeftLaser||J.Task.Id!=TEXT("wheel_fl"))return true;
    if(J.Laser[Step].bValid)return true;
    auto* Part=Parts.Find(J.Task.PartId);
    if(!Part||!Part->Rigid.IsValid()||!Vehicle.IsValid()||!J.Robot.IsValid())
    {Fault(TEXT("레이저 검사 대상 연결 소실"),&J);return false;}
    const FTransform Predicted=J.TargetInVehicle*MeasuredVehicle;
    const FTransform Actual=J.TargetInVehicle*Vehicle->VisualPose();
    const FVector Out=MeasuredVehicle.TransformVectorNoScale(FVector(0,-1,0));
    if(J.ActiveLaserStep!=Step)
    {
        J.ActiveLaserStep=Step;J.LaserRayIndex=0;J.LaserRayElapsed=0;J.LaserCenterSamples.Reset();
        J.Laser[Step]=FFactoryChaosLaserReading();
        J.LaserAim=Step==2?J.Laser[1].MeasuredCenter:Predicted.GetLocation();
        const FVector Tool=J.Robot->GetTCPWorld().GetLocation();
        J.LaserOrigin=Step==1&&FVector::Dist(Tool,J.LaserAim)>25&&FVector::Dist(Tool,J.LaserAim)<150
            ?Tool:J.LaserAim+Out*60;
        J.Laser[Step].Origin=J.LaserOrigin;
    }
    // During pre-insertion alignment the scanner follows the moving tool.
    // Its ray origin must not remain at the tool's earlier position.
    if(Step==1)
    {
        const FVector Tool=J.Robot->GetTCPWorld().GetLocation();
        if(FVector::Dist(Tool,J.LaserAim)>25&&FVector::Dist(Tool,J.LaserAim)<150)
        {J.LaserOrigin=Tool;J.Laser[Step].Origin=Tool;}
    }
    J.LaserRayElapsed+=Dt;
    if(J.LaserRayElapsed<.25)return false;
    J.LaserRayElapsed=0;
    // Analytic ray against an 8 cm virtual hub/wheel target attached to the
    // current Chaos body. It is a calibrated proxy, not CAD-surface metrology.
    const FVector ActualCenter=Step==2?Part->Rigid->VisualPose().GetLocation():Actual.GetLocation();
    const FVector Right=MeasuredVehicle.TransformVectorNoScale(FVector(1,0,0));
    const double Offset=-3.+1.5*J.LaserRayIndex;
    const FVector Direction=(J.LaserAim+Right*Offset-J.LaserOrigin).GetSafeNormal();
    const FVector Relative=J.LaserOrigin-ActualCenter;
    const double B=FVector::DotProduct(Relative,Direction);
    const double Discriminant=B*B-(Relative.SizeSquared()-64.);
    if(Discriminant>=0)
    {
        const double Root=FMath::Sqrt(Discriminant);
        double Distance=-B-Root;if(Distance<0)Distance=-B+Root;
        if(Distance>=0&&Distance<=1500)
        {
            const FVector Hit=J.LaserOrigin+Direction*Distance;
            J.LaserCenterSamples.Add(Hit-(Hit-ActualCenter).GetSafeNormal()*8.);
            ++J.Laser[Step].HitCount;
        }
    }
    if(++J.LaserRayIndex<5)return false;
    auto& Reading=J.Laser[Step];Reading.SampleTime=Clock;
    Reading.Confidence=double(Reading.HitCount)/5.;
    if(Reading.HitCount>=3)
    {
        for(const FVector& P:J.LaserCenterSamples)Reading.MeasuredCenter+=P;
        Reading.MeasuredCenter/=Reading.HitCount;
        double Squared=0;
        for(const FVector& P:J.LaserCenterSamples)Squared+=FVector::DistSquared(P,Reading.MeasuredCenter);
        Reading.ResidualMm=10*FMath::Sqrt(Squared/Reading.HitCount);
    }
    if(Reading.HitCount<3)Reading.Failure=TEXT("광선 명중 3/5 미만");
    else if(Reading.ResidualMm>1)Reading.Failure=TEXT("측정 잔차 1 mm 초과");
    else if(Step==1&&FVector::Distance(Reading.MeasuredCenter,J.Laser[0].MeasuredCenter)>.5)
        Reading.Failure=TEXT("도착 후 허브 위치 변화 5 mm 초과");
    else if(Step==2&&FVector::Distance(Reading.MeasuredCenter,J.Laser[1].MeasuredCenter)>.5)
        Reading.Failure=TEXT("장착 후 휠 중심 오차 5 mm 초과");
    if(!Reading.Failure.IsEmpty())
    {J.ActiveLaserStep=INDEX_NONE;Fault(TEXT("휠 레이저 검사 실패 · ")+Reading.Failure,&J);return false;}
    Reading.bValid=true;J.ActiveLaserStep=INDEX_NONE;
    return true;
}
void UFactoryChaosSimulation::Sample()
{
    if(!bPublishMeasurements||Clock-LastSample<SamplePeriod)return;
    LastSample=Clock;
    if(!ObservationProvider)ObservationProvider=MakeShared<FIdealChaosObservationProvider>(this);
    const FFactoryChaosObservation VehicleReading=ObservationProvider->Observe(TEXT("vehicle_1"),Clock);
    if(VehicleReading.Fresh(Clock,MaxSampleAge))
    {MeasuredVehicle=VehicleReading.Pose;VehicleSampleTime=VehicleReading.SampleTime;VehicleObservationSource=VehicleReading.Source;}
    const FFactoryChaosObservation CarriageReading=ObservationProvider->Observe(TEXT("carriage_1"),Clock);
    if(CarriageReading.Fresh(Clock,MaxSampleAge))
    {MeasuredCarriage=CarriageReading.Pose;MeasuredCarriageVelocity=CarriageReading.VelocityCmPerSecond;
        CarriageSampleTime=CarriageReading.SampleTime;CarriageObservationSource=CarriageReading.Source;}
    for(auto& Pair:Parts)
    {
        auto& P=Pair.Value;if(!P.Rigid.IsValid())continue;
        const FFactoryChaosObservation Reading=ObservationProvider->Observe(P.Id,Clock);
        if(!Reading.Fresh(Clock,MaxSampleAge))continue;
        P.Measured=Reading.Pose;P.SpeedMps=Reading.VelocityCmPerSecond.Size()/100;
        P.SampleTime=Reading.SampleTime;P.ObservationConfidence=Reading.Confidence;P.ObservationSource=Reading.Source;
        if(VehicleSampleTime>=0&&Clock-VehicleSampleTime<=MaxSampleAge)
        {P.MeasuredTarget=P.MountInVehicle*MeasuredVehicle;
            P.ErrorMm=FVector::Distance(P.Measured.GetLocation(),P.MeasuredTarget.GetLocation())*10;}
    }
}
bool UFactoryChaosSimulation::DriveCarriage(double Dt)
{
    if(!Carriage.IsValid())return false;
    auto* B=Carriage->Body.Get();
    if(VehicleSampleTime<0||CarriageSampleTime<0||Clock-VehicleSampleTime>MaxSampleAge
        ||Clock-CarriageSampleTime>MaxSampleAge)
    {AppliedTransportForceN=0;if(bRunning)Fault(TEXT("차체/운반대 위치 센서 미수신·만료"));return false;}
    const FVector Error=(CarriageTarget-MeasuredCarriage.GetLocation())/100;
    const FVector Axis=RailAxis;
    const double Distance=FVector::DotProduct(Error,Axis),Speed=FVector::DotProduct(MeasuredCarriageVelocity/100,Axis);
    const double Desired=FMath::Clamp(Distance*2.,-CruiseSpeedMps,CruiseSpeedMps);
    double CarriedMass=ChassisMassKg+CarriageMassKg;
    for(const auto& Pair:Parts)if(Pair.Value.Rigid.IsValid()&&IsValid(Pair.Value.Mount)&&!UFactoryPhysicsConstraint::Broken(Pair.Value.Mount))CarriedMass+=Pair.Value.Rigid->MassKg;
    AppliedTransportForceN=FMath::Clamp(CarriedMass*(Desired-Speed)*4.,-MotorForceLimitN,MotorForceLimitN);
    B->AddForce(Axis*(AppliedTransportForceN*100));
    return FMath::Abs(Distance)<.002&&FMath::Abs(Speed)<.005;
}
void UFactoryChaosSimulation::StepJob(FFactoryChaosJob& J,double Dt)
{
    auto* P=Parts.Find(J.Task.PartId);
    if(!P||!P->Rigid.IsValid()||!J.Robot.IsValid()){Fault(TEXT("작업/부품/로봇 연결 소실"),&J);return;}
    J.Robot->SetMotionPart(P->Rigid->Visual.Get(),J.Stage>=2&&J.Stage<=6);
    J.Elapsed+=Dt;
    if(VehicleSampleTime<0||Clock-VehicleSampleTime>MaxSampleAge
        ||P->SampleTime<0||Clock-P->SampleTime>MaxSampleAge)
    {if(J.Elapsed>MaxSampleAge)Fault(TEXT("차체/부품 자세 센서 미수신/만료"),&J);return;}
    if(J.Elapsed>60){Fault(J.Task.Id+TEXT(" · 실제 동작 수렴 시간 초과"),&J);return;}
    const FTransform Mount=J.TargetInVehicle*MeasuredVehicle;
    if(J.Stage>=2&&J.Stage<=6&&UFactoryPhysicsConstraint::Broken(P->Grip)){Fault(TEXT("파지 연결 이상 · 파손 또는 연결점 허용 오차 초과"),&J);return;}
    auto Next=[&](){++J.Stage;J.Elapsed=J.Stable=0;J.bCommanded=false;};
    FTransform Goal=P->TCPInPart*P->Measured;
    FVector Out=MeasuredVehicle.TransformVectorNoScale(FVector(0,J.Task.Id.EndsWith(TEXT("fl"))||J.Task.Id.EndsWith(TEXT("rl"))?-1:1,0));
    if(J.Stage==0)
    {
        AdvanceWheelLaser(J,0,Dt);if(!bRunning)return;
        Goal.AddToTranslation(Out*25+FVector(0,0,20));if(Move(J,Goal))Next();
    }
    else if(J.Stage==1)
    {
        const bool bScanReady=AdvanceWheelLaser(J,0,Dt);if(!bRunning)return;
        if(Move(J,Goal))
        {
            if(!bScanReady){J.Stable=0;return;}
            const auto Actual=J.Robot->GetTCPWorld();
            auto* Tool=J.Robot->ChaosPhysics->ToolBody();
            if(FVector::Distance(Actual.GetLocation(),Goal.GetLocation())>1||Actual.GetRotation().AngularDistance(Goal.GetRotation())>FMath::DegreesToRadians(2.)
                ||Tool->GetPhysicsLinearVelocityAtPoint(Actual.GetLocation()).Size()>2||Tool->GetPhysicsAngularVelocityInRadians().Size()>.05)
            {J.Stable=0;return;}
            J.Stable+=Dt;if(J.Stable<.15)return;
            const double Capacity=P->Type==TEXT("door")?ActualVacuumPressurePa*4*PI*.03*.03:MechanicalGripCapacityN;
            if(Capacity<=0){Fault(TEXT("파지 유지력 없음"),&J);return;}
            if(!P->Rigid->InCaptureRegion(P->TCPInPart,Actual,1,3)){Fault(TEXT("실제 파지 접촉 영역 불일치 · 센서/툴 보정 확인"),&J);return;}
            // Capture the actual contact pose, never snap the workpiece to the tool.
            P->Grip=AFactoryPhysicsBody::Connect(GetOwner(),P->Rigid->Body,J.Robot->ChaosPhysics->ToolBody(),Actual,Capacity,Capacity*.15);
            P->TCPInPart=Actual.GetRelativeTransform(P->Measured);
            J.Robot->ChaosPhysics->SetPayload(P->Rigid->Body,P->Rigid->MassKg);
            AFactoryPhysicsBody::Release(P->Supply);Next();
        }
        else J.Stable=0;
    }
    else if(J.Stage>=2&&J.Stage<=5)
    {
        if(J.Stage==4){AdvanceWheelLaser(J,1,Dt);if(!bRunning)return;}
        if(J.Stage==5&&!AdvanceWheelLaser(J,1,Dt))return;
        if(J.Stage==2){Goal=P->TCPInPart*P->Measured;Goal.AddToTranslation(FVector(0,0,30));}
        else
        {
            Goal=P->TCPInPart*Mount;
            if(J.Stage==3)Goal.AddToTranslation(Out*55+FVector(0,0,20));
            if(J.Stage==4)Goal.AddToTranslation(Out*25);
        }
        if(Move(J,Goal))Next();
    }
    else if(J.Stage==6)
    {
        const double Error=FVector::Distance(P->Measured.GetLocation(),Mount.GetLocation())*10;
        const double Angle=P->Measured.GetRotation().AngularDistance(Mount.GetRotation());
        if(Error>5||Angle>FMath::DegreesToRadians(1.)||P->SpeedMps>.01){J.Stable=0;return;}
        J.Stable+=Dt;if(J.Stable<.3)return;
        if(!P->Rigid->InCaptureRegion(FTransform::Identity,J.TargetInVehicle*Vehicle->VisualPose(),.5,1))
        {Fault(TEXT("실제 체결 인터페이스 불일치 · 연결 생성 차단"),&J);return;}
        P->Mount=AFactoryPhysicsBody::Connect(GetOwner(),P->Rigid->Body,Vehicle->Body,Mount,50000,5000);
        if(!P->Mount){Fault(TEXT("체결 구속 생성 실패"),&J);return;}
        P->Rigid->Body->SetCollisionObjectType(ECC_GameTraceChannel2);P->Rigid->Body->SetCollisionResponseToChannel(ECC_GameTraceChannel2,ECR_Ignore);
        AFactoryPhysicsBody::Release(P->Grip);J.Robot->ChaosPhysics->SetPayload(nullptr,0);Next();
    }
    else if(J.Stage==7)
    {
        if(UFactoryPhysicsConstraint::Broken(P->Mount)){Fault(TEXT("체결 후 연결 소실"),&J);return;}
        if(!AdvanceWheelLaser(J,2,Dt))return;
        const double Error=FVector::Distance(P->Measured.GetLocation(),Mount.GetLocation())*10;
        if(Error>5||P->Measured.GetRotation().AngularDistance(Mount.GetRotation())>FMath::DegreesToRadians(1.)||P->SpeedMps>.02){J.Stable=0;if(J.Elapsed>2)Fault(TEXT("그리퍼 해제 후 장착 자세 유지 실패"),&J);return;}
        J.Stable+=Dt;if(J.Stable>.5){P->bMounted=true;Next();}
    }
    else if(J.Stage==8)
    {
        // Unloading changes elastic/solver deflection. Retract from the actual
        // released tool pose, not the earlier loaded assembly reference.
        Goal=J.Robot->GetTCPWorld();Goal.AddToTranslation(Out*30);
        if(Move(J,Goal)){J.bComplete=true;++CompletedTasks;}
    }
}
void UFactoryChaosSimulation::TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick)
{
    Super::TickComponent(Dt,Type,Tick);
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosTest"))){TickChecks(Dt);return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosCycleTest"))&&TickCycleCheck())return;
    if(!IsPrepared())return;
    Dt=FMath::Min(Dt,UPhysicsSettings::Get()->MaxPhysicsDeltaTime);
    Clock+=Dt;ActualVacuumPressurePa=FMath::Max(0.,ActualVacuumPressurePa-VacuumLeakPerSecond*Dt);
    // Pressure and connection physics continue during Stop/Fault too.
    for(auto& Pair:Parts)if(Pair.Value.Grip&&Pair.Value.Type==TEXT("door"))
    {
        const double Capacity=FMath::Max(.001,ActualVacuumPressurePa*4*PI*.03*.03);
        Pair.Value.Grip->SetLinearBreakable(true,Capacity*100);
        Pair.Value.Grip->SetAngularBreakable(true,Capacity*.15*10000);
    }
    Sample();const bool Docked=DriveCarriage(Dt);
    for(auto B:Bodies)if(!B.IsValid()||!B->HasFiniteState()){Fault(TEXT("물리 상태 무효"));return;}
    for(auto* Connection:Connections)if(UFactoryPhysicsConstraint::Broken(Connection)){Fault(TEXT("차체·운반대·지지대 연결 유지 실패"));return;}
    for(auto& Pair:Parts)if(Pair.Value.bMounted&&UFactoryPhysicsConstraint::Broken(Pair.Value.Mount))
    {Fault(TEXT("장착 모듈 연결 소실 · ")+Pair.Key);return;}
    if(!bRunning)return;
    auto* R=Runtime();R->SimulationSeconds+=Dt;PhaseTime+=Dt;
    if(Phase==0||Phase==2)
    {
        const auto& Station=Phase==0?WheelStation:DoorStation;
        const bool VehicleDocked=FVector::Distance(MeasuredVehicle.GetLocation(),Station.GetLocation())<.2
            &&MeasuredVehicle.GetRotation().AngularDistance(Station.GetRotation())<FMath::DegreesToRadians(.5);
        StableTime=Docked&&VehicleDocked?StableTime+Dt:0;
        if(StableTime>.4){++Phase;PhaseTime=StableTime=0;R->RunState=EFactoryRunState::Approach;}
        else if(PhaseTime>90){Fault(TEXT("차체 도킹 실패 / 위치·속도 미수렴"));return;}
    }
    else
    {
        TSet<ARobotArm*> Busy;bool Done=true;
        for(auto& J:Jobs)
        {
            if((Phase==1)!=(J.Task.PartType==TEXT("wheel"))||J.bComplete)continue;
            Done=false;if(Busy.Contains(J.Robot.Get()))continue;Busy.Add(J.Robot.Get());
            if(!J.Robot.IsValid()||!J.Robot->StepControl(Dt)){Fault(J.Task.Id+TEXT(" · 로봇 제어 실패 · ")+(J.Robot.IsValid()?J.Robot->LastStatus:TEXT("로봇 없음")),&J);return;}
            StepJob(J,Dt);if(!bRunning)return;
        }
        if(Done)
        {
            if(Phase==1){Phase=2;PhaseTime=StableTime=0;CarriageTarget=MeasuredCarriage.GetLocation()+DoorStation.GetLocation()-MeasuredVehicle.GetLocation();R->RunState=EFactoryRunState::Transfer;}
            else {bRunning=false;R->RunState=EFactoryRunState::Complete;R->LastCycleSeconds=R->SimulationSeconds;}
        }
    }
    UpdateWheelLaserVisual();
    R->Status=Summary();
}
bool UFactoryChaosSimulation::PartPose(const FString& Id,FTransform& Pose) const
{const auto* P=Parts.Find(Id);if(!P||!P->Rigid.IsValid())return false;Pose=P->Rigid->VisualPose();return true;}
bool UFactoryChaosSimulation::WheelCloseupTarget(int32 PreferredIndex,int32& WheelIndex,
    FVector& Wheel,FVector& Hub,FQuat& BodyRotation,FString& Stage) const
{
    if(!Vehicle.IsValid())return false;
    const FFactoryChaosJob* Selected=nullptr;
    int BestRank=-1;
    for(const FFactoryChaosJob& J:Jobs)
    {
        if(J.Task.PartType!=TEXT("wheel"))continue;
        const int32 Index=J.Task.Id.EndsWith(TEXT("fl"))?0:J.Task.Id.EndsWith(TEXT("rl"))?1
            :J.Task.Id.EndsWith(TEXT("fr"))?2:J.Task.Id.EndsWith(TEXT("rr"))?3:INDEX_NONE;
        if(Index==INDEX_NONE||PreferredIndex!=INDEX_NONE&&PreferredIndex!=Index)continue;
        const FFactoryChaosPart* P=Parts.Find(J.Task.PartId);
        if(!P||!P->Rigid.IsValid())continue;
        const int Rank=PreferredIndex!=INDEX_NONE?1:(Phase==1&&!J.bComplete
            ?(J.Stage>=4&&J.Stage<=7?3:J.Stage>=1?2:1):0);
        if(!Selected||Rank>BestRank){Selected=&J;BestRank=Rank;WheelIndex=Index;}
    }
    if(!Selected)return false;
    const FFactoryChaosPart* P=Parts.Find(Selected->Task.PartId);
    const FTransform VehiclePose=Vehicle->VisualPose();
    Wheel=P->Rigid->VisualPose().GetLocation();
    Hub=(Selected->TargetInVehicle*VehiclePose).GetLocation();
    BodyRotation=VehiclePose.GetRotation();
    static const TCHAR* Stages[]={TEXT("공급 접근"),TEXT("파지 확인"),TEXT("상승"),TEXT("운반"),
        TEXT("장착 정렬"),TEXT("직선 삽입"),TEXT("안착 검사"),TEXT("연결 유지 검사"),TEXT("툴 복귀")};
    Stage=Selected->bComplete?TEXT("완료"):Phase!=1?TEXT("휠 공정 대기")
        :Stages[FMath::Clamp(Selected->Stage,0,8)];
    return true;
}
bool UFactoryChaosSimulation::ActiveWheelLaserVisual(FVector& Origin,FVector& Center,FQuat& Rotation,float& Progress) const
{
    if(!bEnableFrontLeftLaser||!bRunning||Phase!=1||!Vehicle.IsValid())return false;
    for(const FFactoryChaosJob& J:Jobs)if(J.Task.Id==TEXT("wheel_fl")&&J.ActiveLaserStep!=INDEX_NONE)
    {
        Origin=J.LaserOrigin;Center=J.LaserAim;
        Rotation=Vehicle->VisualPose().GetRotation();
        Progress=FMath::Clamp(float((J.LaserRayIndex+J.LaserRayElapsed/.25)/5.),0.f,1.f);
        return true;
    }
    return false;
}
FString UFactoryChaosSimulation::WheelLaserSummary() const
{
    if(!bEnableFrontLeftLaser)return TEXT("Chaos 왼쪽 앞 휠 레이저: 비활성");
    for(const FFactoryChaosJob& J:Jobs)if(J.Task.Id==TEXT("wheel_fl"))
    {
        static const TCHAR* Names[]={TEXT("차체 도착 허브"),TEXT("삽입 직전 허브"),TEXT("장착 후 휠")};
        FString Out=TEXT("Chaos 왼쪽 앞 휠 · 가상 8 cm 표면 프록시 / 광선 5개");
        for(int I=0;I<3;++I)
        {
            const auto& R=J.Laser[I];
            const TCHAR* State=R.bValid?TEXT("통과"):J.ActiveLaserStep==I?TEXT("측정 중")
                :R.Failure.IsEmpty()?TEXT("대기"):TEXT("실패");
            Out+=FString::Printf(TEXT("\n%s: %s · %d/5 · 잔차 %.2f mm · 시각 %.2f s"),
                Names[I],State,R.HitCount,R.ResidualMm,R.SampleTime);
            if(!R.Failure.IsEmpty())Out+=TEXT(" · ")+R.Failure;
        }
        return Out;
    }
    return TEXT("Chaos 휠 레이저: 작업 연결 대기");
}
FString UFactoryChaosSimulation::Summary() const
{
    FString Out=FString::Printf(TEXT("Chaos 강체 %d개 · 작업 %d/%d · %.2f초\n차체 구동력 %.0f N · 진공 차압 %.0f Pa\n"),BodyCount,CompletedTasks,Jobs.Num(),Clock,AppliedTransportForceN,ActualVacuumPressurePa);
    if(!Failure.IsEmpty())Out+=Failure+TEXT("\n");
    const TCHAR* Stages[]={TEXT("공급 접근"),TEXT("파지 자세 확인"),TEXT("들어 올리기"),TEXT("장착 구역 운반"),TEXT("장착 전 정렬"),TEXT("직선 삽입"),TEXT("안착 검사"),TEXT("연결 유지 검사"),TEXT("툴 복귀")};
    for(const auto& J:Jobs)
    {
        const auto* Spec=FactoryTasks::Find(J.Task.Id);
        Out+=FString::Printf(TEXT("%s · %s · %s\n"),*Runtime()->ObjectName(J.Task.RobotId),Spec?*Spec->Label:*J.Task.Id,J.bComplete?TEXT("연결 유지 확인 완료"):Stages[FMath::Clamp(J.Stage,0,8)]);
    }
    return Out+TEXT("\n체결은 유한 강도 구속 모델입니다. 볼트 축력·접착 경화·응력 품질은 미평가. 물성/충돌 형상은 가정값입니다.");
}
void UFactoryChaosSimulation::PublishInspection()
{
    auto* R=Runtime();if(!R)return;
    auto Publish=[&](FString Id,FString Label,FString Object,FString Unit,double Value,double SampleTime,bool Valid,FString Source)
    {FFactorySensorValue V;V.Id=Id;V.Label=Label;V.ObjectId=Object;V.Unit=Unit;V.Value=Value;V.SampleTime=SampleTime;V.ClockTime=Clock;
        V.MaxAge=Id.Contains(TEXT(".laser."))?1.e9:MaxSampleAge;V.Connected=IsPrepared();V.Valid=Valid;V.Source=MoveTemp(Source);R->Inspection().Publish(V);};
    for(const auto& Pair:Parts)
    {
        const auto& P=Pair.Value;
        const bool Fresh=P.SampleTime>=0&&Clock-P.SampleTime<=MaxSampleAge;
        Publish(P.Id+TEXT(".speed"),TEXT("부품 속도"),P.Id,TEXT("m/s"),P.SpeedMps,P.SampleTime,Fresh,P.ObservationSource);
        Publish(P.Id+TEXT(".pose_error"),TEXT("장착점 위치 오차"),P.Id,TEXT("mm"),P.ErrorMm,P.SampleTime,
            Fresh&&VehicleSampleTime>=0&&Clock-VehicleSampleTime<=MaxSampleAge,P.ObservationSource);
    }
    static const TCHAR* LaserNames[]={TEXT("dock"),TEXT("premount"),TEXT("final")};
    for(const FFactoryChaosJob& J:Jobs)if(J.Task.Id==TEXT("wheel_fl"))
        for(int I=0;I<3;++I)
        {
            const auto& L=J.Laser[I];
            const FString Prefix=FString(TEXT("chaos.wheel_fl.laser."))+LaserNames[I];
            Publish(Prefix+TEXT(".hits"),TEXT("레이저 명중 수"),J.Task.PartId,TEXT("/5"),
                L.HitCount,L.SampleTime,L.bValid,TEXT("Chaos 강체 기반 가상 8 cm 스캔 프록시"));
            Publish(Prefix+TEXT(".residual_mm"),TEXT("레이저 중심 잔차"),J.Task.PartId,TEXT("mm"),
                L.ResidualMm,L.SampleTime,L.bValid,TEXT("Chaos 강체 기반 가상 8 cm 스캔 프록시"));
        }
    Publish(TEXT("chaos.vehicle.pose_age"),TEXT("차체 자세 관측 나이"),TEXT("vehicle_1"),TEXT("s"),
        VehicleSampleTime>=0?Clock-VehicleSampleTime:0,VehicleSampleTime,VehicleSampleTime>=0,VehicleObservationSource);
    Publish(TEXT("chaos.carriage.pose_age"),TEXT("운반대 자세 관측 나이"),TEXT("carriage_1"),TEXT("s"),
        CarriageSampleTime>=0?Clock-CarriageSampleTime:0,CarriageSampleTime,CarriageSampleTime>=0,CarriageObservationSource);
    Publish(TEXT("chaos.transport"),TEXT("차체 모터 적용 힘"),TEXT("vehicle_1"),TEXT("N"),AppliedTransportForceN,Clock,IsPrepared(),TEXT("Chaos 모터 명령"));
    Publish(TEXT("chaos.vacuum"),TEXT("흡착 차압 · 누설 모델"),TEXT("vehicle_1"),TEXT("Pa"),ActualVacuumPressurePa,Clock,IsPrepared(),TEXT("Chaos 진공 모델"));
}
void UFactoryChaosSimulation::EndPlay(const EEndPlayReason::Type Reason){Clear();Super::EndPlay(Reason);}

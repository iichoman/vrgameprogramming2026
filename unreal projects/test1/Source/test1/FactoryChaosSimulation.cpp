#include "FactoryChaosSimulation.h"
#include "FactoryPhysicsBody.h"
#include "FactoryExperimentSettings.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "FactoryPhysicsConstraint.h"
#include "FactoryRuntime.h"
#include "FactoryAssemblyEquipment.h"
#include "AutonomousAssemblyLine.h"
#include "WheelAssemblyCell.h"
#include "DoorAssemblyCell.h"
#include "AssemblyPartPhysicsComponent.h"
#include "CamryAssembly.h"
#include "DoorPoseComponent.h"
#include "FactoryCabinArm.h"
#include "FactoryDoorPort.h"
#include "FactoryDoorHinge.h"
#include "VehicleProcessTest.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "Physics/Experimental/PhysInterface_Chaos.h"
#include "Chaos/ChaosEngineInterface.h"
#include "Chaos/PBDRigidsEvolutionGBF.h"
#include "PBDRigidsSolver.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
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
FString ModuleDisplayName(const FString& Id)
{
    static const TMap<FString,FString> Names={
        {TEXT("module:Seat_Rear_Row"),TEXT("후석 전체 세트")},
        {TEXT("module:Seat_Front_Row"),TEXT("전석 좌우 세트")},
        {TEXT("module:Seat_Rear_Bolster_L"),TEXT("뒷좌석 왼쪽 옆받침")},
        {TEXT("module:Seat_Rear_Bolster_R"),TEXT("뒷좌석 오른쪽 옆받침")},
        {TEXT("module:Seat_Rear_Back_L"),TEXT("뒷좌석 왼쪽 등받이")},
        {TEXT("module:Seat_Rear_Back_R"),TEXT("뒷좌석 오른쪽 등받이")},
        {TEXT("module:Seat_Rear_Cushion"),TEXT("뒷좌석 방석")},
        {TEXT("module:Seat_Front_L"),TEXT("왼쪽 앞좌석")},
        {TEXT("module:Seat_Front_R"),TEXT("오른쪽 앞좌석")},
        {TEXT("module:Windshield"),TEXT("앞유리")},
        {TEXT("module:RearGlass"),TEXT("뒷유리")}};
    if(const auto* Found=Names.Find(Id))return *Found;
    return Id;
}
}

UFactoryChaosSimulation::UFactoryChaosSimulation()
{PrimaryComponentTick.bCanEverTick=true;PrimaryComponentTick.TickGroup=TG_PrePhysics;}
AFactoryRuntime* UFactoryChaosSimulation::Runtime() const {return Cast<AFactoryRuntime>(GetOwner());}
AFactoryPhysicsBody* UFactoryChaosSimulation::AddBody(USceneComponent* Root,const FString& Id,double Mass,FBox Bounds)
{
    if(!Root||!Bounds.IsValid)return nullptr;
    if(!ResetVisuals.ContainsByPredicate([&](const auto& Saved){return Saved.Key.Get()==Root;}))
        ResetVisuals.Add({Root,Root->GetComponentTransform()});
    FActorSpawnParameters P;P.Owner=GetOwner();P.ObjectFlags|=RF_Transient;
    P.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    auto* B=GetWorld()->SpawnActor<AFactoryPhysicsBody>(P);if(!B)return nullptr;
    if(!B->Configure(Root,Id,Mass,Bounds)){B->Destroy();return nullptr;}
    B->Material->Friction=ContactFriction;
    B->Material->Restitution=ContactRestitution;
    B->Body->SetPhysMaterialOverride(B->Material);
    B->EnableDynamics(true); // Create a dynamic solver body before binding constraints.
    Bodies.Add(B);TotalMassKg+=Mass;return B;
}
// Only bodies mounted on this specific product share the welded-assembly
// collision exclusion. Supplies, robot arms and every other product still collide.
void UFactoryChaosSimulation::RegisterInstalledBody(AFactoryPhysicsBody* NewBody)
{
    if(!IsValid(NewBody)||InstalledBodies.Contains(NewBody))return;
    if(bUsesMountedChannel)
    {
        NewBody->Body->SetCollisionObjectType(ECC_GameTraceChannel2);
        NewBody->Body->SetCollisionResponseToChannel(ECC_GameTraceChannel2,ECR_Ignore);
        InstalledBodies.Add(NewBody);
        return;
    }
    auto* Instance=NewBody->Body->GetBodyInstance();
    if(!Instance||!Instance->IsValidBodyInstance())return;
    TArray<FPhysicsActorHandle> Partners;
    for(auto Member:InstalledBodies)
        if(Member.IsValid())
            if(auto* Other=Member->Body->GetBodyInstance();Other&&Other->IsValidBodyInstance())
                Partners.Add(Other->GetPhysicsActorHandle());
    if(!Partners.IsEmpty())
    {
        const auto Handle=Instance->GetPhysicsActorHandle();
        FPhysicsCommand::ExecuteWrite(Handle,[&](const FPhysicsActorHandle& Locked)
        {
            TMap<FPhysicsActorHandle,TArray<FPhysicsActorHandle>> PairMap;
            PairMap.Add(Locked,MoveTemp(Partners));
            FChaosEngineInterface::AddDisabledCollisionsFor_AssumesLocked(PairMap);
        });
    }
    InstalledBodies.Add(NewBody);
}
void UFactoryChaosSimulation::UnregisterInstalledBody(AFactoryPhysicsBody* Detached)
{
    if(!IsValid(Detached)||InstalledBodies.Remove(Detached)==0)return;
    if(bUsesMountedChannel)
    {
        // All factory product bodies enter as PhysicsActor with the installed channel blocking.
        Detached->Body->SetCollisionResponseToChannel(ECC_GameTraceChannel2,ECR_Block);
        Detached->Body->SetCollisionObjectType(ECC_PhysicsBody);
        return;
    }
    const auto* Instance=Detached->Body->GetBodyInstance();
    if(!Instance||!Instance->IsValidBodyInstance())return;
    const auto Handle=Instance->GetPhysicsActorHandle();
    auto* Solver=Handle->GetSolver<Chaos::FPhysicsSolver>();
    if(!Solver)return;
    const auto Id=Handle->GetGameThreadAPI().UniqueIdx();
    TArray<Chaos::FUniqueIdx> Partners;
    for(const auto& Member:InstalledBodies)
        if(Member.IsValid())
            if(const auto* Other=Member->Body->GetBodyInstance();Other&&Other->IsValidBodyInstance())
                Partners.Add(Other->GetPhysicsActorHandle()->GetGameThreadAPI().UniqueIdx());
    // Release both directions of each owned ignore-pair. Other constraints between
    // those particles hold their own reference counts in Chaos.
    Solver->EnqueueCommandImmediate([Solver,Id,Partners=MoveTemp(Partners)]()
    {
        if(auto* A=Solver->GetParticleProxy_PT(Id))
        {
            auto& Manager=Solver->GetEvolution()->GetBroadPhase().GetIgnoreCollisionManager();
            for(const auto& Other:Partners)
                if(auto* B=Solver->GetParticleProxy_PT(Other))
                    Manager.RemoveIgnoreCollisions(A->GetHandle_LowLevel(),B->GetHandle_LowLevel());
        }
    });
}
void UFactoryChaosSimulation::ClearInstalledPairs()
{
    if(bUsesMountedChannel){InstalledBodies.Reset();bUsesMountedChannel=false;return;}
    TArray<FPhysicsActorHandle> Handles;
    for(auto Member:InstalledBodies)
        if(Member.IsValid())
            if(auto* Other=Member->Body->GetBodyInstance();Other&&Other->IsValidBodyInstance())
                Handles.Add(Other->GetPhysicsActorHandle());
    if(!Handles.IsEmpty())
    {
        const auto Handle=Handles[0];
        FPhysicsCommand::ExecuteWrite(Handle,[&](const FPhysicsActorHandle&)
        { FChaosEngineInterface::RemoveDisabledCollisionsFor_AssumesLocked(Handles); });
    }
    InstalledBodies.Reset();
}
void UFactoryChaosSimulation::Clear()
{
    if(bRunning)FinishExperimentRun(TEXT("편집 복귀"));
    FailureTask.Empty();FailureEvidence.Empty();FailureStage=INDEX_NONE;
    SensorDemoMode=0;SensorDemoStarted=SensorReceivedSample=SensorReceivedAt=-1;PendingObservations.Reset();
    ActiveExperimentRun=INDEX_NONE;
    for(auto Bed:TransferBeds)if(Bed.IsValid())Bed->DestroyComponent();
    TransferBeds.Reset();
    bRunning=false;
    ClearWheelLaserVisual();
    ClearDoorLaserScan();
    ClearInstalledPairs();
    SeatHandler.Clear();GlassHandler.Clear();GroupStart.Reset();GroupEnd.Reset(); ModuleSequence.Reset(); ModuleIndex=0;ProductId.Invalidate();
    for(auto R:Robots)if(R.IsValid()){R->Halt();R->ReleaseChaos();}Robots.Reset();
    for(auto& P:Parts){AFactoryPhysicsBody::Release(P.Value.Grip);AFactoryPhysicsBody::Release(P.Value.Mount);AFactoryPhysicsBody::Release(P.Value.Supply);}Parts.Reset();
    for(auto* J:Connections)if(IsValid(J)){J->BreakConstraint();J->DestroyComponent();}Connections.Reset();
    for(int I=Bodies.Num()-1;I>=0;--I)if(Bodies[I].IsValid())Bodies[I]->Destroy();Bodies.Reset();Vehicle.Reset();Carriage.Reset();
    // Explicit experiment reset only; never used by Stop/Fault or successful assembly.
    for(auto& P:ResetVisuals)if(P.Key.IsValid())P.Key->SetWorldTransform(P.Value,false,nullptr,ETeleportType::TeleportPhysics);
    FrontRow.Reset();RearRow.Reset();RearSeatParts.Reset();
    FrontSeatAttachments.Reset();
    ResetVisuals.Reset();Jobs.Reset();BodyCount=CompletedTasks=0;Clock=PhaseTime=StableTime=TotalMassKg=0;LastSample=-1;LineStage=ELineStage::DockWheels;Failure.Empty();
    VehicleSampleTime=CarriageSampleTime=-1;VehicleObservationSource.Empty();CarriageObservationSource.Empty();
}
bool UFactoryChaosSimulation::Prepare()
{
    auto* R=Runtime();auto* L=R?R->TestAssemblyLine.Get():nullptr;auto* W=L?L->WheelCell.Get():nullptr;
    if(!W||!W->Assembly||!W->TransportCarriage||!L->DoorCell){Failure=TEXT("차체 / 운반대 / 도어 셀 참조 누락");return false;}
    auto* Car=W->Assembly.Get();
    // The configured channel accelerates the first product in each world.
    // Other products block that channel and filter only their own rigid pairs.
    bUsesMountedChannel=true;
    for(TObjectIterator<UFactoryChaosSimulation> It;It;++It)
        if(*It!=this&&It->GetWorld()==GetWorld()&&It->bUsesMountedChannel){bUsesMountedChannel=false;break;}
    L->SetActorTickEnabled(false);W->SetActorTickEnabled(false);L->DoorCell->SetActorTickEnabled(false);
    if(L->SecondDoorCell)L->SecondDoorCell->SetActorTickEnabled(false);
    // Old force integrators and playback must not run alongside Chaos.
    for(TObjectIterator<UAssemblyPartPhysicsComponent> It;It;++It)
    {
        if(It->GetWorld()!=GetWorld())continue;
        const auto* Owner=It->GetOwner();
        const auto* Module=Cast<AVehicleProcessModule>(Owner);
        if(Owner==Car||(Module&&Module->VehicleFrame==Car))
        {It->bActive=false;It->SetComponentTickEnabled(false);}
    }
    WheelStation=L->WheelStationPose();DoorStation=L->VehicleAtWheelStation;DoorStation.AddToTranslation(L->DoorStationOffsetCm);
    // Same lift height at both stations: the carriage moves along a horizontal rail.
    // A vertical lift actuator is not fabricated by teleporting the body between stations.
    DoorStation.SetLocation(FVector(DoorStation.GetLocation().X,DoorStation.GetLocation().Y,WheelStation.GetLocation().Z));
    if(R->bDoorOnlyPreview)
    {
        // Place the experiment's visual inputs before creating any solver bodies
        // or constraint frames. Moving constrained bodies afterwards breaks anchors.
        TArray<USceneComponent*> Inputs;
        TArray<TPair<USceneComponent*,FTransform>> DoorSupplies;
        for(int32 Index=0;Index<4;++Index)
        {
            USceneComponent* Door=Index==0?Car->GetLeftDoor():Index==2?Car->GetRightDoor():
                L->DoorModules.IsValidIndex(Index)&&L->DoorModules[Index]?L->DoorModules[Index]->GetRootComponent():nullptr;
            if(Door)DoorSupplies.Add({Door,Door->GetComponentTransform()});
        }
        Inputs.Add(Car->GetRootComponent());Inputs.Add(W->TransportCarriage->GetRootComponent());
        for(auto Support:L->GetLiftSupports())if(Support)Inputs.AddUnique(Support);
        for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)
            if(It->VehicleFrame==Car)Inputs.AddUnique(It->GetRootComponent());
        for(auto* Input:Inputs)if(Input)ResetVisuals.Add({Input,Input->GetComponentTransform()});
        const FVector Offset=DoorStation.GetLocation()-Car->GetActorLocation();
        for(const auto& Saved:ResetVisuals)if(Saved.Key.IsValid())
        {FTransform Pose=Saved.Value;Pose.AddToTranslation(Offset);Saved.Key->SetWorldTransform(Pose,false,nullptr,ETeleportType::TeleportPhysics);}
        // Front doors are children of the vehicle, rear doors are separate
        // modules. Both must remain at their original supply poses.
        for(const auto& Supply:DoorSupplies)
            Supply.Key->SetWorldTransform(Supply.Value,false,nullptr,ETeleportType::TeleportPhysics);
    }
    if(!FrontSeatAttachments.Build(Car,Failure))return false;
    FBox ChassisBounds(ForceInit);
    for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)if(It->VehicleFrame==Car&&It->ModuleId.ToString().StartsWith(TEXT("Body_")))
        ChassisBounds+=AFactoryPhysicsBody::VisibleBounds(It->GetRootComponent()).TransformBy(It->GetActorTransform().ToMatrixWithScale()*Car->GetActorTransform().ToInverseMatrixWithScale());
    if(!ChassisBounds.IsValid){Failure=TEXT("차체 충돌 프록시 생성용 형상 누락");return false;}
    CabinDock=WheelStation;
    CabinDock.SetTranslation((WheelStation.GetTranslation()+DoorStation.GetTranslation())*.5);
    AVehicleProcessModule* RearSeat=nullptr;
    for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)
        if(It->VehicleFrame==Car&&It->ModuleId==TEXT("Seat_Rear")){RearSeat=*It;break;}
    if(!RearSeatParts.Build(RearSeat,Failure))return false;
    FString Cases;
    const bool RowExperiment=FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest"))
        && (FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleCase="),Cases,false)
            || FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleCases="),Cases,false)) && Cases.Contains(TEXT("_Row"));
    if(RowExperiment)
    {
        if(!RearRow.Build(Car,false,Failure)||!FrontRow.Build(Car,true,Failure))return false;
        ModuleSequence.Append({TEXT("module:Seat_Front_Row"),TEXT("module:Seat_Rear_Row")});
    }
    else
    {
        ModuleSequence.Append({TEXT("module:Seat_Front_L"),TEXT("module:Seat_Front_R")});
        RearSeatParts.Jobs(ModuleSequence);
    }
    ModuleSequence.Append({TEXT("module:Windshield"),TEXT("module:RearGlass")});
    if(!RowExperiment)
    {
        ModuleSequence.Reset();
        for(bool Glass:{false,true})
        {
            const auto* Equipment=Glass?R->GlassArm.Get():R->SeatArm.Get();
            const auto* Item=Equipment?R->Layout.Find(Equipment->ItemId):nullptr;
            if(!Item){Failure=Glass?TEXT("유리 로봇 누락"):TEXT("시트 로봇 누락");return false;}
            const auto Required=FFactoryModuleStation::DefaultPorts(Glass);
            const auto& Ports=Item->Robot.CabinPorts.IsSet()?Item->Robot.CabinPorts.GetValue():Required;
            if(Ports.Num()!=Required.Num()||Required.ContainsByPredicate([&](const auto& P){return !Ports.Contains(P);}))
            {Failure=Item->DisplayName()+TEXT(" · 작업 부품 또는 장착점 미할당");return false;}
            if(!Glass&&(!Ports[0].Contains(TEXT("Seat_Front"))||!Ports[1].Contains(TEXT("Seat_Front"))))
            {Failure=TEXT("좌·우 앞좌석을 후석보다 먼저 할당하세요.");return false;}
            ModuleSequence.Append(Ports);
        }
    }
    const FVector C=ChassisBounds.GetCenter(),E=ChassisBounds.GetExtent();
    const double BareBodyMass=ChassisMassKg-FFactoryFrontSeatAttachments::LeftPatchKg-FFactoryFrontSeatAttachments::RightPatchKg;
    Vehicle=AddBody(Car->GetRootComponent(),TEXT("vehicle_1"),BareBodyMass,ChassisBounds);
    // Imported carriage roots carry non-unit scale. Define a physical skid under
    // the chassis, then convert it into that visual root's local coordinates.
    // An arbitrary local box would inherit e.g. 2x8 scale and cover wheel supplies.
    const FBox SkidInVehicle(FVector(C.X-E.X*.65,C.Y-E.Y*.45,ChassisBounds.Min.Z-15),FVector(C.X+E.X*.65,C.Y+E.Y*.45,ChassisBounds.Min.Z-5));
    const FBox SkidInCarriage=SkidInVehicle.TransformBy(Car->GetActorTransform().ToMatrixWithScale()*W->TransportCarriage->GetActorTransform().ToInverseMatrixWithScale());
    Carriage=AddBody(W->TransportCarriage->GetRootComponent(),TEXT("carriage"),CarriageMassKg,SkidInCarriage);
    if(!Vehicle.IsValid()||!Carriage.IsValid()){Failure=TEXT("차체 또는 운반대 강체 생성 실패");return false;}
    RegisterInstalledBody(Vehicle.Get());
    RegisterInstalledBody(Carriage.Get());
    RailAxis=(DoorStation.GetLocation()-WheelStation.GetLocation()).GetSafeNormal();if(RailAxis.IsNearlyZero())RailAxis=FVector::ForwardVector;
    FVector RailEnd=DoorStation.GetLocation();RailEnd.Z=Carriage->Body->Bounds.GetBox().Min.Z-4.;
    AddTransferBed(RailEnd,RailEnd+RailAxis*350.,75.);
    auto* Rail=AFactoryPhysicsBody::Connect(GetOwner(),Carriage->Body,nullptr,FTransform(FRotationMatrix::MakeFromX(RailAxis).ToQuat(),Carriage->GetActorLocation()));
    Rail->SetLinearXLimit(LCM_Free,0);Connections.Add(Rail);
    Connections.Add(AFactoryPhysicsBody::Connect(GetOwner(),Vehicle->Body,Carriage->Body,Vehicle->GetActorTransform(),100000,100000));
    for(auto Support:L->GetLiftSupports())if(Support&&Support->IsVisible())
    {
        auto* B=AddBody(Support,Support->GetName(),10,AFactoryPhysicsBody::VisibleBounds(Support));if(!B)continue;
        RegisterInstalledBody(B);
        Connections.Add(AFactoryPhysicsBody::Connect(GetOwner(),B->Body,Carriage->Body,B->GetActorTransform(),100000,50000));
    }
    for(auto& Pair:R->Equipment)if(auto* Equipment=Cast<AFactoryAssemblyEquipment>(Pair.Value.Get()))if(auto* Robot=Equipment->GetArm())
    {
        if(R->bDoorOnlyPreview&&!R->Layout.Tasks.ContainsByPredicate([&](const FFactoryTask& Task)
            {return Task.PartType==TEXT("door")&&Task.RobotId==Pair.Key;}))continue;
        if(!Robot->PrepareChaos()){Failure=TEXT("관절 강체 생성 실패: ")+Pair.Key;return false;}
        Robot->ChaosPhysics->PrimaryComponentTick.AddPrerequisite(this,PrimaryComponentTick);
        Robots.Add(Robot);
    }
    // Wheels and four doors use the same body/task protocol; arbitrary installed
    // modules below use it too, but receive no fabricated assembly operation.
    for(const auto& S:FactoryTasks::Catalog())
    {
        if(R->bDoorOnlyPreview&&S.WheelIndex>=0)continue;
        USceneComponent* Root=nullptr;FTransform Mount,TCP,DoorHinge=FTransform::Identity;
        double Mass=25;
        if(S.WheelIndex>=0)
        {Root=W->PhysicalPartRoot(S.WheelIndex);Mount=W->GetMountWorld(S.WheelIndex);TCP=S.WheelIndex<2?W->LeftTCPInWheel:W->RightTCPInWheel;
            Mass=W->WheelProperties.IsValidIndex(S.WheelIndex)?W->WheelProperties[S.WheelIndex].MassKg:FWheelContactProperties().MassKg;}
        else
        {
            const bool Right=S.Id.EndsWith(TEXT("fr"))||S.Id.EndsWith(TEXT("rr"));const bool Rear=S.Id.EndsWith(TEXT("rl"))||S.Id.EndsWith(TEXT("rr"));
            const int Index=(Right?2:0)+(Rear?1:0);
            // 2012 Camry v5a represented shells/solids, including the side
            // window and trim owned by each door (audit_rear_seat_mass.py).
            constexpr double DoorGeometryKg[]={29.6569,25.5242,29.6570,25.4874};
            Mass=DoorGeometryKg[Index];
            if(!L->DoorModules.IsValidIndex(Index)||!L->DoorModules[Index]){Failure=TEXT("문 모듈 누락: ")+S.Id;return false;}
            Root=Rear?L->DoorModules[Index]->GetRootComponent():(Right?Car->GetRightDoor():Car->GetLeftDoor());
            Mount=Rear?L->DoorModules[Index]->ReferencePoseInVehicle*Car->GetActorTransform():Car->GetDoorPoseController(Right?ECamryDoorSide::Right:ECamryDoorSide::Left)->GetReferencePoseInBody()*Car->GetBodyFrame()->GetComponentTransform();
            DoorHinge=FactoryDoorHinge::AxisInPart(Right,Rear,L->DoorModules[Index]->ReferencePoseInVehicle*Car->GetActorTransform(),Mount);
            const auto* Cell=Right&&L->SecondDoorCell?L->SecondDoorCell.Get():L->DoorCell.Get();
            const auto FrontReference=Car->GetDoorPoseController(Right?ECamryDoorSide::Right:ECamryDoorSide::Left)->GetReferencePoseInBody()*Car->GetBodyFrame()->GetComponentTransform();
            if(!Cell||!FactoryDoorPort::Build(Root,Mount,Car->GetActorTransform(),(Cell->TCPInDoorCm*FrontReference).GetRotation(),Right,TCP))
            {Failure=S.Id+TEXT(" · 외판에 맞는 흡착 패드 위치를 찾지 못했습니다.");return false;}
        }
        auto* B=AddBody(Root,TEXT("part_")+S.Id,Mass,AFactoryPhysicsBody::VisibleBounds(Root));
        if(!B){Failure=TEXT("부품 강체 생성 실패: ")+S.Id;return false;}
        B->PrimaryActorTick.AddPrerequisite(Vehicle.Get(),Vehicle->PrimaryActorTick);
        FFactoryChaosPart P;P.Id=TEXT("part_")+S.Id;P.Type=S.PartType;P.Rigid=B;P.TCPInPart=TCP;
        P.MountInVehicle=Mount.GetRelativeTransform(Car->GetActorTransform());P.DoorHingeInPart=DoorHinge;
        if(!ConfigureFeed(P,B->VisualPose())){Failure=TEXT("부품 공급축 구성 실패 · ")+P.Id;return false;}Parts.Add(P.Id,P);
    }
    for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)if(It->VehicleFrame==Car)
    {
        It->SetActorTickEnabled(false);
        const FString Id=It->ModuleId.ToString();
        if (FrontRow.Contains(*It) || RearRow.Contains(*It)) continue;
        if(Id==TEXT("Seat_Rear")||Id.StartsWith(TEXT("Body_"))||Id.StartsWith(TEXT("Wheel_"))||Id.StartsWith(TEXT("Door_")))continue;
        double Mass=10;
        if(Id.Contains(TEXT("Seat")))Mass=25;else if(Id.Contains(TEXT("Engine")))Mass=160;
        else if(Id.Contains(TEXT("Transmission")))Mass=65;else if(Id.Contains(TEXT("Glass"))||Id.Contains(TEXT("Windshield")))Mass=12;
        // LS-DYNA shell area × thickness × density and solid volume × density.
        if(Id==TEXT("Seat_Front_L"))Mass=17.4552+FFactoryFrontSeatAttachments::LeftPatchKg;
        else if(Id==TEXT("Seat_Front_R"))Mass=17.4549+FFactoryFrontSeatAttachments::RightPatchKg;
        else if(Id==TEXT("Windshield"))Mass=15.9067;
        else if(Id==TEXT("RearGlass"))Mass=9.7060;
        const double RearMass=RearSeatParts.MassKg(Id);
        if(RearMass>0)Mass=RearMass;
        auto Bounds=AFactoryPhysicsBody::VisibleBounds(It->GetRootComponent());
        const FString PartId=TEXT("module:")+Id;
        const auto* Row=SeatRow(PartId);
        if (Row) Mass=Row->MassKg;
        const bool Handled=ModuleSequence.Contains(PartId);
        if(!Bounds.IsValid) {
            if(Handled){Failure=TEXT("작업 부품 메시 누락 · ")+PartId;return false;}
            continue;
        }
        auto* B=AddBody(It->GetRootComponent(),PartId,Mass,Bounds);
        if(!B){Failure=TEXT("부품 충돌 형상 생성 실패 · ")+PartId;return false;}
        B->PrimaryActorTick.AddPrerequisite(Vehicle.Get(),Vehicle->PrimaryActorTick);
        FFactoryChaosPart P;P.Id=PartId;P.Type=Id;P.Rigid=B;
        if (Row)
            for (const auto& Member:Row->Members)
                FFactorySeatDatumInspection::AppendPoints(Member.Module->ModuleId.ToString(),Member.Module->MeshOffsetCm,Member.InRow,P.RowDatums);
        P.MountInVehicle=It->bHasReferencePose?It->ReferencePoseInVehicle:
            It->GetActorTransform().GetRelativeTransform(Car->GetActorTransform());
        if(Handled)
        {
            const auto* Equipment=FFactoryModuleStation::UsesGlassArm(PartId)?R->GlassArm.Get():R->SeatArm.Get();
            if(!Equipment){Failure=TEXT("작업 로봇 누락 · ")+PartId;return false;}
            P.SensorRobotId=Equipment->ItemId;
            if(const auto* Item=R->Layout.Find(P.SensorRobotId))P.Settings=Item->Robot;
        }
        if(Handled)
        {
            if(!ConfigureFeed(P,FFactoryModuleStation::SupplyPose(PartId,ModuleDock(PartId),P.MountInVehicle))){Failure=TEXT("공급대 연결 실패 · ")+PartId;return false;}
        }
        else
        {
            RegisterInstalledBody(B);
            P.Mount=AFactoryPhysicsBody::Connect(GetOwner(),B->Body,Vehicle->Body,B->GetActorTransform(),100000,50000);
            if(!P.Mount){Failure=TEXT("기장착 모듈 연결 실패 · ")+PartId;return false;}
            P.bMounted=true;
        }
        Parts.Add(PartId,P);
    }
    for(const auto& Required:ModuleSequence)if(!Parts.Contains(Required))
    {Failure=TEXT("생산 지시 부품 누락 · ")+Required;return false;}
    // Stored CAD is query-only; proxies supply physical collision without duplicate contacts.
    for(auto B:Bodies)B->EnableDynamics(true);
    for(auto Robot:Robots)Robot->ChaosPhysics->ActivatePhysics(true);
    ActualVacuumPressurePa=VacuumPressurePa;
    BodyCount=Bodies.Num()+Robots.Num()*6;CarriageTarget=Carriage->Body->GetComponentLocation()+WheelStation.GetLocation()-Vehicle->VisualPose().GetLocation();
    return true;
}
void UFactoryChaosSimulation::AddTransferBed(FVector From,FVector To,double WidthCm)
{
    auto* Mesh=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube"));
    if(!Mesh)return;
    auto Add=[&](FVector Position,FVector Size,const FQuat& Rotation)
    {
        auto* C=NewObject<UStaticMeshComponent>(GetOwner(),NAME_None,RF_Transient);
        GetOwner()->AddInstanceComponent(C);C->SetStaticMesh(Mesh);
        C->SetMobility(EComponentMobility::Movable);C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        C->ComponentTags.Add(TEXT("MotionIgnore"));C->SetCastShadow(false);
        C->SetWorldTransform(FTransform(Rotation,Position,Size/100.));C->RegisterComponent();TransferBeds.Add(C);
    };
    const FVector Axis=(To-From).GetSafeNormal(),Center=(From+To)*.5;
    const double Length=FVector::Distance(From,To);
    const FQuat Q=FRotationMatrix::MakeFromX(Axis).ToQuat();
    for(double Side:{-1.,1.})Add(Center+Q.GetAxisY()*WidthCm*.5*Side,FVector(Length+12.,3.,5.),Q);
    const int32 N=FMath::Max(2,FMath::CeilToInt(Length/20.));
    for(int32 I=0;I<=N;++I)Add(FMath::Lerp(From,To,double(I)/N),FVector(7.,WidthCm,3.),Q);
}
bool UFactoryChaosSimulation::ConfigureFeed(FFactoryChaosPart& P,const FTransform& Pickup)
{
    auto* B=P.Rigid.Get();if(!B)return false;
    const FVector Station=WheelStation.GetLocation();
    const FVector Side=WheelStation.GetUnitAxis(EAxis::Y);
    P.FeedAxis=FVector::DotProduct(Pickup.GetLocation()-Station,Side)>=0?-Side:Side;
    if(P.Type==TEXT("wheel")||P.Type==TEXT("door"))
    {
        const bool Front=P.Id.EndsWith(TEXT("_fl"))||P.Id.EndsWith(TEXT("_fr"));
        P.FeedAxis=WheelStation.GetUnitAxis(EAxis::X)*(Front?-1.:1.);
    }
    FTransform Inlet=Pickup;
    // The original preview parks tires directly on concrete. Raise the wheel
    // nest onto the 8 cm roller deck so that its locked upright tire can travel.
    if(P.Type==TEXT("wheel"))Inlet.AddToTranslation(FVector::UpVector*8.);
    Inlet.AddToTranslation(-P.FeedAxis*35.);
    B->ResetPose(Inlet); // Initial condition before the line starts.
    P.FeedGoal=B->Body->GetComponentLocation()+P.FeedAxis*35.;
    FVector BedStart=B->Body->GetComponentLocation();BedStart.Z=B->Body->Bounds.GetBox().Min.Z-3.;
    AddTransferBed(BedStart-P.FeedAxis*15.,BedStart+P.FeedAxis*50.,40.);
    const FTransform Axis(FRotationMatrix::MakeFromX(P.FeedAxis).ToQuat(),B->Body->GetComponentLocation());
    P.Supply=AFactoryPhysicsBody::Connect(GetOwner(),B->Body,nullptr,Axis);
    if(!P.Supply)return false;
    P.Supply->SetLinearXLimit(LCM_Free,0.);
    return true;
}
void UFactoryChaosSimulation::AdvanceFeeds(double Dt)
{
    for(auto& Pair:Parts)
    {
        auto& P=Pair.Value;
        if(!P.Supply||P.bFeedArrived||!P.Rigid.IsValid())continue;
        auto* B=P.Rigid->Body.Get();
        const double Dist=FVector::DotProduct(P.FeedGoal-B->GetComponentLocation(),P.FeedAxis);
        const double Speed=FVector::DotProduct(B->GetPhysicsLinearVelocity(),P.FeedAxis);
        const double Demand=bRunning?FMath::Clamp(5.*Dist,-25.,25.):0.;
        if(bRunning&&FMath::Abs(Dist)<3.)
            P.FeedIntegral=FMath::Clamp(P.FeedIntegral+Dist*Dt,-40.,40.);
        const double Force=FMath::Clamp(P.Rigid->MassKg*((Demand-Speed)*18.+P.FeedIntegral*12.),-50000.,50000.);
        // The guided nest supports the load while travelling across the pickup floor.
        B->AddForce(FVector::UpVector*(-GetWorld()->GetGravityZ()*P.Rigid->MassKg));
        B->AddForce(P.FeedAxis*Force);
        if(bRunning&&FMath::Abs(Dist)<.08&&FMath::Abs(Speed)<.30)
        {
            AFactoryPhysicsBody::Release(P.Supply);
            P.Supply=AFactoryPhysicsBody::Connect(GetOwner(),B,nullptr,B->GetComponentTransform());
            if(!P.Supply){Fault(TEXT("픽업 정지구 연결 실패 · ")+P.Id);return;}
            P.bFeedArrived=true;
            UE_LOG(LogTemp,Display,TEXT("FACTORY_FEED_ARRIVED %s t=%.2f error_mm=%.2f speed_cm_s=%.2f"),*P.Id,Clock,10.*Dist,Speed);
        }
        else if(bRunning&&Clock>30.)
        {
            Fault(FString::Printf(TEXT("부품 공급 위치 미도착 · %s · 잔차 %.2f cm · 속도 %.2f cm/s · 접촉 %s"),*P.Id,Dist,Speed,*P.Rigid->LastContact));return;
        }
    }
}
bool UFactoryChaosSimulation::Start()
{
    auto* R=Runtime();if(!R||!R->CanEdit())return false;
    for(const auto& P:FactoryExperimentParameters())
        if(!FMath::IsFinite(this->*P.Member)||this->*P.Member<P.Min||this->*P.Member>P.Max)
        {R->Status=TEXT("물리 조건 범위 오류 · ")+FString(P.Label);return false;}
    if(!FMath::IsFinite(ChassisMassKg)||ChassisMassKg<=0||!FMath::IsFinite(CarriageMassKg)||CarriageMassKg<=0
        ||!FMath::IsFinite(MotorForceLimitN)||MotorForceLimitN<=0||!FMath::IsFinite(CruiseSpeedMps)||CruiseSpeedMps<=0
        ||!FMath::IsFinite(VacuumPressurePa)||VacuumPressurePa<0||!FMath::IsFinite(MechanicalGripCapacityN)||MechanicalGripCapacityN<0
        ||!FMath::IsFinite(VacuumLeakPerSecond)||VacuumLeakPerSecond<0
        ||!FMath::IsFinite(SamplePeriod)||SamplePeriod<=0||!FMath::IsFinite(MaxSampleAge)||MaxSampleAge<SamplePeriod)
    {R->Status=TEXT("질량·구동력·파지력·센서 주기 설정이 유효하지 않습니다.");return false;}
    R->CancelEdit();FString Error;if(!R->ValidateRun(Error)){R->Status=Error;return false;}
    if(R->TestAssemblyLine->SelectedIncidentPreset!=0)
    {R->Status=TEXT("이전 사고 시연은 Chaos에 이관되지 않았습니다. 정상 조건을 선택하세요.");return false;}
    const double PreparationStart=FPlatformTime::Seconds();
    Clear();if(!Prepare()){const FString ErrorSaved=Failure;Clear();R->Status=TEXT("Chaos 초기화 실패 · ")+ErrorSaved;return false;}
    for(const auto& T:R->Layout.Tasks)
    {
        if(R->bDoorOnlyPreview&&T.PartType!=TEXT("door"))continue;
        auto* E=Cast<AFactoryAssemblyEquipment>(R->Equipment.FindRef(T.RobotId).Get());
        FFactoryChaosJob J;J.Task=T;if(J.Task.PartId.IsEmpty())J.Task.PartId=TEXT("part_")+T.Id;J.Robot=E?E->GetArm():nullptr;
        const auto* Target=Parts.Find(TEXT("part_")+T.Id);
        if(!Target){Clear();R->Status=TEXT("장착 포트 정의 누락: ")+T.Id;return false;}
        J.TargetInVehicle=Target->MountInVehicle;J.DoorHingeInTarget=Target->DoorHingeInPart;Jobs.Add(J);
    }
    // Snapshot task ports before assigning source parts, so swapped parts cannot
    // overwrite another task's destination. Source part IDs never own the job.
    for(const auto& J:Jobs)if(auto* P=Parts.Find(J.Task.PartId))
    {
        P->MountInVehicle=J.TargetInVehicle;P->SensorRobotId=J.Task.RobotId;
        if(const auto* I=R->Layout.Find(J.Task.RobotId))P->Settings=I->Robot;
    }
    if(R->bDoorOnlyPreview)
    {
        if(!PrepareDoorTestInput())
        {const FString Reason=Failure;Clear();R->Status=TEXT("문 시험 초기화 실패 · ")+Reason;return false;}
        ModuleSequence.Reset();ModuleIndex=0;
        LineStage=ELineStage::DockDoors;
        CarriageTarget=Carriage->Body->GetComponentLocation();
        LastSample=-1;Sample();
    }
    PreparationWallSeconds=FPlatformTime::Seconds()-PreparationStart;TransferSeconds=AssemblySeconds=0.;
    for(auto Robot:Robots)if(Robot.IsValid()){
        Robot->TaughtRouteHits=0;Robot->PlannedRouteCount=0;
        Robot->CommandedJointSpeedDegPerSec=0.;Robot->PeakCommandedJointSpeedDegPerSec=0.;
        Robot->MeasuredJointSpeedDegPerSec=0.;
        Robot->PeakMeasuredJointSpeedDegPerSec=0.;
    }
    ProductId=FGuid::NewGuid();
    R->RobotSpeedHistory.Reset();
    BeginExperimentRun();
    bRunning=true;R->RunState=EFactoryRunState::Transfer;R->SimulationSeconds=0;
    R->Status=TEXT("Chaos · 힘 구동 차체 반입 / 실제 위치·속도 확인");return true;
}
void UFactoryChaosSimulation::Stop()
{
    if(bRunning)FinishExperimentRun(TEXT("사용자 정지"));
    bRunning=false;ClearWheelLaserVisual();ClearDoorLaserScan();for(auto R:Robots)if(R.IsValid())R->Halt();
    SeatHandler.Hold();GlassHandler.Hold();
    if(Carriage.IsValid())CarriageTarget=Carriage->Body->GetComponentLocation();
    if(auto* R=Runtime()){R->RunState=EFactoryRunState::Stopped;R->Status=TEXT("정지 · 모터 제동/자세 유지 · 중력과 접촉은 계속 계산");}
}
void UFactoryChaosSimulation::Fault(const FString& Reason,const FFactoryChaosJob* Job)
{
    if(Runtime()->RunState==EFactoryRunState::Fault&&!Failure.IsEmpty())return;
    FailureTask=Job?Job->Task.Id:FString();FailureStage=Job?Job->Stage:INDEX_NONE;
    FailureEvidence.Empty();
    if(Job)if(const auto* Part=Parts.Find(Job->Task.PartId);Part&&Part->Rigid.IsValid())
    {
        if(auto* Grip=Cast<UFactoryPhysicsConstraint>(Part->Grip))
            FailureEvidence=FString::Printf(TEXT("중단 당시: 연결점 이격 %.1f mm · 구속 파손 %s · 문 속도 %.2f m/s"),
                Grip->AnchorSeparationCm*10,Grip->bSolverBroken?TEXT("감지"):TEXT("미감지"),Part->SpeedMps);
    }
    UE_LOG(LogTemp,Warning,TEXT("CHAOS_FAULT time=%.4f task=%s stage=%d stage_time=%.4f %s"),Clock,Job?*Job->Task.Id:TEXT("transport"),Job?Job->Stage:-1,Job?Job->Elapsed:PhaseTime,*Reason);
    if(Job&&Job->Robot.IsValid())
    {
        TArray<double> Q,V;Job->Robot->ChaosPhysics->ReadState(Q,V);
        for(int I=0;I<Q.Num();++I)UE_LOG(LogTemp,Warning,TEXT("CHAOS_FAULT_AXIS axis=%d actual_deg=%.4f target_deg=%.4f velocity_deg_s=%.4f demand_Nm=%.3f awake=%d contact=%s impulse_Ns=%s"),I,
            FMath::RadiansToDegrees(Q[I]),Job->Robot->TargetAnglesDegrees.IsValidIndex(I)?Job->Robot->TargetAnglesDegrees[I]:0,
            FMath::RadiansToDegrees(V[I]),Job->Robot->ChaosPhysics->TorqueNm[I],Job->Robot->ChaosPhysics->Links[I]->Body->IsAnyRigidBodyAwake(),
            *Job->Robot->ChaosPhysics->Links[I]->LastContact,*Job->Robot->ChaosPhysics->Links[I]->LastImpulseNs.ToString());
    }
    if(Job)if(const auto* P=Parts.Find(Job->Task.PartId);P&&P->Rigid.IsValid())
    {
        auto* Grip=Cast<UFactoryPhysicsConstraint>(P->Grip);
        if(Grip)Grip->ObserveIntegrity();
        UE_LOG(LogTemp,Warning,TEXT("CHAOS_FAULT_PART id=%s mass_kg=%.3f grip=%d solver_break=%d anchor_cm=%.5f contact=%s impulse_Ns=%s speed_mps=%.4f"),
            *P->Id,P->Rigid->MassKg,Grip!=nullptr,Grip?Grip->bSolverBroken:false,Grip?Grip->AnchorSeparationCm:0,
            *P->Rigid->LastContact,*P->Rigid->LastImpulseNs.ToString(),P->SpeedMps);
        if(P->Rigid->LastContactTimeSeconds>=0&&Vehicle.IsValid())
        {
            const auto Product=Vehicle->VisualPose();
            UE_LOG(LogTemp,Warning,TEXT("CHAOS_CONTACT_POINT vehicle_cm=%s normal_vehicle=%s age_s=%.3f"),
                *Product.InverseTransformPosition(P->Rigid->LastContactWorldCm).ToString(),
                *Product.InverseTransformVectorNoScale(P->Rigid->LastContactNormalWorld).ToString(),
                GetWorld()->GetTimeSeconds()-P->Rigid->LastContactTimeSeconds);
            if(P->Type==TEXT("door"))
            {
                // Map a nominal mounted CAD point (in the product frame) to
                // its actual product-frame position at the time of this fault.
                const auto Actual=P->Rigid->VisualPose().GetRelativeTransform(Product);
                const auto FromNominal=Job->TargetInVehicle.Inverse()*Actual;
                const auto Q=FromNominal.GetRotation();
                UE_LOG(LogTemp,Warning,TEXT("CHAOS_DOOR_FAULT_POSE nominal_to_actual_vehicle_cm=%s quat_xyzw=%.9f,%.9f,%.9f,%.9f actual_hinge_vehicle_cm=%s"),
                    *FromNominal.GetLocation().ToString(),Q.X,Q.Y,Q.Z,Q.W,*(P->DoorHingeInPart*Actual).GetLocation().ToString());
            }
        }
    }
    Stop();Failure=Reason;auto* R=Runtime();R->RunState=EFactoryRunState::Fault;
    R->Status=TEXT("Chaos 중단 · ")+Reason;
    FFactoryIssue I;I.Id=TEXT("chaos.failure");I.Summary=TEXT("물리 공정 중단");I.Detail=Reason;
    I.Remedy=TEXT("실제 부품 위치·센서·파지력·로봇 가동범위를 확인하세요. 원인 제거 후 실험을 초기화하세요.");
    if(Job){I.RobotId=Job->Task.RobotId;I.PartId=Job->Task.PartId;I.TaskId=Job->Task.Id;I.Objects={I.RobotId,I.PartId};}
    else I.Objects={TEXT("vehicle_1")};R->Inspection().InteractionIssue=I;
    WriteProductResult(false);
}
bool UFactoryChaosSimulation::Move(FFactoryChaosJob& J,const FTransform& Goal)
{
    if(!J.Robot.IsValid())return false;
    if(!J.bCommanded)
    {
        J.Robot->FactoryRouteId=J.RecoveryAttempts==0
            ?FString::Printf(TEXT("%s_%s_%s_%d_%d"),*J.Task.RobotId,*J.Task.Id,*J.Task.PartId,J.Stage,J.LoadedDoorAlignments):FString();
        J.bCommanded=true;
        const bool DoorInsertion=J.Stage==5&&J.Task.PartType==TEXT("door");
        const bool EmptyWheelRetreat=J.Stage==8&&J.Task.PartType==TEXT("wheel")&&J.RecoveryAttempts==0;
        const double PrecisionSpeed=(DoorInsertion?2.5:EmptyWheelRetreat?10.:5.)/FMath::Pow(2.,J.RecoveryAttempts);
        const auto& Settings=Parts.FindChecked(J.Task.PartId).Settings;
        J.Robot->FactorySpeedFraction=J.Stage==8?Settings.Return:(J.Stage==1||J.Stage==4||J.Stage==5)?Settings.Approach:Settings.Travel;
        const bool Accepted=(J.Stage==5||J.Stage==8||J.Stage==10)?J.Robot->CommandLinearTCPWorld(Goal,PrecisionSpeed):J.Robot->CommandTCPWorld(Goal);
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
    auto& Samples=J.Laser[Step];
    Samples.RayOrigins.Add(J.LaserOrigin);
    Samples.RayEnds.Add(J.LaserOrigin+Direction*1500.);
    Samples.RayHits.Add(false);
    if(Discriminant>=0)
    {
        const double Root=FMath::Sqrt(Discriminant);
        double Distance=-B-Root;if(Distance<0)Distance=-B+Root;
        if(Distance>=0&&Distance<=1500)
        {
            const FVector Hit=J.LaserOrigin+Direction*Distance;
            Samples.RayEnds.Last()=Hit;
            Samples.RayHits.Last()=true;
            Samples.HitPoints.Add(Hit);
            // Change the reported range, never the body pose or the hit/miss result.
            const FVector MeasuredHit=Hit+Direction*(SensorDemoMode==3&&J.LaserRayIndex==2?1.:0.);
            J.LaserCenterSamples.Add(MeasuredHit-(MeasuredHit-ActualCenter).GetSafeNormal()*8.);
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
bool UFactoryChaosSimulation::BeginRecovery(FFactoryChaosJob& J,const FRobotControlFeedback& Feedback)
{
    if(!Feedback.bTrackingDeviation||(J.Stage!=5&&J.Stage!=8)||J.RecoveryAttempts>=2
        ||Feedback.LateralErrorMm>5||Feedback.AngleErrorDegrees>2)return false;
    auto* P=Parts.Find(J.Task.PartId);
    if(!P||!P->Rigid.IsValid()||Clock-P->SampleTime>MaxSampleAge||P->SpeedMps>.5
        ||P->Rigid->LastImpulseNs.Size()>10)return false;
    if(UFactoryPhysicsConstraint::Broken(J.Stage==5?P->Grip:P->Mount))return false;
    for(auto B:J.Robot->ChaosPhysics->Links)if(!B->HasFiniteState()||B->LastImpulseNs.Size()>10)return false;
    J.ResumeStage=J.Stage;++J.RecoveryAttempts;J.Stage=9;J.Elapsed=J.Stable=0;J.bCommanded=false;
    // Halt is a finite motor hold at observed angles, never a velocity reset.
    J.Robot->Halt();J.Robot->bMotionBlocked=false;
    UE_LOG(LogTemp,Display,TEXT("CHAOS_RECOVERY task=%s attempt=%d from_stage=%d error_mm=%.3f angle_deg=%.3f"),*J.Task.Id,J.RecoveryAttempts,J.ResumeStage,Feedback.LateralErrorMm,Feedback.AngleErrorDegrees);
    return true;
}
void UFactoryChaosSimulation::SetSensorDemo(int32 Mode)
{
    if(Mode<0||Mode>3||!IsPrepared())return;
    SensorDemoMode=Mode;SensorDemoStarted=Clock;PendingObservations.Reset();bPublishMeasurements=true;
    UE_LOG(LogTemp,Display,TEXT("CHAOS_SENSOR_DEMO mode=%d time=%.3f delay_s=%.2f range_outlier_mm=%.1f"),
        Mode,Clock,Mode==2?.30:0.,Mode==3?10.:0.);
}
FFactoryChaosObservation UFactoryChaosSimulation::ObserveSensor(const FString& Id)
{
    if(SensorDemoMode==1)return {};
    FFactoryChaosObservation Reading=ObservationProvider->Observe(Id,Clock);
    if(SensorDemoMode==2)
    {
        auto& Queue=PendingObservations.FindOrAdd(Id);
        Queue.Add({Reading,Clock+.30});
        Reading={};int32 Consumed=0;
        for(const auto& Pending:Queue)
        {
            if(Pending.Due>Clock)break;
            Reading=Pending.Reading;++Consumed;
        }
        if(Consumed)Queue.RemoveAt(0,Consumed);
        if(Queue.Num()>64)Queue.RemoveAt(0,Queue.Num()-64);
        if(Reading.SampleTime>=0)Reading.Source+=TEXT(" / 300 ms 전달 지연");
    }
    if(Id==TEXT("vehicle_1")&&Reading.SampleTime>=0)
    {SensorReceivedSample=Reading.SampleTime;SensorReceivedAt=Clock;}
    return Reading;
}
FString UFactoryChaosSimulation::SensorDemoSummary() const
{
    const TCHAR* Modes[]={TEXT("정상"),TEXT("자세 관측 끊김"),TEXT("자세 전달 지연 300 ms"),TEXT("레이저 3번째 광선 +10 mm")};
    FString Out=FString::Printf(TEXT("센서 입력: %s · 시뮬레이션 %.2f s"),Modes[SensorDemoMode],Clock);
    if(!bPublishMeasurements)Out+=TEXT("\n자세 센서 전달 스위치 꺼짐");
    if(SensorDemoStarted>=0)Out+=FString::Printf(TEXT("\n입력 변경 %.2f s"),SensorDemoStarted);
    if(SensorReceivedSample>=0)
        Out+=FString::Printf(TEXT("\n차체 최근 수신: 취득 %.2f s / 수신 %.2f s"),SensorReceivedSample,SensorReceivedAt);
    else Out+=TEXT("\n차체 수신 표본 없음");
    if(VehicleSampleTime>=0)
        Out+=FString::Printf(TEXT("\n마지막 채택 %.2f s · 경과 %.0f / 허용 %.0f ms · %s"),
            VehicleSampleTime,(Clock-VehicleSampleTime)*1000,MaxSampleAge*1000,
            Clock-VehicleSampleTime>MaxSampleAge?TEXT("만료"):TEXT("유효"));
    else Out+=TEXT("\n채택된 차체 관측 없음");
    Out+=TEXT("\n오차 입력은 다음 왼쪽 앞 휠 스캔에 적용됩니다.");
    if(!Failure.IsEmpty())Out+=TEXT("\n공정 중단: ")+Failure+TEXT("\n입력을 복원해도 자동 재가동하지 않습니다. 편집 복귀 후 다시 실행하세요.");
    return Out;
}
void UFactoryChaosSimulation::Sample()
{
    if(!bPublishMeasurements||Clock-LastSample<SamplePeriod)return;
    LastSample=Clock;
    if(!ObservationProvider)ObservationProvider=MakeShared<FIdealChaosObservationProvider>(this);
    const FFactoryChaosObservation VehicleReading=ObserveSensor(TEXT("vehicle_1"));
    if(VehicleReading.Fresh(Clock,MaxSampleAge))
    {MeasuredVehicle=VehicleReading.Pose;VehicleSampleTime=VehicleReading.SampleTime;VehicleObservationSource=VehicleReading.Source;}
    const FFactoryChaosObservation CarriageReading=ObserveSensor(TEXT("carriage_1"));
    if(CarriageReading.Fresh(Clock,MaxSampleAge))
    {MeasuredCarriage=CarriageReading.Pose;MeasuredCarriageVelocity=CarriageReading.VelocityCmPerSecond;
        CarriageSampleTime=CarriageReading.SampleTime;CarriageObservationSource=CarriageReading.Source;}
    for(auto& Pair:Parts)
    {
        auto& P=Pair.Value;if(!P.Rigid.IsValid())continue;
        const FFactoryChaosObservation Reading=ObserveSensor(P.Id);
        if(!Reading.Fresh(Clock,MaxSampleAge))continue;
        P.Measured=Reading.Pose;P.SpeedMps=Reading.VelocityCmPerSecond.Size()/100;
        P.SampleTime=Reading.SampleTime;P.ObservationConfidence=Reading.Confidence;P.ObservationSource=Reading.Source;
        if(VehicleSampleTime>=0&&Clock-VehicleSampleTime<=MaxSampleAge)
        {P.MeasuredTarget=P.MountInVehicle*MeasuredVehicle;
            P.ErrorMm=FVector::Distance(P.Measured.GetLocation(),P.MeasuredTarget.GetLocation())*10;}
        const bool Gripped=IsValid(P.Grip)&&!UFactoryPhysicsConstraint::Broken(P.Grip);
        if(SeatRow(P.Id)) (P.Type==TEXT("Seat_Front_Row")?FrontRow:RearRow).SampleGrip(Gripped);
        if(Gripped)
        {
            if(P.GripObservedAt<0){P.GripObservedAt=Clock;P.PickupPosition=P.Measured.GetLocation();}
            P.CarriedDistanceCm=FMath::Max(P.CarriedDistanceCm,FVector::Distance(P.PickupPosition,P.Measured.GetLocation()));
        }
        if(P.GripObservedAt>=0&&P.bMounted&&!P.Grip&&P.MountedObservedAt<0)P.MountedObservedAt=Clock;
    }
}
bool UFactoryChaosSimulation::DriveCarriage(double Dt)
{
    if(!Vehicle.IsValid()||!Carriage.IsValid())return false;
    auto* B=Carriage->Body.Get();
    if(VehicleSampleTime<0||CarriageSampleTime<0||Clock-VehicleSampleTime>MaxSampleAge
        ||Clock-CarriageSampleTime>MaxSampleAge)
    {AppliedTransportForceN=0;if(bRunning)Fault(TEXT("차체/운반대 위치 센서 미수신·만료"));return false;}
    const FVector Error=(CarriageTarget-MeasuredCarriage.GetLocation())/100;
    const FVector Axis=RailAxis;
    const double Distance=FVector::DotProduct(Error,Axis),Speed=FVector::DotProduct(MeasuredCarriageVelocity/100,Axis);
    // A loaded carriage used to creep for tens of seconds over its final centimetre.
    // Ramp up the measured-position servo only during the approach to a dock.
    const bool Docking=bRunning&&(LineStage==ELineStage::DockWheels||LineStage==ELineStage::DockCabin||LineStage==ELineStage::DockDoors||LineStage==ELineStage::Outfeed);
    const double Capture=Docking?1.-FMath::Clamp(FMath::Abs(Distance)/.12,0.,1.):0.;
    const double Desired=FMath::Clamp(Distance*(2.+3.*Capture),-CruiseSpeedMps,CruiseSpeedMps);
    double CarriedMass=Vehicle->MassKg+Carriage->MassKg;
    for(const auto& Pair:Parts)if(Pair.Value.Rigid.IsValid()&&IsValid(Pair.Value.Mount)&&!UFactoryPhysicsConstraint::Broken(Pair.Value.Mount))CarriedMass+=Pair.Value.Rigid->MassKg;
    AppliedTransportForceN=FMath::Clamp(CarriedMass*(Desired-Speed)*(4.+8.*Capture),-MotorForceLimitN,MotorForceLimitN);
    B->AddForce(Axis*(AppliedTransportForceN*100));
    return FMath::Abs(Distance)<.002&&FMath::Abs(Speed)<.005;
}
void UFactoryChaosSimulation::StepJob(FFactoryChaosJob& J,double Dt)
{
    auto* P=Parts.Find(J.Task.PartId);
    if(!P||!P->Rigid.IsValid()||!J.Robot.IsValid()){Fault(TEXT("작업/부품/로봇 연결 소실"),&J);return;}
    if(VehicleSampleTime<0||Clock-VehicleSampleTime>MaxSampleAge){Fault(TEXT("李⑥껜 ?먯꽭 ?쇱꽌 誘몄닔??留뚮즺"),&J);return;}
    J.Robot->SetMotionPart(P->Rigid->Visual.Get(),(J.Stage>=2&&J.Stage<=6)||(J.Stage>=9&&J.ResumeStage==5));
    if(J.Stage==0&&!P->bFeedArrived)return;
    if(!P->Settings.SensorsConnected){Fault(TEXT("로봇 자세 센서 분리 · ")+J.Task.RobotId,&J);return;}
    const bool SampleExpired=P->SampleTime<0||Clock-P->SampleTime>MaxSampleAge;
    // The servo is holding while its next trajectory is being checked. Keep
    // observing real grip/hinge/measurement faults during that wait. Start
    // the physical movement timeout only when the planner can run the motion.
    const bool Planning=J.Robot->IsMotionPlanning();
    if(Planning)J.PlannerWaitSeconds+=Dt;
    if(SampleExpired||!Planning)J.Elapsed+=Dt;
    if(SampleExpired){if(P->SampleTime>=0||J.Elapsed>MaxSampleAge)Fault(TEXT("부품 자세 센서 미수신/만료"),&J);return;}
    const bool Door=P->Type==TEXT("door");
    const double BaseTimeout=Door&&J.Stage==5?60.*FMath::Pow(2.,J.RecoveryAttempts):60.;
    const double Timeout=J.bCommanded?FMath::Max(BaseTimeout,J.Robot->PlannedMotionSeconds*1.2+3.):BaseTimeout;
    if(J.Elapsed>Timeout){Fault(J.Task.Id+TEXT(" · 실제 동작 수렴 시간 초과"),&J);return;}
    const bool Right=J.Task.Id.EndsWith(TEXT("fr"))||J.Task.Id.EndsWith(TEXT("rr"));
    const bool Rear=J.Task.Id.EndsWith(TEXT("rl"))||J.Task.Id.EndsWith(TEXT("rr"));
    const double Presentation=FactoryDoorHinge::OpenRadians(Right,Rear);
    const FTransform Closed=J.TargetInVehicle*MeasuredVehicle;
    const FTransform Mount=Door?FactoryDoorHinge::Present(Closed,J.DoorHingeInTarget,Presentation):Closed;
    if(J.Stage>=2&&J.Stage<=6&&UFactoryPhysicsConstraint::Broken(P->Grip)){Fault(TEXT("파지 연결 이상 · 파손 또는 연결점 허용 오차 초과"),&J);return;}
    auto Next=[&](){++J.Stage;J.Elapsed=J.Stable=0;J.bCommanded=false;};
    FTransform Goal=P->TCPInPart*P->Measured;
    FVector Out=MeasuredVehicle.TransformVectorNoScale(FVector(0,J.Task.Id.EndsWith(TEXT("fl"))||J.Task.Id.EndsWith(TEXT("rl"))?-1:1,0));
    const FVector LeadIn=Door?Out-MeasuredVehicle.GetUnitAxis(EAxis::X)*.7:Out;
    if(Door&&J.Stage>=7&&P->Mount)
    {
        if(UFactoryPhysicsConstraint::Broken(P->Mount)){Fault(TEXT("도어 힌지 구속 파손 또는 이탈"),&J);return;}
        if(J.Stage!=12)
            FactoryDoorHinge::Drive(P->Rigid.Get(),Vehicle.Get(),J.DoorHingeInTarget,
                J.TargetInVehicle*Vehicle->VisualPose(),J.Stage==11?0.:Presentation,GetWorld()->GetGravityZ());
    }
    if(J.Stage==9||J.Stage==10)
    {
        if(UFactoryPhysicsConstraint::Broken(J.ResumeStage==5?P->Grip:P->Mount))
        {Fault(TEXT("복구 중 부품 연결 소실 · 재시도 금지"),&J);return;}
        if(J.Stage==9)
        {
            auto* Tool=J.Robot->ChaosPhysics->ToolBody();
            const auto Actual=J.Robot->GetTCPWorld();
            const bool Settled=Tool->GetPhysicsLinearVelocityAtPoint(Actual.GetLocation()).Size()<.2
                &&Tool->GetPhysicsAngularVelocityInRadians().Size()<.01&&P->SpeedMps<.02;
            J.Stable=Settled?J.Stable+Dt:0;
            if(J.Stable>=.5)
            {
                if(J.ResumeStage==8)
                {
                    // Retry only the remainder of the original unloaded stroke.
                    J.Stage=8;J.ResumeStage=-1;J.Elapsed=J.Stable=0;J.bCommanded=false;
                    return;
                }
                const FVector Backoff=Door?LeadIn:Out;
                J.RecoveryTarget=Actual;J.RecoveryTarget.AddToTranslation(Backoff.GetSafeNormal()*10);
                J.Stage=10;J.Elapsed=J.Stable=0;J.bCommanded=false;
            }
            else if(J.Elapsed>4)Fault(TEXT("흔들림 감쇠 실패 · 재시도 중단"),&J);
        }
        else if(Move(J,J.RecoveryTarget))
        {
            J.Robot->Halt();J.Stage=4;J.ResumeStage=-1;J.Elapsed=J.Stable=0;J.bCommanded=false;
            J.LoadedDoorAlignments=0;J.PreviousAlignmentResidual=0.;
        }
        return;
    }
    if(J.Stage==0){AdvanceWheelLaser(J,0,Dt);if(!bRunning)return;Goal.AddToTranslation(Out*25+FVector(0,0,20));if(Move(J,Goal))Next();}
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
            const double Capacity=P->Type==TEXT("door")?FMath::Min(P->Settings.VacuumPa,ActualVacuumPressurePa)*4*PI*.03*.03:
                P->Settings.GripN*P->Settings.Friction*(MechanicalGripCapacityN/1500.);
            if(Capacity<=0){Fault(TEXT("파지 유지력 없음"),&J);return;}
            if(!P->Rigid->InCaptureRegion(P->TCPInPart,Actual,1,3)){Fault(TEXT("실제 파지 접촉 영역 불일치 · 센서/툴 보정 확인"),&J);return;}
            // Capture the actual contact pose, never snap the workpiece to the tool.
            P->Grip=AFactoryPhysicsBody::Connect(GetOwner(),P->Rigid->Body,J.Robot->ChaosPhysics->ToolBody(),Actual,Capacity,Capacity*.15);
            if(!IsValid(P->Grip)){Fault(TEXT("툴과 부품의 파지 구속 생성 실패"),&J);return;}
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
            if(J.Stage==4)
            {
                // The front edge of an open Camry door nests behind the fender.
                // Approach from aft and outboard on the final Cartesian segment.
                Goal.AddToTranslation(LeadIn*25);
            }
        }
        if(Move(J,Goal))
        {
            if(J.Stage==4)
            {
                const FTransform Actual=J.Robot->GetTCPWorld();
                auto* Tool=J.Robot->ChaosPhysics->ToolBody();
                const bool Aligned=FVector::Distance(Actual.GetLocation(),Goal.GetLocation())<.1
                    &&Actual.GetRotation().AngularDistance(Goal.GetRotation())<FMath::DegreesToRadians(.25)
                    &&Tool->GetPhysicsLinearVelocityAtPoint(Actual.GetLocation()).Size()<.2
                    &&Tool->GetPhysicsAngularVelocityInRadians().Size()<.05
                    &&(!Door||(P->SpeedMps<.01&&P->Rigid->Body->GetPhysicsAngularVelocityInRadians().Size()<.03));
                J.Stable=Aligned?J.Stable+Dt:0;if(J.Stable<.3)return;
                if(Door)
                {
                    // The pickup calibration is unloaded. At the pre-insertion
                    // waypoint, observe the carried door and align its hinge
                    // while clear of both the body and the fixture.
                    FTransform Expected=Mount;Expected.AddToTranslation(LeadIn*25);
                    const auto ObservedHinge=P->DoorHingeInPart*P->Measured;
                    const auto ExpectedHinge=J.DoorHingeInTarget*Expected;
                    const double HingeErrorCm=FVector::Dist(ObservedHinge.GetTranslation(),ExpectedHinge.GetTranslation());
                    const double HingeAngle=ObservedHinge.GetRotation().AngularDistance(ExpectedHinge.GetRotation());
                    const FVector ErrorMm=MeasuredVehicle.InverseTransformVectorNoScale(ExpectedHinge.GetLocation()-ObservedHinge.GetLocation())*10.;
                    UE_LOG(LogTemp,Display,TEXT("DOOR_LOADED_ALIGNMENT task=%s error_mm=%.3f angle_deg=%.3f correction=%d hinge_delta_vehicle_mm=%s"),*J.Task.Id,10*HingeErrorCm,FMath::RadiansToDegrees(HingeAngle),J.LoadedDoorAlignments,*ErrorMm.ToString());
                    P->TCPInPart=Actual.GetRelativeTransform(P->Measured);
                    // The front inner hinge and fender approach has a CAD
                    // clearance reserve of only 0.75 mm at the FE pin pose.
                    const double PositionToleranceCm=Rear?.12:.03;
                    const double RotationToleranceDegrees=Rear?.15:.05;
                    if(HingeErrorCm>PositionToleranceCm||HingeAngle>FMath::DegreesToRadians(RotationToleranceDegrees))
                    {
                        // Small loaded corrections may converge over several holds.
                        // For FR we measured .759, .530, .403, .328 mm. Only
                        // extend the original three attempts while BOTH pose
                        // limits' worst normalized residual is still shrinking.
                        const double Residual=FMath::Max(HingeErrorCm/PositionToleranceCm,
                            FMath::RadiansToDegrees(HingeAngle)/RotationToleranceDegrees);
                        const bool Improving=Residual<=J.PreviousAlignmentResidual*.95;
                        if(J.LoadedDoorAlignments>=6||(J.LoadedDoorAlignments>=3&&!Improving))
                        {Fault(TEXT("반입 전 실측 도어 힌지 정렬 실패 · 보정 정체 또는 횟수 초과"),&J);return;}
                        J.PreviousAlignmentResidual=Residual;
                        ++J.LoadedDoorAlignments;
                        J.bCommanded=false;J.Stable=0.;return;
                    }
                }
            }
            Next();
        }
    }
    else if(J.Stage==6)
    {
        const double Error=FVector::Distance(P->Measured.GetLocation(),Mount.GetLocation())*10;
        const double Angle=P->Measured.GetRotation().AngularDistance(Mount.GetRotation());
        if(Error>P->Settings.PositionMm||Angle>FMath::DegreesToRadians(P->Settings.AngleDeg)||P->SpeedMps>.01){J.Stable=0;return;}
        J.Stable+=Dt;if(J.Stable<.3)return;
        const FTransform PlantClosed=J.TargetInVehicle*Vehicle->VisualPose();
        const FTransform PlantMount=Door?FactoryDoorHinge::Present(PlantClosed,J.DoorHingeInTarget,Presentation):PlantClosed;
        if(!P->Rigid->InCaptureRegion(FTransform::Identity,PlantMount,P->Settings.PositionMm*.1,P->Settings.AngleDeg)
            ||(Door&&!P->Rigid->InCaptureRegion(P->DoorHingeInPart,J.DoorHingeInTarget*PlantMount,P->Settings.PositionMm*.1,P->Settings.AngleDeg)))
        {Fault(TEXT("실제 체결 인터페이스 불일치 · 연결 생성 차단"),&J);return;}
        P->Mount=Door?FactoryDoorHinge::Capture(GetOwner(),P->Rigid.Get(),Vehicle.Get(),PlantClosed,J.DoorHingeInTarget)
            :P->CreateAssemblyMount(GetOwner(),*Vehicle.Get(),Mount);
        if(!P->Mount){Fault(TEXT("체결 구속 생성 실패"),&J);return;}
        if(!Door)RegisterInstalledBody(P->Rigid.Get());
        AFactoryPhysicsBody::Release(P->Grip);J.Robot->ChaosPhysics->SetPayload(nullptr,0);
        // Insertion has physically completed. Hold the measured unloaded joint
        // pose during retention inspection; do not reuse its old path corridor.
        J.Robot->Halt();Next();
    }
    else if(J.Stage==7)
    {
        if(UFactoryPhysicsConstraint::Broken(P->Mount)){Fault(TEXT("체결 후 연결 소실"),&J);return;}
        if(!AdvanceWheelLaser(J,2,Dt))return;
        const double Error=FVector::Distance(P->Measured.GetLocation(),Mount.GetLocation())*10;
        if(Error>P->Settings.PositionMm||P->Measured.GetRotation().AngularDistance(Mount.GetRotation())>FMath::DegreesToRadians(P->Settings.AngleDeg)||P->SpeedMps>.02){J.Stable=0;if(J.Elapsed>2)Fault(TEXT("그리퍼 해제 후 장착 자세 유지 실패"),&J);return;}
        auto* Tool=J.Robot->ChaosPhysics->ToolBody();
        // Contact can prevent the unloaded joint target from being exact. This
        // is a stability inspection, so use actual tool speed rather than
        // forcing an unreachable angle while the tool still touches the wheel.
        if(Tool->GetPhysicsLinearVelocityAtPoint(J.Robot->GetTCPWorld().GetLocation()).Size()>.2
            ||Tool->GetPhysicsAngularVelocityInRadians().Size()>.01)
        {J.Stable=0;if(J.Elapsed>6)Fault(TEXT("하중 해제 후 툴 안정화 실패"),&J);return;}
        J.Stable+=Dt;
        if(J.Stable>.5)
        {
            const FTransform Released=J.Robot->GetTCPWorld();
            FTransform End=Released;
            End.AddToTranslation(Door?LeadIn*25.:Out*30.);
            J.ReleasedTCPInVehicle=MeasuredVehicle.InverseTransformPosition(Released.GetLocation());
            J.WithdrawalEndInVehicle=End.GetRelativeTransform(MeasuredVehicle);
            P->bMounted=!Door;Next();
        }
    }
    else if(J.Stage==8)
    {
        if(!J.WithdrawalEndInVehicle.IsSet()||UFactoryPhysicsConstraint::Broken(P->Mount))
        {Fault(TEXT("후퇴 기준점 또는 부품 장착 연결 소실"),&J);return;}
        Goal=J.WithdrawalEndInVehicle.GetValue()*MeasuredVehicle;
        const FVector Start=MeasuredVehicle.TransformPosition(J.ReleasedTCPInVehicle);
        const FVector Direction=(Goal.GetLocation()-Start).GetSafeNormal();
        const FTransform Actual=J.Robot->GetTCPWorld();
        const FVector Remaining=Goal.GetLocation()-Actual.GetLocation();
        if(FVector::DotProduct(Remaining,Direction)<=0.&&!J.bHaltedAtWithdrawalEnd)
        {
            // An already-cleared tool must never be driven back toward the part.
            J.Robot->Halt();J.bHaltedAtWithdrawalEnd=true;
        }
        if(J.bHaltedAtWithdrawalEnd&&Remaining.Size()>.5)
        {Fault(TEXT("공구가 지정 후퇴 끝점의 허용 범위를 벗어남"),&J);return;}
        if(J.bHaltedAtWithdrawalEnd||Move(J,Goal))
        {
            auto* Tool=J.Robot->ChaosPhysics->ToolBody();
            const bool Measured=Remaining.Size()<=.5
                &&Actual.GetRotation().AngularDistance(Goal.GetRotation())<=FMath::DegreesToRadians(.5)
                &&Tool->GetPhysicsLinearVelocityAtPoint(Actual.GetLocation()).Size()<=.2
                &&Tool->GetPhysicsAngularVelocityInRadians().Size()<=.01;
            J.Stable=Measured?J.Stable+Dt:0.;
            if(J.Stable<.2)return;
            J.VerifiedWithdrawalCm=FVector::DotProduct(Actual.GetLocation()-Start,Direction);
            UE_LOG(LogTemp,Display,TEXT("WITHDRAWAL_VERIFIED task=%s travel_cm=%.3f error_mm=%.3f"),
                *J.Task.Id,J.VerifiedWithdrawalCm,Remaining.Size()*10.);
            if(Door){J.Stage=11;J.Elapsed=J.Stable=0;J.bCommanded=false;}
            else {J.bComplete=true;++CompletedTasks;}
        }
    }
    else if(Door&&(J.Stage==11||J.Stage==12))
    {
        const FTransform PlantClosed=J.TargetInVehicle*Vehicle->VisualPose();
        const bool Seated=P->Rigid->InCaptureRegion(FTransform::Identity,PlantClosed,.5,1)
            &&FVector::Dist(P->Measured.GetLocation(),Closed.GetLocation())<=.5
            &&P->Measured.GetRotation().AngularDistance(Closed.GetRotation())<=FMath::DegreesToRadians(1.)
            &&P->SpeedMps<=.01&&P->Rigid->Body->GetPhysicsAngularVelocityInRadians().Size()<.025;
        J.Stable=Seated?J.Stable+Dt:0.;
        if(!Seated&&J.Elapsed>(J.Stage==11?12.:2.)){Fault(TEXT("도어 닫힘 또는 래치 유지 검사 실패"),&J);return;}
        if(J.Stable<.5)return;
        if(J.Stage==11){P->Mount->SetAngularTwistLimit(ACM_Locked,0);Next();}
        else {P->bMounted=true;RegisterInstalledBody(P->Rigid.Get());J.bComplete=true;++CompletedTasks;}
    }
}
void UFactoryChaosSimulation::TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick)
{
    Super::TickComponent(Dt,Type,Tick);
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryDoorStationTest"))){TickDoorCheck(Dt);if(TestPhase==99)return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest"))){TickModuleCheck(Dt);return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosTest"))){TickChecks(Dt);return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosCycleTest"))&&TickCycleCheck())return;
    if(!IsPrepared())return;
    Dt=FMath::Min(Dt,UPhysicsSettings::Get()->MaxPhysicsDeltaTime);
    Clock+=Dt;
    AdvanceFeeds(Dt);
    UpdateVacuumGrips(Dt);
    Sample();const bool Docked=DriveCarriage(Dt);
    UpdateDoorLaserScan(Dt);
    if(bRunning&&FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosCycleTest"))
        &&FMath::FloorToInt(Clock/5.)!=FMath::FloorToInt((Clock-Dt)/5.))
        UE_LOG(LogTemp,Display,TEXT("PRODUCT_PROGRESS t=%.1f stage=%d complete=%d carriage_error_cm=%.2f velocity_cm_s=%.2f"),
            Clock,int32(LineStage),CompletedTasks,FVector::Distance(MeasuredCarriage.GetLocation(),CarriageTarget),MeasuredCarriageVelocity.Size());
    for(auto B:Bodies)if(!B.IsValid()||!B->HasFiniteState()){Fault(TEXT("물리 상태 무효"));return;}
    for(auto* Connection:Connections)if(UFactoryPhysicsConstraint::Broken(Connection)){Fault(TEXT("차체·운반대·지지대 연결 유지 실패"));return;}
    for(auto& Pair:Parts)
    {
        auto& Part=Pair.Value;
        if(!(Part.bMounted||IsValid(Part.Mount))||!UFactoryPhysicsConstraint::Broken(Part.Mount))continue;
        Part.bMounted=false;
        AFactoryPhysicsBody::Release(Part.Mount);
        UnregisterInstalledBody(Part.Rigid.Get());
        Fault(TEXT("장착 모듈 연결 소실 · ")+Part.Id);
    }
    if(!bRunning){SeatHandler.Hold();GlassHandler.Hold();return;}
    auto* R=Runtime();R->SimulationSeconds+=Dt;PhaseTime+=Dt;
    if(LineStage==ELineStage::DockWheels||LineStage==ELineStage::DockCabin||LineStage==ELineStage::DockDoors||LineStage==ELineStage::Outfeed)TransferSeconds+=Dt;
    else AssemblySeconds+=Dt;
    if(LineStage==ELineStage::DockWheels||LineStage==ELineStage::DockCabin||LineStage==ELineStage::DockDoors)
    {
        const auto& Station=LineStage==ELineStage::DockWheels?WheelStation:LineStage==ELineStage::DockCabin?ModuleDock(ModuleSequence[ModuleIndex]):DoorStation;
        const bool VehicleDocked=FVector::Distance(MeasuredVehicle.GetLocation(),Station.GetLocation())<.2
            &&MeasuredVehicle.GetRotation().AngularDistance(Station.GetRotation())<FMath::DegreesToRadians(.5);
        StableTime=Docked&&VehicleDocked?StableTime+Dt:0;
        if(StableTime>.4){LineStage=LineStage==ELineStage::DockWheels?ELineStage::Wheels:LineStage==ELineStage::DockCabin?ELineStage::Cabin:ELineStage::Doors;PhaseTime=StableTime=0;R->RunState=EFactoryRunState::Approach;}
        else if(PhaseTime>90){Fault(TEXT("차체 도킹 실패 / 위치·속도 미수렴"));return;}
    }
    else if(LineStage==ELineStage::Cabin)
    {
        auto& Part=Parts.FindChecked(ModuleSequence[ModuleIndex]);
        auto& ModuleStation=Handler(Part.Id);
        const FString Group=FFactoryModuleStation::Group(Part.Id);
        if(!GroupStart.Contains(Group))GroupStart.Add(Group,Clock);
        if(!Part.Settings.SensorsConnected){Fault(TEXT("로봇 자세 센서 분리 · ")+Part.SensorRobotId+TEXT(" · ")+Part.Id);return;}
        if(!Part.bFeedArrived)return;
        const auto Result=ModuleStation.Step(GetOwner(),*Vehicle.Get(),Part,Dt,Clock,MaxSampleAge,ActualVacuumPressurePa);
        Part.StationToolId=ModuleStation.ToolInstanceId();
        Part.EmptyToolTravelCm=ModuleStation.MeasuredRackTravelCm;
        if(Part.bMounted)RegisterInstalledBody(Part.Rigid.Get());
        if(Result==EFactoryModuleStep::Failed)
        {
            Fault(R->ObjectName(Part.SensorRobotId)+TEXT(" · ")+ModuleDisplayName(Part.Id)+TEXT(" · ")+ModuleStation.Error);
            auto& Issue=R->Inspection().InteractionIssue.GetValue();
            Issue.RobotId=Part.SensorRobotId;Issue.PartId=Issue.TaskId=Part.Id;
            Issue.Objects={Part.SensorRobotId,Part.Id,TEXT("vehicle_1")};return;
        }
        if(Result==EFactoryModuleStep::Complete)
        {
            if(!Part.bMounted||UFactoryPhysicsConstraint::Broken(Part.Mount)||IsValid(Part.Grip))
            {Fault(Part.Id+TEXT(" · 장착 인계 확인 실패"));return;}
            FString RowIssue;
            if(const auto* Row=SeatRow(Part.Id);Row && !Row->CheckVisuals(Part.Rigid->VisualPose(),RowIssue))
            {Fault(RowIssue);return;}
            ++CompletedTasks;++ModuleIndex;ModuleStation.FinishJob();
            if(ModuleIndex==ModuleSequence.Num() || Group!=FFactoryModuleStation::Group(ModuleSequence[ModuleIndex]))
                GroupEnd.Add(Group,Clock);
            if(ModuleSequence.IsValidIndex(ModuleIndex) && !ModuleDock(Part.Id).Equals(ModuleDock(ModuleSequence[ModuleIndex])))
                TransferTo(ModuleDock(ModuleSequence[ModuleIndex]),ELineStage::DockCabin);
            if(ModuleIndex==ModuleSequence.Num())TransferTo(DoorStation,ELineStage::DockDoors);
        }
    }
    else if(LineStage==ELineStage::Inspection)
    {
        FString Detail;
        if(!InspectProduct(Detail))
        {
            StableTime=0;
            if(PhaseTime>3){Fault(TEXT("최종 검사 · ")+Detail);return;}
        }
        else if((StableTime+=Dt)>=.5)
        {
            if(R->bDoorOnlyPreview)
            {
                bRunning=false;R->RunState=EFactoryRunState::Complete;R->LastCycleSeconds=R->SimulationSeconds;
                WriteProductResult(true);R->Status=Summary();return;
            }
            FTransform Exit=DoorStation;Exit.AddToTranslation(RailAxis*300.);
            TransferTo(Exit,ELineStage::Outfeed);
        }
    }
    else if(LineStage==ELineStage::Outfeed)
    {
        const FVector Exit=DoorStation.GetLocation()+RailAxis*300.;
        StableTime=Docked&&FVector::Dist(MeasuredVehicle.GetLocation(),Exit)<.2?StableTime+Dt:0.;
        if(StableTime>.4)
        {
            FString Detail;
            if(!InspectProduct(Detail)){Fault(TEXT("반출 재검사 · ")+Detail);return;}
            R->CompletionInterval=R->PreviousExit>=0?R->SupplyClock-R->PreviousExit:-1.;
            R->PreviousExit=R->SupplyClock;++R->ExitedVehicles;
            bRunning=false;R->RunState=EFactoryRunState::Complete;R->LastCycleSeconds=R->SimulationSeconds;
            WriteProductResult(true);
            if(R->SupplyEnabled&&R->SupplyMode==AFactoryRuntime::ESupplyMode::OnCompletion)R->RequestVehicle();
        }
        else if(PhaseTime>90.)
        {
            Fault(TEXT("완성차 출구 도킹 실패"));return;
        }
    }
    else
    {
        TSet<ARobotArm*> Busy;bool Done=true;
        for(auto& J:Jobs)
        {
            if((LineStage==ELineStage::Wheels)!=(J.Task.PartType==TEXT("wheel"))||J.bComplete)continue;
            Done=false;
            // The leading edge of the Camry rear door would pass through the
            // installed front skin on final approach. Rehang the rear first
            // on that side, retaining independent left/right robot operation.
            if(LineStage==ELineStage::Doors&&(J.Task.Id==TEXT("door_fl")||J.Task.Id==TEXT("door_fr")))
            {
                const FString RearId=J.Task.Id==TEXT("door_fl")?TEXT("door_rl"):TEXT("door_rr");
                if(Jobs.ContainsByPredicate([&](const FFactoryChaosJob& Other)
                    {return Other.Task.Id==RearId&&!Other.bComplete;}))continue;
            }
            if(Busy.Contains(J.Robot.Get()))continue;
            Busy.Add(J.Robot.Get());
            // Inspect the physical connection first so a dropped part is not
            // misreported as a mere tracking error when both happen together.
            if(auto* P=Parts.Find(J.Task.PartId);P&&J.Stage>=2&&J.Stage<=6&&UFactoryPhysicsConstraint::Broken(P->Grip))
            {Fault(TEXT("파지 연결 이상 · 부품 유지 실패"),&J);return;}
            FRobotControlFeedback Feedback;
            if(!J.Robot.IsValid()||!J.Robot->StepControlWithFeedback(Dt,Feedback))
            {
                if(J.Robot.IsValid()&&BeginRecovery(J,Feedback))continue;
                Fault(J.Task.Id+TEXT(" · 로봇 제어 실패 · ")+(J.Robot.IsValid()?J.Robot->LastStatus:TEXT("로봇 없음")),&J);return;
            }
            StepJob(J,Dt);if(!bRunning)return;
        }
        if(Done)
        {
            if(LineStage==ELineStage::Wheels)TransferTo(CabinDock,ELineStage::DockCabin);
            else {LineStage=ELineStage::Inspection;PhaseTime=StableTime=0;}

        }
    }
    UpdateWheelLaserVisual();
    R->Status=Summary();
}
void UFactoryChaosSimulation::TransferTo(const FTransform& Destination,ELineStage DockStage)
{
    CarriageTarget=MeasuredCarriage.GetLocation()+Destination.GetLocation()-MeasuredVehicle.GetLocation();
    LineStage=DockStage;PhaseTime=StableTime=0;Runtime()->RunState=EFactoryRunState::Transfer;
}
void UFactoryChaosSimulation::UpdateVacuumGrips(double Dt)
{
    ActualVacuumPressurePa=FMath::Max(0.,ActualVacuumPressurePa-VacuumLeakPerSecond*Dt);
    // The vacuum circuit continues to leak even with the station controller stopped.

    for(auto& Pair:Parts)
    {
        auto& Part=Pair.Value;
        if(!IsValid(Part.Grip))continue;
        const bool Door=Part.Type==TEXT("door");
        if(!Door&&Part.Type!=TEXT("Windshield")&&Part.Type!=TEXT("RearGlass"))continue;
        const double CapacityN=FMath::Min(ActualVacuumPressurePa,Part.Settings.VacuumPa)*4.*PI*.03*.03;
        if(CapacityN<=0.)
        {
            AFactoryPhysicsBody::Release(Part.Grip);
            continue;
        }
        Part.Grip->SetLinearBreakable(true,CapacityN*100.);
        Part.Grip->SetAngularBreakable(true,CapacityN*(Door?.15:.20)*10000.);
    }
}
UPhysicsConstraintComponent* FFactoryChaosPart::CreateAssemblyMount(AActor* Owner,AFactoryPhysicsBody& Car,const FTransform& Pose) const
{
    if(!Rigid.IsValid())return nullptr;
    const bool Wheel=Type==TEXT("wheel");
    const bool Glass=Type==TEXT("Windshield")||Type==TEXT("RearGlass");
    const double ForceN=Wheel?50000.:Glass?9000.:25000.;
    const double TorqueNm=Wheel?5000.:Glass?1200.:3500.;
    return AFactoryPhysicsBody::Connect(Owner,Rigid->Body,Car.Body,Pose,ForceN,TorqueNm);
}

bool FFactoryChaosPart::IsRetainedOn(const AFactoryPhysicsBody* Car) const
{
    if(!IsValid(Car)||!Rigid.IsValid()||!bMounted||UFactoryPhysicsConstraint::Broken(Mount))return false;
    UPrimitiveComponent *First=nullptr,*Second=nullptr;
    FName FirstBone,SecondBone;
    Mount->GetConstrainedComponents(First,FirstBone,Second,SecondBone);
    return (First==Rigid->Body.Get()&&Second==Car->Body.Get()) ||
           (Second==Rigid->Body.Get()&&First==Car->Body.Get());
}

bool UFactoryChaosSimulation::InspectProduct(FString& Detail) const
{
    if(CompletedTasks!=OperationCount()||Jobs.Num()!=FactoryTasks::Catalog().Num()){Detail=TEXT("생산 지시의 필수 작업 누락");return false;}
    auto Retained=[&](const FString& Id)
    {
        const auto* P=Parts.Find(Id);
        if(!P||!P->IsRetainedOn(Vehicle.Get())||IsValid(P->Grip)
            ||P->GripObservedAt<0||P->MountedObservedAt<P->GripObservedAt||P->CarriedDistanceCm<1.
            ||P->SampleTime<0||Clock-P->SampleTime>MaxSampleAge||P->SpeedMps>.02
            ||!P->Rigid->InCaptureRegion(FTransform::Identity,P->MountInVehicle*Vehicle->VisualPose(),P->Settings.PositionMm*.1,P->Settings.AngleDeg))
        {Detail=Id+TEXT(" · 장착 위치·속도·연결 확인 필요");return false;}
        if(const auto* Row=SeatRow(Id);Row && !Row->CheckVisuals(P->Rigid->VisualPose(),Detail))return false;
        const auto Datums=FFactorySeatDatumInspection::Measure(*P,Vehicle.Get(),Clock,MaxSampleAge);
        if(Datums.Count>0&&!Datums.Passed())
        {Detail=Id+TEXT(" · ")+Datums.Failure();return false;}
        const auto* Visual=P->Rigid->Visual.Get();
        const FTransform Physical=P->Rigid->VisualPose();
        if(!Visual||!Visual->IsVisible()||FVector::DistSquared(Visual->GetComponentLocation(),Physical.GetLocation())>FMath::Square(.05)
            ||Visual->GetComponentQuat().AngularDistance(Physical.GetRotation())>FMath::DegreesToRadians(.1)
            ||!Visual->GetComponentScale().Equals(Physical.GetScale3D(),.001)
            ||!AFactoryPhysicsBody::VisibleBounds(P->Rigid->Visual.Get()).IsValid)
        {Detail=Id+TEXT(" · 화면에 표시되는 부품 메시의 장착 위치 확인 필요");return false;}
        return true;
    };
    for(const auto& J:Jobs)if(!J.bComplete||!Retained(J.Task.PartId))return false;
    for(const auto& Id:ModuleSequence)if(!Retained(Id))return false;
    return true;
}
bool UFactoryChaosSimulation::PartPose(const FString& Id,FTransform& Pose) const
{const auto* P=Parts.Find(Id);if(!P||!P->Rigid.IsValid())return false;Pose=P->Rigid->VisualPose();return true;}
bool UFactoryChaosSimulation::WheelCloseupTarget(int32 PreferredIndex,int32& WheelIndex,
    FVector& Wheel,FVector& Hub,FQuat& BodyRotation,FString& Stage,int32* JobStage) const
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
        const bool Scanning=bRunning&&J.ActiveLaserStep!=INDEX_NONE;
        bool RecentScan=false;
        for(const auto& Reading:J.Laser)RecentScan|=Reading.SampleTime>=0&&Clock-Reading.SampleTime>=0&&Clock-Reading.SampleTime<2.;
        const int Rank=PreferredIndex!=INDEX_NONE?1:Scanning?5:RecentScan?4:(LineStage==ELineStage::Wheels&&!J.bComplete
            ?(J.Stage>=4&&J.Stage<=7?3:J.Stage>=1?2:1):0);
        if(!Selected||Rank>BestRank){Selected=&J;BestRank=Rank;WheelIndex=Index;}
    }
    if(!Selected)return false;
    if(JobStage)*JobStage=Selected->Stage;
    const FFactoryChaosPart* P=Parts.Find(Selected->Task.PartId);
    const FTransform VehiclePose=Vehicle->VisualPose();
    Wheel=P->Rigid->VisualPose().GetLocation();
    Hub=(Selected->TargetInVehicle*VehiclePose).GetLocation();
    BodyRotation=VehiclePose.GetRotation();
    static const TCHAR* Stages[]={TEXT("공급 접근"),TEXT("파지 확인"),TEXT("상승"),TEXT("운반"),
        TEXT("장착 정렬"),TEXT("직선 삽입"),TEXT("안착 검사"),TEXT("연결 유지 검사"),TEXT("툴 복귀")};
    Stage=Selected->bComplete?TEXT("완료"):LineStage!=ELineStage::Wheels?TEXT("휠 공정 대기")
        :Stages[FMath::Clamp(Selected->Stage,0,8)];
    return true;
}
bool UFactoryChaosSimulation::ActiveWheelLaserVisual(FVector& Origin,FVector& Center,FQuat& Rotation,float& Progress) const
{
    if(!bEnableFrontLeftLaser||!bRunning||LineStage!=ELineStage::Wheels||!Vehicle.IsValid())return false;
    for(const FFactoryChaosJob& J:Jobs)if(J.Task.Id==TEXT("wheel_fl")&&J.ActiveLaserStep!=INDEX_NONE)
    {
        Origin=J.LaserOrigin;Center=J.LaserAim;
        Rotation=Vehicle->VisualPose().GetRotation();
        Progress=FMath::Clamp(float((J.LaserRayIndex+J.LaserRayElapsed/.25)/5.),0.f,1.f);
        return true;
    }
    return false;
}
bool UFactoryChaosSimulation::DoorCloseupTarget(int32 PreferredIndex,int32& Index,FVector& Door,FVector& Hinge,
    FQuat& VehicleRotation,FString& Stage,int32& JobStage) const
{
    if(!Vehicle.IsValid())return false;
    if(PreferredIndex==INDEX_NONE&&DoorLaser.Active)PreferredIndex=DoorLaser.Index;
    const FFactoryChaosJob* Selected=nullptr;int Best=-1;
    for(const auto& J:Jobs)
    {
        if(J.Task.PartType!=TEXT("door"))continue;
        const int I=J.Task.Id.EndsWith(TEXT("fl"))?0:J.Task.Id.EndsWith(TEXT("rl"))?1:J.Task.Id.EndsWith(TEXT("fr"))?2:3;
        if(PreferredIndex!=INDEX_NONE&&PreferredIndex!=I)continue;
        const auto* P=Parts.Find(J.Task.PartId);if(!P||!P->Rigid.IsValid())continue;
        const int Rank=J.Task.Id==FailureTask?10:J.bComplete?0:J.bCommanded?4:J.Stage>=4?3:J.Stage>=1?2:1;
        if(!Selected||Rank>Best){Selected=&J;Best=Rank;Index=I;}
    }
    if(!Selected)return false;
    const auto& Part=Parts.FindChecked(Selected->Task.PartId);
    const FTransform Pose=Part.Rigid->VisualPose();
    const FBox Bounds=AFactoryPhysicsBody::VisibleBounds(Part.Rigid->Visual.Get());
    Door=Bounds.IsValid?Pose.TransformPosition(Bounds.GetCenter()):Pose.GetLocation();
    Hinge=(Part.DoorHingeInPart*Pose).GetLocation();
    VehicleRotation=Vehicle->VisualPose().GetRotation();JobStage=Selected->Stage;
    static const TCHAR* Names[]={TEXT("공급 접근"),TEXT("파지 확인"),TEXT("들어 올리기"),TEXT("운반"),
        TEXT("힌지 정렬"),TEXT("힌지 삽입"),TEXT("안착 확인"),TEXT("장착 유지 검사"),TEXT("공구 후퇴"),
        TEXT("복구 안정화"),TEXT("복구 후퇴"),TEXT("문 닫기"),TEXT("닫힘 유지 검사")};
    Stage=Selected->bComplete?TEXT("완료"):Names[FMath::Clamp(JobStage,0,12)];
    return true;
}
FString UFactoryChaosSimulation::DoorProgressSummary(int32 PreferredIndex) const
{
    int32 Index=INDEX_NONE,StageIndex=0;FVector Door,Hinge;FQuat Rotation;FString Stage;
    if(!DoorCloseupTarget(PreferredIndex,Index,Door,Hinge,Rotation,Stage,StageIndex))
        return TEXT("실행 후 문별 진행 단계를 표시합니다.");
    static const TCHAR* Ids[]={TEXT("door_fl"),TEXT("door_rl"),TEXT("door_fr"),TEXT("door_rr")};
    const auto* Job=Jobs.FindByPredicate([&](const FFactoryChaosJob& J){return J.Task.Id==Ids[Index];});
    if(!Job)return {};
    const bool Failed=FailureTask==Job->Task.Id&&!Failure.IsEmpty();
    const int Group=StageIndex<=1?0:StageIndex<=3?1:StageIndex<=6?2:StageIndex<=8?3:StageIndex<=10?2:4;
    static const TCHAR* Groups[]={TEXT("접근·파지"),TEXT("운반"),TEXT("힌지 정렬·삽입"),TEXT("연결·공구 후퇴"),TEXT("닫힘·유지 검사")};
    FString Out=FString::Printf(TEXT("%s · %s\n장착 결과: %s"),Groups[Group],*Stage,
        Job->bComplete?TEXT("완료"):Failed?TEXT("실패 · 완료되지 않음"):!bRunning?TEXT("정지 · 완료되지 않음"):TEXT("진행 중 · 아직 완료되지 않음"));
    Out+=FString::Printf(TEXT("\n단계 경과 %.1f s · 누적 경로 계획 대기 %.1f s · 재시도 %d/2"),Job->Elapsed,Job->PlannerWaitSeconds,Job->RecoveryAttempts);
    if(Failed)Out+=TEXT("\n실패: ")+Failure+TEXT("\n")+FailureEvidence;
    else if(!Failure.IsEmpty())Out+=TEXT("\n다른 작업 이상으로 공정 정지: ")+Failure;
    return Out;
}
bool UFactoryChaosSimulation::DoorInspectionFrame(int32 Index,FFactoryDoorInspectionView& View) const
{
    if(Index==INDEX_NONE)
    {int32 StageIndex=0;FVector Door,Hinge;FQuat Rotation;FString Stage;
        if(!DoorCloseupTarget(Index,Index,Door,Hinge,Rotation,Stage,StageIndex))return false;}
    if(Index<0||Index>3)return false;
    static const TCHAR* Ids[]={TEXT("door_fl"),TEXT("door_rl"),TEXT("door_fr"),TEXT("door_rr")};
    const auto* Job=Jobs.FindByPredicate([&](const auto& J){return J.Task.Id==Ids[Index];});
    const auto* Part=Job?Parts.Find(Job->Task.PartId):nullptr;if(!Part)return false;
    View.SampleTime=Part->SampleTime;View.Age=Clock-Part->SampleTime;
    View.Fresh=Part->SampleTime>=0&&View.Age>=0&&View.Age<=MaxSampleAge
        &&VehicleSampleTime>=0&&Clock-VehicleSampleTime<=MaxSampleAge;
    const bool Right=Index>=2,Rear=Index==1||Index==3;
    const FTransform Closed=Job->TargetInVehicle*MeasuredVehicle;
    const FTransform Expected=Job->Stage<11?FactoryDoorHinge::Present(Closed,Job->DoorHingeInTarget,
        FactoryDoorHinge::OpenRadians(Right,Rear)):Closed;
    const FTransform MeasuredHinge=Part->DoorHingeInPart*Part->Measured;
    const FTransform TargetHinge=Job->DoorHingeInTarget*Expected;
    View.Observed=MeasuredHinge.GetLocation();View.Target=TargetHinge.GetLocation();
    View.ErrorMm=FVector::Distance(View.Observed,View.Target)*10;
    View.AngleDeg=FMath::RadiansToDegrees(MeasuredHinge.GetRotation().AngularDistance(TargetHinge.GetRotation()));
    View.SpeedMps=Part->SpeedMps;
    auto Intact=[](UPhysicsConstraintComponent* C)
    {if(!IsValid(C))return false;if(const auto* Joint=Cast<UFactoryPhysicsConstraint>(C))return !Joint->bSolverBroken&&!Joint->bIntegrityLost;return !C->IsBroken();};
    View.Grip=Intact(Part->Grip);View.Mounted=Intact(Part->Mount);
    if(const auto* Grip=Cast<UFactoryPhysicsConstraint>(Part->Grip))View.GripGapMm=Grip->AnchorSeparationCm*10;
    return true;
}
FString UFactoryChaosSimulation::DoorInspectionSummary(int32 Index) const
{
    FFactoryDoorInspectionView View;if(!DoorInspectionFrame(Index,View))return TEXT("문 관측 대기 · 실행 후 표시");
    FString Out=FString::Printf(TEXT("가상 자세 관측 · 측정 %.2f s · 나이 %.0f / 허용 %.0f ms · %s"),
        View.SampleTime,View.Age*1000,MaxSampleAge*1000,View.Fresh?TEXT("유효"):TEXT("미측정/만료"));
    if(View.Fresh)Out+=FString::Printf(TEXT("\n힌지 위치 차이 %.2f mm · 각도 차이 %.2f도\n문 속도 %.3f m/s"),View.ErrorMm,View.AngleDeg,View.SpeedMps);
    Out+=FString::Printf(TEXT("\n파지 연결 %s · 장착 연결 %s"),View.Grip?TEXT("유지"):TEXT("없음/소실"),View.Mounted?TEXT("유지"):TEXT("없음/소실"));
    if(View.Grip)Out+=FString::Printf(TEXT(" · 파지점 이격 %.2f mm"),View.GripGapMm);
    return Out+TEXT("\n접근 중 차이는 장착 불량 판정이 아닙니다. 실제 영상 인식은 미연결입니다.");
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
bool UFactoryChaosSimulation::ReadWheelLaser(int32 Step,FFactoryChaosLaserReading& Reading,bool& Active) const
{
    Active=false;
    if(Step<0||Step>2||!bEnableFrontLeftLaser)return false;
    for(const auto& J:Jobs)if(J.Task.Id==TEXT("wheel_fl"))
    {
        Reading=J.Laser[Step];
        Active=bRunning&&J.ActiveLaserStep==Step;
        return true;
    }
    return false;
}
FString UFactoryChaosSimulation::ActiveProcessName() const
{
    if(!bRunning)return {};
    if(LineStage==ELineStage::Cabin && ModuleSequence.IsValidIndex(ModuleIndex))
        return FFactoryModuleStation::Group(ModuleSequence[ModuleIndex]);
    if(LineStage==ELineStage::DockCabin && ModuleSequence.IsValidIndex(ModuleIndex))
        return FFactoryModuleStation::UsesGlassArm(ModuleSequence[ModuleIndex])?TEXT("유리 도크 이송"):TEXT("시트 도크 이송");
    switch(LineStage)
    {
    case ELineStage::DockWheels:return TEXT("차체 반입");
    case ELineStage::Wheels:return TEXT("휠 장착");
    case ELineStage::DockDoors:return TEXT("도어 도크 이송");
    case ELineStage::Doors:return TEXT("도어 장착");
    case ELineStage::Inspection:return TEXT("최종 검사");
    case ELineStage::Outfeed:return TEXT("완성차 반출");
    default:return {};
    }
}
FString UFactoryChaosSimulation::Summary() const
{
    FString Out=FString::Printf(TEXT("Chaos 강체 %d개 · 작업 %d/%d · %.2f초\n차체 구동력 %.0f N · 진공 차압 %.0f Pa\n"),BodyCount,CompletedTasks,OperationCount(),Clock,AppliedTransportForceN,ActualVacuumPressurePa);
    if(Runtime()->bDoorOnlyPreview)Out+=TEXT("문 전용 시험 · 선행 부품은 시험 초기 상태 · 차량 전체 생산 결과 아님\n");
    if(!Failure.IsEmpty())Out+=Failure+TEXT("\n");
    const TCHAR* Phases[]={TEXT("휠 공정 반입"),TEXT("휠 장착"),TEXT("실내 공정 이송"),TEXT("시트·유리 장착"),TEXT("도어 공정 이송"),TEXT("도어 장착"),TEXT("최종 유지 검사"),TEXT("완성차 반출")};
    Out+=FString::Printf(TEXT("차체 %s · %s\n"),*ProductId.ToString(EGuidFormats::Digits).Left(8),Phases[static_cast<uint8>(LineStage)]);
    for(const FString Name:{FString(TEXT("후석 조립")),FString(TEXT("전석 조립")),FString(TEXT("고정 유리 장착"))})
    {
        const double* StartTime=GroupStart.Find(Name);
        if(!StartTime){Out+=Name+TEXT(" · 대기\n");continue;}
        const double* EndTime=GroupEnd.Find(Name);
        const TCHAR* State=EndTime?TEXT("완료"):bRunning?TEXT("진행 중"):TEXT("중단");
        const double Time=EndTime?*EndTime:bRunning?Clock:Runtime()->SimulationSeconds;
        Out+=FString::Printf(TEXT("%s · %s · %.1f초\n"),*Name,State,Time-*StartTime);
    }
    if(LineStage==ELineStage::Cabin&&ModuleSequence.IsValidIndex(ModuleIndex))
        Out+=FString(FFactoryModuleStation::Group(ModuleSequence[ModuleIndex]))+TEXT(" · ")+ModuleDisplayName(ModuleSequence[ModuleIndex])+TEXT(" · ")+Handler(ModuleSequence[ModuleIndex]).Status+TEXT("\n");
    const TCHAR* Stages[]={TEXT("공급 접근"),TEXT("파지 자세 확인"),TEXT("들어 올리기"),TEXT("장착 구역 운반"),TEXT("장착 전 정렬"),TEXT("직선 삽입"),TEXT("안착 검사"),TEXT("연결 유지 검사"),TEXT("툴 복귀"),TEXT("흔들림 감쇠"),TEXT("복구 후퇴"),TEXT("힌지 회전 · 도어 닫기"),TEXT("래치 무구동 유지 검사")};
    for(const auto& J:Jobs)
    {
        const auto* Spec=FactoryTasks::Find(J.Task.Id);
        Out+=FString::Printf(TEXT("%s · %s · %s · 복구 %d/2\n"),*Runtime()->ObjectName(J.Task.RobotId),Spec?*Spec->Label:*J.Task.Id,J.bComplete?TEXT("연결 유지 확인 완료"):Stages[FMath::Clamp(J.Stage,0,12)],J.RecoveryAttempts);
    }
    return Out+TEXT("\n체결은 유한 강도 구속 모델입니다. 볼트 축력·접착 경화·응력 품질은 미평가. 물성/충돌 형상은 가정값입니다.");
}
void UFactoryChaosSimulation::PublishInspection()
{
    auto* R=Runtime();if(!R)return;
    auto Publish=[&](FString Id,FString Label,FString Object,FString Unit,double Value,double SampleTime,bool Valid,bool Connected=true)
    {FFactorySensorValue V;V.Id=Id;V.Label=Label;V.ObjectId=Object;V.Unit=Unit;V.Value=Value;V.SampleTime=SampleTime;V.ClockTime=Clock;V.MaxAge=MaxSampleAge;V.Connected=IsPrepared()&&Connected;V.Valid=Valid;V.Source=TEXT("Chaos 실제 상태 / 이상적 가상 센서");R->Inspection().Publish(V);};
    auto PublishSource=[&](FString Id,FString Label,FString Object,FString Unit,double Value,double SampleTime,bool Valid,FString Source)
    {FFactorySensorValue V;V.Id=Id;V.Label=Label;V.ObjectId=Object;V.Unit=Unit;V.Value=Value;V.SampleTime=SampleTime;V.ClockTime=Clock;V.MaxAge=MaxSampleAge;V.Connected=IsPrepared();V.Valid=Valid;V.Source=Source;R->Inspection().Publish(V);};
    for(const auto& Pair:Parts)
    {
        const auto& P=Pair.Value;
        if(P.Supply||P.bFeedArrived)Publish(P.Id+TEXT(".arrived"),TEXT("공급 도착"),P.SensorRobotId,TEXT("0/1"),P.bFeedArrived?1.:0.,P.SampleTime,P.SampleTime>=0.,P.Settings.SensorsConnected);
        if(!P.SensorRobotId.IsEmpty())
        {
            const auto Key=P.SensorRobotId+TEXT(".")+P.Id;
            const bool Held=IsValid(P.Grip)&&!UFactoryPhysicsConstraint::Broken(P.Grip);
            Publish(Key+TEXT(".error"),P.Id+TEXT(" · 장착 오차"),P.SensorRobotId,TEXT("mm"),P.ErrorMm,P.SampleTime,P.SampleTime>=0.,P.Settings.SensorsConnected);
            Publish(Key+TEXT(".grip"),P.Id+TEXT(" · 파지 감지"),P.SensorRobotId,TEXT("0/1"),Held?1.:0.,Clock,true,P.Settings.SensorsConnected);
            FVector Force=FVector::ZeroVector,Torque=FVector::ZeroVector;
            if(Held)P.Grip->GetConstraintForce(Force,Torque);
            Publish(Key+TEXT(".grip_load"),P.Id+TEXT(" · 그리퍼 반력"),P.SensorRobotId,TEXT("N"),Force.Size()/100.,Clock,!Force.ContainsNaN(),P.Settings.SensorsConnected);
            if(P.Type==TEXT("door")||P.Type==TEXT("Windshield")||P.Type==TEXT("RearGlass"))
                Publish(Key+TEXT(".vacuum"),P.Id+TEXT(" · 공급 진공 차압"),P.SensorRobotId,TEXT("Pa"),FMath::Min(ActualVacuumPressurePa,P.Settings.VacuumPa),Clock,true,P.Settings.SensorsConnected);
        }
        Publish(P.Id+TEXT(".speed"),TEXT("부품 속도"),P.Id,TEXT("m/s"),P.SpeedMps,P.SampleTime,P.Rigid.IsValid());
        Publish(P.Id+TEXT(".pose_error"),TEXT("장착점 위치 오차"),P.Id,TEXT("mm"),P.ErrorMm,P.SampleTime,P.Rigid.IsValid());
        if(ModuleSequence.Contains(P.Id)||P.Id.StartsWith(TEXT("part_")))
        {
            const bool Fresh=P.SampleTime>=0&&Clock-P.SampleTime<=MaxSampleAge;
            PublishSource(P.Id+TEXT(".angle_error"),TEXT("장착점 각도 오차"),P.Id,TEXT("°"),
                FMath::RadiansToDegrees(P.Measured.GetRotation().AngularDistance(P.MeasuredTarget.GetRotation())),
                P.SampleTime,Fresh,P.ObservationSource);
            PublishSource(P.Id+TEXT(".carried_distance"),TEXT("파지 중 최대 변위"),P.Id,TEXT("cm"),
                P.CarriedDistanceCm,P.SampleTime,Fresh&&P.GripObservedAt>=0,P.ObservationSource);
        }
    }
    static const TCHAR* LaserNames[]={TEXT("dock"),TEXT("premount"),TEXT("final")};
    for(const FFactoryChaosJob& J:Jobs)if(J.Task.Id==TEXT("wheel_fl"))
        for(int I=0;I<3;++I)
        {
            const auto& L=J.Laser[I];
            const FString Prefix=FString(TEXT("chaos.wheel_fl.laser."))+LaserNames[I];
            PublishSource(Prefix+TEXT(".hits"),TEXT("레이저 명중 수"),J.Task.PartId,TEXT("/5"),
                L.HitCount,L.SampleTime,L.bValid,TEXT("Chaos 강체 기반 가상 8 cm 스캔 프록시"));
            PublishSource(Prefix+TEXT(".residual_mm"),TEXT("레이저 중심 잔차"),J.Task.PartId,TEXT("mm"),
                L.ResidualMm,L.SampleTime,L.bValid,TEXT("Chaos 강체 기반 가상 8 cm 스캔 프록시"));
        }
    static const TCHAR* DoorIds[]={TEXT("door_fl"),TEXT("door_rl"),TEXT("door_fr"),TEXT("door_rr")};
    for(int32 Index=0;Index<4;++Index)
    {
        FFactoryDoorInspectionView View;if(!DoorInspectionFrame(Index,View))continue;
        const FString Prefix=FString(TEXT("chaos."))+DoorIds[Index];
        const FString Object=FString(TEXT("part_"))+DoorIds[Index];
        PublishSource(Prefix+TEXT(".hinge_error"),TEXT("문 힌지 위치 차이"),Object,TEXT("mm"),View.ErrorMm,View.SampleTime,View.Fresh,TEXT("가상 자세 관측 / 현재 공정 목표 기준"));
        PublishSource(Prefix+TEXT(".hinge_angle"),TEXT("문 힌지 각도 차이"),Object,TEXT("도"),View.AngleDeg,View.SampleTime,View.Fresh,TEXT("가상 자세 관측 / 현재 공정 목표 기준"));
        PublishSource(Prefix+TEXT(".grip_gap"),TEXT("문 파지 연결점 이격"),Object,TEXT("mm"),View.GripGapMm,Clock,View.Grip,TEXT("Chaos 구속 관측 / 체결력 센서 아님"));
    }
    PublishSource(TEXT("chaos.vehicle.pose_age"),TEXT("차체 자세 관측 나이"),TEXT("vehicle_1"),TEXT("s"),
        VehicleSampleTime>=0?Clock-VehicleSampleTime:0,VehicleSampleTime,VehicleSampleTime>=0,VehicleObservationSource);
    PublishSource(TEXT("chaos.carriage.pose_age"),TEXT("운반대 자세 관측 나이"),TEXT("carriage_1"),TEXT("s"),
        CarriageSampleTime>=0?Clock-CarriageSampleTime:0,CarriageSampleTime,CarriageSampleTime>=0,CarriageObservationSource);
    PublishSource(TEXT("chaos.transport"),TEXT("차체 모터 적용 힘"),TEXT("vehicle_1"),TEXT("N"),AppliedTransportForceN,Clock,IsPrepared(),TEXT("Chaos 모터 명령"));
    PublishSource(TEXT("chaos.vacuum"),TEXT("흡착 차압 · 누설 모델"),TEXT("vehicle_1"),TEXT("Pa"),ActualVacuumPressurePa,Clock,IsPrepared(),TEXT("Chaos 진공 모델"));
}
void UFactoryChaosSimulation::EndPlay(const EEndPlayReason::Type Reason){Clear();Super::EndPlay(Reason);}

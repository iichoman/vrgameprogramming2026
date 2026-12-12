#include "FactoryChaosSimulation.h"
#include "FactoryP2Line.h"
#include "FactoryBakedCollision.h"
#include "FactoryPipeline.h"
#include "FactoryPhysicsBody.h"
#include "FactoryExperimentSettings.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "FactoryPhysicsConstraint.h"
#include "FactoryRuntime.h"
#include "FactoryWheelRecovery.h"
#include "FactoryAssemblyEquipment.h"
#include "AutonomousAssemblyLine.h"
#include "WheelAssemblyCell.h"
#include "DoorAssemblyCell.h"
#include "AssemblyPartPhysicsComponent.h"
#include "CamryAssembly.h"
#include "DoorPoseComponent.h"
#include "FactoryCabinArm.h"
#include "FactoryDoorPort.h"
#include "DoorGripperGeometry.h"
#include "FactoryDoorHinge.h"
#include "VehicleProcessTest.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"
#include "RobotMotionPlanner.h"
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
#include "Misc/ScopeExit.h"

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
        {AFactoryFoldingBench::PartId,TEXT("접이식 후석 전체")},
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

UFactoryChaosSimulation::~UFactoryChaosSimulation() = default;

UFactoryChaosSimulation::UFactoryChaosSimulation()
{PrimaryComponentTick.bCanEverTick=true;PrimaryComponentTick.TickGroup=TG_PrePhysics;}
AFactoryRuntime* UFactoryChaosSimulation::Runtime() const {return Cast<AFactoryRuntime>(GetOwner());}
AFactoryPhysicsBody* UFactoryChaosSimulation::AddBody(USceneComponent* Root,const FString& Id,double Mass,FBox Bounds)
{
    if(!Root||!Bounds.IsValid)return nullptr;
    const auto* Stock=Cast<AFactoryFoldingBench>(Root->GetOwner());
    if(!ResetVisuals.ContainsByPredicate([&](const auto& Saved){return Saved.Key.Get()==Root;}))
        ResetVisuals.Add({Root,Stock?Stock->SupplyResetPose():Root->GetComponentTransform()});
    FActorSpawnParameters P;P.Owner=GetOwner();P.ObjectFlags|=RF_Transient;
    P.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    auto* B=GetWorld()->SpawnActor<AFactoryPhysicsBody>(P);if(!B)return nullptr;
    // Apply the first product's installed-shell filter while the body is still a
    // single primitive. Changing it after installing the detailed shell updates every shape.
    if(bUsesMountedChannel && Id==TEXT("vehicle_1"))
    {
        B->Body->SetCollisionObjectType(MountedChannel);
        B->Body->SetCollisionResponseToChannel(MountedChannel,ECR_Ignore);
    }
    if(!B->Configure(Root,Id,Mass,Bounds)){B->Destroy();return nullptr;}
    ApplyFactoryContactMaterial(*B,ContactFriction,ContactRestitution);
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
        if(NewBody->Body->GetCollisionObjectType()!=MountedChannel)
            NewBody->Body->SetCollisionObjectType(MountedChannel);
        if(NewBody->Body->GetCollisionResponseToChannel(MountedChannel)!=ECR_Ignore)
            NewBody->Body->SetCollisionResponseToChannel(MountedChannel,ECR_Ignore);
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
        Detached->Body->SetCollisionResponseToChannel(MountedChannel,ECR_Block);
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
    ReleaseObservationVisuals();
    for(UFactoryChaosSimulation* Other:Following)if(IsValid(Other)){Other->Clear();Other->DestroyComponent();}
    OpticalQueue.Reset();
    FaultProduct.Reset();FaultPartId.Reset();bResumeThisProduct=false;RecoveryEvents.Reset();
    Following.Reset();Pipeline.Reset();WaitingDock.Reset();bShipped=false;LineNumber=0;AdmittedAt=DockWaitSeconds=0.;
    for(auto Bed:TransferBeds)if(Bed.IsValid())Bed->DestroyComponent();
    TransferBeds.Reset();
    bRunning=false;bStockStaged=false;bUsesMountedChannel=false;
    SeatHandler.Clear();RightSeatHandler.Clear();GlassHandler.Clear();GroupStart.Reset();GroupEnd.Reset(); ModuleSequence.Reset(); ModuleIndex=0;FrontSeats={};ProductId.Invalidate();
    if(!LineOwner.IsValid())for(auto R:Robots)if(R.IsValid()){R->Halt();R->ReleaseChaos();}
    Robots.Reset();ParkedDoorArms.Reset();
    ReleaseProductBodies();Parts.Reset();
    // Explicit experiment reset only; never used by Stop/Fault or successful assembly.
    for(auto& P:ResetVisuals)if(P.Key.IsValid())P.Key->SetWorldTransform(P.Value,false,nullptr,ETeleportType::TeleportPhysics);
    for(auto Mesh:ShippedMeshes)if(Mesh.IsValid())Mesh->SetVisibility(true);
    for(const auto& Pair:ShippedCollision)if(Pair.Key.IsValid())Pair.Key->SetCollisionEnabled(Pair.Value);
    ShippedMeshes.Reset();ShippedCollision.Reset();
    FrontRow.Reset();RearRow.Reset();RearSeatParts.Reset();
    FrontSeatAttachments.Reset();
    VehicleSampleTime=CarriageSampleTime=-1;VehicleObservationSource.Empty();CarriageObservationSource.Empty();
    ResetVisuals.Reset();Jobs.Reset();BodyCount=CompletedTasks=0;Clock=PhaseTime=StableTime=TotalMassKg=0;LastSample=FinalInspectionAt=-1.;LineStage=ELineStage::DockWheels;Failure.Empty();
}
void UFactoryChaosSimulation::ReleaseProductBodies()
{
    ClearWheelRecovery();
    ReleaseObservationVisuals();
    ClearInstalledPairs();
    for(auto& Pair:Parts)
    {
        auto& P=Pair.Value;
        AFactoryPhysicsBody::Release(P.Grip);AFactoryPhysicsBody::Release(P.Mount);AFactoryPhysicsBody::Release(P.Supply);
    }
    for(auto*& Joint:Connections)AFactoryPhysicsBody::Release(Joint);
    Connections.Reset();ChassisClamp.Reset();
    if(FoldingBench.IsValid())FoldingBench->ReturnSupply(bShipped);
    FoldingBench.Reset();
    for(int32 I=Bodies.Num()-1;I>=0;--I)if(Bodies[I].IsValid())Bodies[I]->Destroy();
    Bodies.Reset();Vehicle.Reset();Carriage.Reset();
    for(auto Visual:ProductVisuals)if(Visual.IsValid())Visual->Destroy();
    ProductVisuals.Reset();
}
bool UFactoryChaosSimulation::Prepare()
{
    auto* R=Runtime();auto* L=R?R->TestAssemblyLine.Get():nullptr;auto* W=L?L->WheelCell.Get():nullptr;
    bSplitSeatHandlers=R && R->bAssembleRearSeatAsRow;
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
    CabinDock=GlassDock=WheelStation;
    // Resolve both stops once per stock capture, including the initial pickup
    // poses. A follower uses the very same transforms as the lead vehicle.
    const FVector Baseline=DoorStation.GetLocation()-WheelStation.GetLocation();
    const double Pitch=R->Layout.P2PitchCm;
    const FVector Unit=Baseline.GetSafeNormal();
    CabinDock.AddToTranslation(Pitch>0.?Unit*(FactoryP2Line::Seat*Pitch):Baseline*.50);
    GlassDock.AddToTranslation(Pitch>0.?Unit*(FactoryP2Line::Glass*Pitch):Baseline*.73);
    AVehicleProcessModule* RearSeat=nullptr;
    for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)
        if(It->VehicleFrame==Car&&It->ModuleId==TEXT("Seat_Rear")){RearSeat=*It;break;}
    if(!RearSeatParts.Build(RearSeat,Failure))return false;
    FString Cases;
    const bool RowExperiment=!R->bAssembleRearSeatAsRow && FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest"))
        && (FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleCase="),Cases,false)
            || FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleCases="),Cases,false)) && Cases.Contains(TEXT("_Row"));
    if(R->bAssembleRearSeatAsRow)
    {
        FoldingBench=AFactoryFoldingBench::Build(Car,Failure);
        if(!FoldingBench.IsValid())return false;
    }
    if(RowExperiment)
    {
        if(!RearRow.Build(Car,false,Failure)||!FrontRow.Build(Car,true,Failure))return false;
        ModuleSequence.Append({TEXT("module:Seat_Front_Row"),TEXT("module:Seat_Rear_Row"),TEXT("module:Windshield"),TEXT("module:RearGlass")});
    }
    else
    {
        for(bool Glass:{false,true})ModuleSequence.Append(FFactoryModuleStation::DefaultPorts(Glass,R->bAssembleRearSeatAsRow));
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
    if(!R->bAssembleRearSeatAsRow)AddTransferBed(RailEnd,RailEnd+RailAxis*350.,75.);
    auto* Rail=AFactoryPhysicsBody::Connect(GetOwner(),Carriage->Body,nullptr,FTransform(FRotationMatrix::MakeFromX(RailAxis).ToQuat(),Carriage->GetActorLocation()));
    Rail->SetLinearXLimit(LCM_Free,0);Connections.Add(Rail);
    ChassisClamp=AFactoryPhysicsBody::Connect(GetOwner(),Vehicle->Body,Carriage->Body,Vehicle->GetActorTransform(),100000,100000);
    Connections.Add(ChassisClamp.Get());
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
        if(S.WheelIndex>=0&&W->WheelProperties.IsValidIndex(S.WheelIndex))
        {P.WheelRadiusM=W->WheelProperties[S.WheelIndex].OuterRadiusM;P.WheelWidthM=W->WheelProperties[S.WheelIndex].WidthM;}
        FTransform Pickup=B->VisualPose();
        const bool CaseWheel=S.Id==SingleWheelCase;
        const FVector Shift=CaseWheel&&!bStockWheelFixture?WheelStation.GetUnitAxis(EAxis::X)*-30.:FVector::ZeroVector;
        Pickup.AddToTranslation(Shift);
        if(!ConfigureFeed(P,Pickup)){Failure=TEXT("부품 공급축 구성 실패 · ")+P.Id;return false;}
        if(CaseWheel)
        {
            ShiftedSupplyCentre=P.FeedGoal;DefaultSupplyCentre=P.FeedGoal-Shift;
            if(!bStockWheelFixture)AddWheelCaseJig(P.FeedGoal,(P.MountInVehicle*WheelStation).TransformPosition(B->ShapeInVisual.GetLocation()));
        }
        Parts.Add(P.Id,P);
    }
    for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)if(It->VehicleFrame==Car)
    {
        It->SetActorTickEnabled(false);
        const FString Id=It->ModuleId.ToString();
        if (FrontRow.Contains(*It) || RearRow.Contains(*It)) continue;
        if(FoldingBench.IsValid() && Id.StartsWith(TEXT("Seat_Rear_")) && Id!=TEXT("Seat_Rear_Fixtures"))
        {It->SetActorHiddenInGame(true);It->SetActorEnableCollision(false);continue;}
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
        if(PartId==AFactoryFoldingBench::PartId)Mass=AFactoryFoldingBench::TransportMassKg;
        if(Id==AFactoryFoldingBench::JigId)Mass=6.;
        const bool Handled=ModuleSequence.Contains(PartId);
        if(!Bounds.IsValid) {
            if(Handled){Failure=TEXT("작업 부품 메시 누락 · ")+PartId;return false;}
            continue;
        }
        auto* B=AddBody(It->GetRootComponent(),PartId,Mass,Bounds);
        if(!B){Failure=TEXT("부품 충돌 형상 생성 실패 · ")+PartId;return false;}
        B->PrimaryActorTick.AddPrerequisite(Vehicle.Get(),Vehicle->PrimaryActorTick);
        FFactoryChaosPart P;P.Id=PartId;P.Type=Id;P.Rigid=B;
        if(PartId==AFactoryFoldingBench::PartId)
        {
            P.FoldingSeat=FoldingBench;
            // Docking lugs on the two carrier rails in cassette-local cm.
            AFactoryFoldingBench::AppendDatums(P.RowDatums);
        }
        if (Row)
            for (const auto& Member:Row->Members)
                FFactorySeatDatumInspection::AppendPoints(Member.Module->ModuleId.ToString(),Member.Module->MeshOffsetCm,Member.InRow,P.RowDatums);
        P.MountInVehicle=It->bHasReferencePose?It->ReferencePoseInVehicle:
            It->GetActorTransform().GetRelativeTransform(Car->GetActorTransform());
        if(Handled)
        {
            const auto* Equipment=R->CabinArmFor(PartId);
            if(!Equipment){Failure=TEXT("작업 로봇 누락 · ")+PartId;return false;}
            P.SensorRobotId=Equipment->ItemId;
            if(const auto* Item=R->Layout.Find(P.SensorRobotId))P.Settings=Item->Robot;
        }
        if(Handled)
        {
            if(!ConfigureFeed(P,FFactoryModuleStation::SupplyPose(PartId,ModuleDock(PartId),P.MountInVehicle,
                R->bAssembleRearSeatAsRow?P.Rigid.Get():nullptr))){Failure=TEXT("공급대 연결 실패 · ")+PartId;return false;}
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
    if(FoldingBench.IsValid())
    {
        const auto* Dock=Parts.Find(FString(TEXT("module:"))+AFactoryFoldingBench::JigId);
        if(!Dock || !Dock->Rigid.IsValid() || !Dock->Mount){Failure=TEXT("접이식 후석 안착 지그 누락");return false;}
        FoldingBench->BindJig(Dock->Rigid.Get(),Dock->Mount);
    }
    ActualVacuumPressurePa=VacuumPressurePa;
    RefreshSeatDockPlans();
    OpticalQueue.Insert(Vehicle,0);
    BodyCount=Bodies.Num()+Robots.Num()*6;CarriageTarget=Carriage->Body->GetComponentLocation()+WheelStation.GetLocation()-Vehicle->VisualPose().GetLocation();
    return true;
}
void UFactoryChaosSimulation::RefreshSeatDockPlans()
{
    if(!Vehicle.IsValid() || !Runtime()->bAssembleRearSeatAsRow || !SingleWheelCase.IsEmpty() ||
        FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosWheelsOnly")))return;
    TSet<FString> Scheduled;
    for(const auto& Id:ModuleSequence)
    {
        auto* Arm=Runtime()->CabinArmFor(Id);
        if(!Arm || !FFactoryModuleStation::TracksRigidSeat(Id))continue;
        auto* Waiting=Parts.Find(Id);
        if(!Waiting)continue;
        if(Waiting->bMounted || Waiting->AutomaticPath.IsSet()){Scheduled.Add(Id);continue;}
        auto& Work=*Waiting;
        const FTransform Dock=ModuleDock(Id);
        TMap<const AFactoryPhysicsBody*,FTransform> BodyFrames;
        BodyFrames.Add(Vehicle.Get(),Vehicle->ShapeInVisual*Dock);
        for(const auto& Pair:Parts)
        {
            const auto& P=Pair.Value;
            if(!P.Rigid.IsValid())continue;
            if(P.bMounted || Scheduled.Contains(P.Id) || P.Type==TEXT("wheel"))
                BodyFrames.Add(P.Rigid.Get(),P.Rigid->ShapeInVisual*(P.MountInVehicle*Dock));
        }
        BodyFrames.Add(Work.Rigid.Get(),Work.Rigid->ShapeInVisual*Work.SupplyDatum);
        const bool Auto=Runtime()->IsAutoPathPlanningEnabled() || FParse::Param(FCommandLine::Get(),TEXT("FactorySeatSurvey")) ||
            FParse::Param(FCommandLine::Get(),TEXT("FactoryPlanSeatIngress"));
        FFactoryModuleStation::PrepareAtDock(Work,Dock,*Arm,BodyFrames,Auto);
        OpticalQueue.AddUnique(Work.Rigid);
        if(Pipeline)for(auto& Stock:Pipeline->Stock)if(Stock.Id==Id)Stock.DockPlan=Work.DockPlan;
        Scheduled.Add(Id);
    }
    for(UFactoryChaosSimulation* Other:Following)if(IsValid(Other))Other->RefreshSeatDockPlans();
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
    P.RecoveryNominalTCP=P.TCPInPart;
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
    P.SupplyDatum=Inlet;
    Inlet.AddToTranslation(-P.FeedAxis*35.);
    B->ResetPose(Inlet); // Initial condition before the line starts.
    P.FeedGoal=B->Body->GetComponentLocation()+P.FeedAxis*35.;
    FVector BedStart=B->Body->GetComponentLocation();BedStart.Z=B->Body->Bounds.GetBox().Min.Z-3.;
    AddTransferBed(BedStart-P.FeedAxis*15.,BedStart+P.FeedAxis*50.,40.);
    return ConnectFeedRail(P);
}
bool UFactoryChaosSimulation::ConnectFeedRail(FFactoryChaosPart& P)
{
    auto* B=P.Rigid.Get();
    P.FeedStartedAt=Clock;
    const FTransform Axis(FRotationMatrix::MakeFromX(P.FeedAxis).ToQuat(),B->Body->GetComponentLocation());
    P.Supply=AFactoryPhysicsBody::Connect(GetOwner(),B->Body,nullptr,Axis);
    if(!P.Supply)return false;
    P.Supply->SetLinearXLimit(LCM_Free,0.);
    return true;
}
bool UFactoryChaosSimulation::RearDoorPending(const FString& TaskId) const
{
    const TCHAR* Rear=TaskId==TEXT("door_fl")?TEXT("door_rl"):TaskId==TEXT("door_fr")?TEXT("door_rr"):nullptr;
    return Rear && Jobs.ContainsByPredicate([&](const FFactoryChaosJob& Job){return !Job.bComplete && Job.Task.Id==Rear;});
}
void UFactoryChaosSimulation::AdvanceFeeds(double Dt)
{
    for(auto& Pair:Parts)
    {
        auto& P=Pair.Value;
        if(!SingleWheelCase.IsEmpty()&&P.Id!=TEXT("part_")+SingleWheelCase)continue;
        if(!P.Supply||P.bFeedArrived||!P.Rigid.IsValid())continue;
        auto* B=P.Rigid->Body.Get();
        // Front and rear doors share a side aisle. Keep the waiting panel at the
        // measured infeed stop until the rear arm has cleared and parked.
        const auto* DoorJob=P.Type==TEXT("door") && Runtime()->bAssembleRearSeatAsRow?
            Jobs.FindByPredicate([&](const FFactoryChaosJob& J){return J.Task.PartId==P.Id;}):nullptr;
        const bool Waiting=DoorJob && RearDoorPending(DoorJob->Task.Id);
        if(Waiting)P.FeedStartedAt=Clock;
        const FVector Stop=Waiting?P.FeedGoal-P.FeedAxis*35.:P.FeedGoal;
        const double Dist=FVector::DotProduct(Stop-B->GetComponentLocation(),P.FeedAxis);
        const double Speed=FVector::DotProduct(B->GetPhysicsLinearVelocity(),P.FeedAxis);
        const double Demand=bRunning?FMath::Clamp(5.*Dist,-25.,25.):0.;
        if(bRunning&&FMath::Abs(Dist)<3.)
            P.FeedIntegral=FMath::Clamp(P.FeedIntegral+Dist*Dt,-40.,40.);
        const double Force=FMath::Clamp(P.Rigid->MassKg*((Demand-Speed)*18.+P.FeedIntegral*12.),-50000.,50000.);
        // The guided nest supports the load while travelling across the pickup floor.
        B->AddForce(FVector::UpVector*(-GetWorld()->GetGravityZ()*P.Rigid->MassKg));
        B->AddForce(P.FeedAxis*Force);
        if(bRunning&&!Waiting&&FMath::Abs(Dist)<.08&&FMath::Abs(Speed)<.30)
        {
            AFactoryPhysicsBody::Release(P.Supply);
            P.Supply=AFactoryPhysicsBody::Connect(GetOwner(),B,nullptr,B->GetComponentTransform());
            if(!P.Supply){Fault(TEXT("픽업 정지구 연결 실패 · ")+P.Id,nullptr,P.Id);return;}
            P.bFeedArrived=true;
            UE_LOG(LogTemp,Display,TEXT("FACTORY_FEED_ARRIVED %s t=%.2f error_mm=%.2f speed_cm_s=%.2f"),*P.Id,Clock,10.*Dist,Speed);
        }
        else if(bRunning&&Clock-P.FeedStartedAt>30.)
        {
            Fault(FString::Printf(TEXT("부품 공급 위치 미도착 · %s · 잔차 %.2f cm · 속도 %.2f cm/s · 접촉 %s"),*P.Id,Dist,Speed,*P.Rigid->LastContact),nullptr,P.Id);return;
        }
    }
}
bool UFactoryChaosSimulation::StageFirstProduct(bool bWaitForOrder)
{
    if(bStockStaged)return true;
    if(bRunning || Pipeline || !Runtime() || !Runtime()->CanEdit())return false;
    Clear();
    const double Began=FPlatformTime::Seconds();
    if(!Prepare())
    {
        const FString Reason=Failure;
        Clear();
        Failure=Reason;
        return false;
    }
    // Constraints are constructed on dynamic bodies. Park them before the first
    // world step so gravity, contacts and the carriage cannot consume an order.
    if(bWaitForOrder)
    {
        for(auto Body:Bodies)Body->EnableDynamics(false);
        for(auto Robot:Robots)Robot->ChaosPhysics->ActivatePhysics(false);
    }
    PreparationWallSeconds=FPlatformTime::Seconds()-Began;
    UE_LOG(LogTemp, Display, TEXT("FACTORY_STOCK_READY chassis_cm=%s wheel_dock_cm=%s load_count=%d collision_loads=%d collision_cooks=%d wall_s=%.3f"),
        *Vehicle->VisualPose().GetLocation().ToCompactString(), *WheelStation.GetLocation().ToCompactString(),
        Bodies.Num(), FactoryBakedCollision::LoadedCount(), FactoryBakedCollision::CookCount(), PreparationWallSeconds);
    bStockStaged=true;
    return true;
}

bool UFactoryChaosSimulation::ApplyCabinRecipe(FString& Error)
{
    if(ModuleSequence.Contains(TEXT("module:Seat_Front_Row")))return true; // legacy paired-seat experiment
    auto* R=Runtime();
    TArray<FString> Ordered;
    for(const auto* Arm:{R->SeatArm.Get(),R->RightSeatArm.Get(),R->GlassArm.Get()})
    {
        if(!Arm)continue;
        const bool Glass=Arm==R->GlassArm.Get();
        const auto* Item=Arm?R->Layout.Find(Arm->ItemId):nullptr;
        if(!Item){Error=Glass?TEXT("유리 로봇 누락"):TEXT("시트 로봇 누락");return false;}
        const auto Required=R->CabinPortsFor(Arm->GetDefinition().TypeId);
        const auto& Ports=Item->Robot.CabinPorts.IsSet()?Item->Robot.CabinPorts.GetValue():Required;
        if(Ports.Num()!=Required.Num()||Required.ContainsByPredicate([&](const auto& P){return !Ports.Contains(P);}))
        {Error=Item->DisplayName()+TEXT(" · 작업 부품 또는 장착점 미할당");return false;}
        if(!Glass&&!R->bAssembleRearSeatAsRow&&(!Ports[0].Contains(TEXT("Seat_Front"))||!Ports[1].Contains(TEXT("Seat_Front"))))
        {Error=TEXT("좌·우 앞좌석을 후석보다 먼저 할당하세요.");return false;}
        if(Arm==R->RightSeatArm.Get() && Ordered.Contains(TEXT("module:Seat_Folding_Bench")))
            Ordered.Insert(Ports[0],Ordered.IndexOfByKey(TEXT("module:Seat_Folding_Bench")));
        else Ordered.Append(Ports);
    }
    if(R->bAssembleRearSeatAsRow)
    {
        const int32 Rear=Ordered.IndexOfByKey(TEXT("module:Seat_Folding_Bench"));
        const int32 Left=Ordered.IndexOfByKey(TEXT("module:Seat_Front_L"));
        const int32 Right=Ordered.IndexOfByKey(TEXT("module:Seat_Front_R"));
        if(Left==INDEX_NONE || Right==INDEX_NONE || Rear<=FMath::Max(Left,Right))
        {Error=TEXT("좌우 앞좌석을 모두 배정한 뒤 접이식 후석을 배정하세요.");return false;}
    }
    ModuleSequence=MoveTemp(Ordered);
    for(const auto& Id:ModuleSequence)
    {
        auto& Part=Parts.FindChecked(Id);
        if(const auto* Item=R->Layout.Find(Part.SensorRobotId))Part.Settings=Item->Robot;
    }
    return true;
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
    R->bStockPlacementPending=false;
    if(!StageFirstProduct(false)){R->Status=TEXT("Chaos 초기화 실패 · ")+Failure;return false;}
    if(!ApplyCabinRecipe(Error)){R->Status=Error;return false;}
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
        P->NominalGrip=P->TCPInPart;P->MountInVehicle=J.TargetInVehicle;P->SensorRobotId=J.Task.RobotId;
        if(const auto* I=R->Layout.Find(J.Task.RobotId))P->Settings=I->Robot;
    }
    if(R->bDoorOnlyPreview)
    {
        if(!InstallStationTestFixture(ModuleSequence))
        {const FString Reason=Failure;Clear();R->Status=TEXT("문 시험 초기화 실패 · ")+Reason;return false;}
        ModuleSequence.Reset();ModuleIndex=0;
        LineStage=ELineStage::DockDoors;
        CarriageTarget=Carriage->Body->GetComponentLocation();
        LastSample=-1;Sample();
    }
    const auto ApplyMass=[&](AFactoryPhysicsBody& Body,double Mass)
    {
        if(Body.MassKg==Mass)return;
        TotalMassKg+=Mass-Body.MassKg;Body.MassKg=Mass;
        Body.Body->SetMassOverrideInKg(NAME_None,Mass,true);
    };
    ApplyMass(*Vehicle.Get(),ChassisMassKg-FFactoryFrontSeatAttachments::LeftPatchKg-FFactoryFrontSeatAttachments::RightPatchKg);
    ApplyMass(*Carriage.Get(),CarriageMassKg);
    ActualVacuumPressurePa=VacuumPressurePa;
    for(auto B:Bodies)
    {
        ApplyFactoryContactMaterial(*B.Get(),ContactFriction,ContactRestitution);
        B->EnableDynamics(true);
    }
    for(auto Robot:Robots)Robot->ChaosPhysics->ActivatePhysics(true);
    bStockStaged=false;
    TransferSeconds=AssemblySeconds=0.;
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
    BeginLineIfEnabled();
    R->Status=TEXT("Chaos · 힘 구동 차체 반입 / 실제 위치·속도 확인");return true;
}
void UFactoryChaosSimulation::Stop()
{
    auto* Root=LineRoot();
    Root->HoldProduct();for(UFactoryChaosSimulation* Other:Root->Following)Other->HoldProduct();
    for(auto R:Root->Robots)if(R.IsValid())R->Halt();
    Root->SeatHandler.Hold();Root->RightSeatHandler.Hold();Root->GlassHandler.Hold();
    if(auto* R=Runtime()){R->RunState=EFactoryRunState::Stopped;R->bNeedsPanel=true;R->Status=TEXT("정지 · 모터 제동/자세 유지 · 중력과 접촉은 계속 계산");}
}
void UFactoryChaosSimulation::HoldProduct()
{
    if(!bRunning)return;
    bResumeThisProduct=true;SuspendedCarriageTarget=CarriageTarget;
    if(bRunning)FinishExperimentRun(TEXT("사용자 정지"));
    ClearWheelLaserVisual();ClearDoorLaserScan();
    bRunning=false;
    if(Carriage.IsValid())CarriageTarget=Carriage->Body->GetComponentLocation();
}
void UFactoryChaosSimulation::Fault(const FString& Reason,const FFactoryChaosJob* Job,const FString& PartId)
{
    if(Runtime()->RunState==EFactoryRunState::Fault && LineRoot()->FaultProduct.IsValid())return;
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
    auto* Coordinator=LineRoot();
    Coordinator->FaultProduct=this;
    Coordinator->FaultPartId=Job?Job->Task.PartId:PartId;
    auto* Failed=Parts.Find(Coordinator->FaultPartId);
    if(Failed){Failed->bInterrupted=true;Failed->Verified.Reset();}
    RecoveryEvents.Add({Clock,Coordinator->FaultPartId,Failed?Failed->SensorRobotId:FString(),TEXT("fault"),Reason});
    Stop();Failure=Reason;auto* R=Runtime();R->RunState=EFactoryRunState::Fault;
    if(LineOwner.IsValid())LineOwner->Failure=FString::Printf(TEXT("%d호차 · %s"),LineNumber,*Reason);
    R->Status=TEXT("Chaos 중단 · ")+Reason;
    FFactoryIssue I;I.Id=TEXT("chaos.failure");I.Summary=TEXT("물리 공정 중단");I.Detail=Reason;
    I.Remedy=TEXT("설비 설정과 부품 상태를 확인한 뒤 작업 재개 또는 이 부품 교체·재공급을 선택하세요.");
    R->bNeedsPanel=true;
    if(Job){I.RobotId=Job->Task.RobotId;I.PartId=Job->Task.PartId;I.TaskId=Job->Task.Id;I.Objects={I.RobotId,I.PartId};}
    else if(Failed){I.RobotId=Failed->SensorRobotId;I.PartId=Failed->Id;I.Objects={I.RobotId,I.PartId};}
    else I.Objects={TEXT("vehicle_1")};
    R->Inspection().InteractionIssue=I;
    WriteProductResult(false);
}
bool UFactoryChaosSimulation::Move(FFactoryChaosJob& J,const FTransform& Goal)
{
    if(!J.Robot.IsValid())return false;
    auto& Work=Parts.FindChecked(J.Task.PartId);
    auto& Camera=*J.Robot->WristCamera;
    FTransform Ahead;
    if(J.bCommanded && (J.SensorHoldAt>=0. || J.Robot->PreviewTCP(.45,Ahead)))
    {
        const auto From=J.Robot->GetTCPWorld().GetLocation();
        const auto To=J.SensorHoldAt>=0.?From+(Goal.GetLocation()-From).GetClampedToMaxSize(35.):Ahead.GetLocation();
        if(const auto* Hit=Camera.InTravelCorridor(From,To,4.,Work.Rigid.Get(),Vehicle.Get()))
        {
            const bool Transit=J.Stage==0 || J.Stage==2 || J.Stage==3;
            if(J.SensorHoldAt<0.)
            {
                const auto End=J.Robot->CurrentMotion().Samples.Last();
                J.Robot->Halt();J.SensorHoldAt=Clock;J.Robot->DepthObstacle=Hit->Surface;
                Camera.AvoidanceState=TEXT("장애물 제거 대기");
                if(Transit && J.AvoidanceAttempts<3)
                {
                    ++J.AvoidanceAttempts;
                    FRobotMotionTrajectory Leg;FString Why;
                    if(FactoryAssemblyPathPlanner::PlanDepthBypass(*J.Robot.Get(),*Work.Rigid->Visual.Get(),IsValid(Work.Grip),
                        Work.Type==TEXT("wheel"),Goal,End,Leg,Why) && J.Robot->CommandAssemblyTrajectory(Leg,Goal,false))
                    {
                        J.SensorHoldAt=-1.;++Camera.Detours;++Work.TravelDetours;Camera.AvoidanceState=TEXT("우회 이동");
                        return false;
                    }
                }
            }
            if(Clock-J.SensorHoldAt>6.)Fault(J.Task.Id+TEXT(" · 깊이 센서 장애물 지속 · ")+GetNameSafe(Hit->Surface.Get()),&J);
            return false;
        }
        if(J.SensorHoldAt>=0.){J.SensorHoldAt=-1.;J.bCommanded=false;Camera.AvoidanceState.Empty();}
    }
    if(!J.bCommanded)
    {
        J.Robot->DepthObstacle.Reset();J.AvoidanceAttempts=0;
        const bool OnlineDoor=J.Task.PartType==TEXT("door") && Parts.FindChecked(J.Task.PartId).AutomaticPath.Get(false);
        const bool PickupCorrection=J.Stage==1 && J.DoorPickup.CorrectedGoal.IsSet();
        J.Robot->FactoryRouteId=!OnlineDoor && !PickupCorrection && !J.AssemblyPath && J.RecoveryAttempts==0
            ?FString::Printf(TEXT("%s_%s_%s_%d_%d"),*J.Task.RobotId,*J.Task.Id,*J.Task.PartId,J.Stage,J.LoadedDoorAlignments):FString();
        J.bCommanded=true;
        const bool DoorInsertion=J.Stage==5&&J.Task.PartType==TEXT("door");
        const bool EmptyWheelRetreat=J.Stage==8&&J.Task.PartType==TEXT("wheel")&&J.RecoveryAttempts==0;
        double PrecisionSpeed=(DoorInsertion?5.:EmptyWheelRetreat?FAssemblyPath::WheelWithdrawCmS:
            J.Stage==5&&J.Task.PartType==TEXT("wheel")?FAssemblyPath::WheelInsertCmS:5.)/FMath::Pow(2.,J.RecoveryAttempts);
        if(J.Task.PartType==TEXT("wheel") && (J.Stage==5 || J.Stage==8))
        {
            const double ControlInterval=FMath::Max(SamplePeriod,double(GetWorld()->GetDeltaSeconds()));
            PrecisionSpeed=FMath::Min(PrecisionSpeed,(J.Stage==5?.65:.85)/ControlInterval);
        }
        auto& Part=Work;
        const auto& Settings=Part.Settings;
        J.Robot->FactorySpeedFraction=J.Stage==8?Settings.Return:(J.Stage==1||J.Stage==4||J.Stage==5)?Settings.Approach:Settings.Travel;
        // Limit tracking lag during the long, empty-arm sweep between the two racks.
        if(J.Stage==0 && (J.Task.Id.EndsWith(TEXT("rl"))||J.Task.Id.EndsWith(TEXT("rr"))))
            J.Robot->FactorySpeedFraction=FMath::Min(.80,J.Robot->FactorySpeedFraction);
        const bool OpenWithdrawal=J.Stage==8 && !J.DoorPadClearanceInVehicle.IsSet();
        if(J.Stage==8 && J.DoorPadClearanceInVehicle.IsSet())
            PrecisionSpeed=FMath::Min(PrecisionSpeed,.16/FMath::Max(SamplePeriod,double(GetWorld()->GetDeltaSeconds())));
        const bool Generated=J.AssemblyPath.IsValid() && J.RecoveryAttempts==0 && (J.Stage<=5||J.Stage==8);
        // Only the long straight approach may use the higher peak speed.
        // Keep the slow profile for hinge corrections, faults and weak pads.
        // Evaluate both signs of peak quintic acceleration at the loaded TCP.
        // A correction is a separate stage. The commanded final stroke
        // only starts after the measured hinge satisfies both pose gates.
        const bool AlignedFast=OnlineDoor && Part.Settings.FastParts.Contains(Part.Id) &&
            !J.ForbiddenContacts && Part.SpeedMps<.01 && J.LoadedDoorAlignments<=3;
        if(DoorInsertion && (J.LoadedDoorAlignments==0 || AlignedFast) && J.RecoveryAttempts==0 && !Part.bInterrupted &&
            Part.Rigid.IsValid() && IsValid(Part.Grip) && !UFactoryPhysicsConstraint::Broken(Part.Grip) &&
            Part.SampleTime>=0. && Clock-Part.SampleTime<=MaxSampleAge && Part.TransportGrip.bSuction)
        {
            const FTransform TCP=J.Robot->GetTCPWorld();
            const FVector Stroke=Goal.GetLocation()-TCP.GetLocation();
            const double Interval=FMath::Max(SamplePeriod,double(GetWorld()->GetDeltaSeconds()));
            const double Peak=FMath::Min(AlignedFast?9.:7.5,(AlignedFast?.52:.48)/FMath::Max(.001,Interval));
            if(Stroke.Size()>=20. && Peak>PrecisionSpeed)
            {
                auto Grip=Part.TransportGrip;
                Grip.NormalN=FMath::Min(Settings.VacuumPa,ActualVacuumPressurePa)*4.*PI*
                    FMath::Square(DoorGripperGeometry::PadRadiusCm*.01);
                const FVector CentreM=TCP.InverseTransformPositionNoScale(Part.Rigid->Body->GetCenterOfMass())*.01;
                const double Duration=1.875*Stroke.Size()/Peak;
                const FVector Accel=Stroke.GetSafeNormal()*FMath::Max(.08,Stroke.Size()*.06/FMath::Square(Duration));
                const FVector Gravity(0.,0.,GetWorld()->GetGravityZ()*.01);
                auto PadUse=[&](const FVector& A)
                {
                    const FVector Force=TCP.InverseTransformVectorNoScale((A-Gravity)*Part.Rigid->MassKg);
                    return Grip.Use(Force,FVector::CrossProduct(CentreM,Force));
                };
                if(FMath::Max(PadUse(Accel),PadUse(-Accel))<.70)PrecisionSpeed=Peak;
            }
        }
        // A released suction pad first clears the sheet at the original
        // precision speed. The remaining empty stroke uses the same measured
        // TCP guard and braking checks as the original withdrawal.
        if(OpenWithdrawal && J.Task.PartType==TEXT("door") && !Part.Grip && J.RecoveryAttempts==0 &&
            !Part.bInterrupted && J.PadClearanceEndInVehicle.IsSet() && IsValid(Part.Mount) &&
            !UFactoryPhysicsConstraint::Broken(Part.Mount))
        {
            const double Interval=FMath::Max(SamplePeriod,double(GetWorld()->GetDeltaSeconds()));
            const bool Quick=Part.Settings.FastParts.Contains(Part.Id) &&
                (Part.Verified.IsValid() || (OnlineDoor && Part.SampleTime>=0. && Clock-Part.SampleTime<=MaxSampleAge));
            PrecisionSpeed=FMath::Min(Quick?9.:8.,(Quick?.60:.54)/FMath::Max(.001,Interval));
        }
        if(OpenWithdrawal && OnlineDoor && Part.Settings.FastParts.Contains(Part.Id) &&
            // Stage 9 consumes ResumeStage before returning here. Confirm
            // the short stroke actually completed at the measured pad datum.
            J.RecoveryAttempts==1 && J.ResumeStage==INDEX_NONE && !Part.Grip && !J.ForbiddenContacts &&
            J.PadClearanceEndInVehicle.IsSet() && !UFactoryPhysicsConstraint::Broken(Part.Mount) &&
            Part.SampleTime>=0. && Clock-Part.SampleTime<=MaxSampleAge && Part.SpeedMps<.02)
        {
            const FVector TCP=J.Robot->GetTCPWorld().GetLocation();
            const FVector Datum=MeasuredVehicle.TransformPosition(J.PadClearanceEndInVehicle.GetValue());
            const double Interval=FMath::Max(SamplePeriod,double(GetWorld()->GetDeltaSeconds()));
            if(FVector::Dist(TCP,Datum)<.12 && FVector::Dist(TCP,Goal.GetLocation())>20. &&
                J.Robot->ChaosPhysics->ToolBody()->GetPhysicsLinearVelocityAtPoint(TCP).Size()<.2)
            {
                PrecisionSpeed=FMath::Max(PrecisionSpeed,FMath::Min(5.,.35/FMath::Max(.001,Interval)));
                UE_LOG(LogTemp,Display,TEXT("DOOR_PAD_RESEATED task=%s empty_cm_s=%.2f"),*J.Task.Id,PrecisionSpeed);
            }
        }
        const auto* Prior=Part.Verified.IsValid()?Part.Verified->Motions.Find(J.Stage):nullptr;
        const bool Replayed=Prior && (J.Stage==0 || J.Stage==2 || J.Stage==3) &&
            J.Robot->TryKnownMotion(*Prior,Goal,true);
        if(Replayed)++Part.ReplayedLegs;
        bool Accepted=Replayed;
        if(!Accepted && Generated)
        {
            auto Leg=J.AssemblyPath->Legs[J.Stage==8?int(FAssemblyPath::Withdraw):J.Stage];
            if(Leg.bLinear)Leg.Duration=FMath::Max(Leg.Duration,1.875*FVector::Dist(Leg.StartTCP.GetLocation(),Leg.GoalTCP.GetLocation())/PrecisionSpeed);
            Accepted=J.Robot->CommandAssemblyTrajectory(Leg,Goal,J.Stage==8,OpenWithdrawal);
            if(Accepted)J.CommandedAssemblyLegs|=uint8(1u<<(J.Stage==8?int(FAssemblyPath::Withdraw):J.Stage));
            else UE_LOG(LogTemp,Display,TEXT("ASSEMBLY_RECONNECT task=%s stage=%d reason=%s"),*J.Task.Id,J.Stage,*J.Robot->LastStatus);
        }
        // Backoff and measured grasp corrections change the actual start joint
        // pose. Plan the remaining leg from it with the same collision and load checks.
        if(!Accepted)Accepted=J.Stage==8?
            J.Robot->CommandUnloadedRetreat(Goal,PrecisionSpeed,OpenWithdrawal):
            (J.Stage==5||J.Stage==10)?J.Robot->CommandLinearTCPWorld(Goal,PrecisionSpeed):J.Robot->CommandTCPWorld(Goal);
        const bool FreeTransit=J.Stage==0 || J.Stage==2 || J.Stage==3;
        const bool LinearStroke=J.Stage==5 || J.Stage==8 || J.Stage==10;
        // Approach eligibility follows the programmed leg. The stock standoff
        // is longer than 25 cm. Admission still requires a matched program.
        const bool ShortApproach=J.Stage==1 || J.Stage==4;
        if(Accepted && (FreeTransit || LinearStroke || ShortApproach) && Part.Settings.FastParts.Contains(Part.Id) && !Part.bInterrupted && J.RecoveryAttempts==0)
        {
            FFactoryTransportLoad Load;
            if(Part.Grip && Part.Rigid.IsValid())
            {
                Load.Grip=Part.TransportGrip;
                if(Part.Type==TEXT("door"))Load.Grip.NormalN=FMath::Min(Part.Settings.VacuumPa,ActualVacuumPressurePa)
                    *4.*PI*FMath::Square(DoorGripperGeometry::PadRadiusCm*.01);
                const FTransform TCP=J.Robot->GetTCPWorld();
                Load.MassKg=Part.Rigid->MassKg;
                Load.CentreInToolM=TCP.InverseTransformPositionNoScale(Part.Rigid->Body->GetCenterOfMass())*.01;
                Load.GravityMps2=FVector(0,0,GetWorld()->GetGravityZ()*.01);
                Load.MaxInertiaKgM2=Part.Rigid->Body->GetInertiaTensor().GetMax()*.0001;
                const FVector Weight=TCP.InverseTransformVectorNoScale(-Load.GravityMps2*Load.MassKg);
                Part.LastFastGripUse=Load.Grip.Use(Weight,FVector::CrossProduct(Load.CentreInToolM,Weight));
            }
            J.Robot->MonitorFastTransit(Load);
        }
        if(!Accepted){Fault(J.Task.Id+TEXT(" · 경로 계획 실패: ")+J.Robot->LastStatus,&J);return false;}
    }
    // A contact-limited pickup need not reach the unloaded joint target. The
    // pickup stage below instead requires actual TCP proximity and low speed.
    if(!J.Robot->IsMotionPlanning() && (J.Stage==0 || J.Stage==2 || J.Stage==3) && J.Robot->IsAtJointTarget(.5))
    {
        const auto& Motion=J.Robot->CurrentMotion();
        if(Motion.Samples.Num()>1)
        {
            auto& Saved=Parts.FindChecked(J.Task.PartId).Candidate.Motions.Add(J.Stage,Motion);
            Saved.Duration*=FMath::Clamp(J.Robot->FactorySpeedFraction,.1,1.);
        }
    }
    if(J.Stage==1)return !J.Robot->IsMotionPlanning();
    return J.Robot->IsAtJointTarget(J.Stage==4?.15:.5);
}
bool UFactoryChaosSimulation::AdvanceWheelLaser(FFactoryChaosJob& J,int32 Step,double)
{
    // Presentation adapter. The wrist-camera controller and Chaos retention
    // checks remain the only production gates; never replace their targets.
    if(!bEnableFrontLeftLaser||J.Task.Id!=TEXT("wheel_fl")||Step<0||Step>2)return true;
    auto& Reading=J.Laser[Step];if(Reading.bValid)return true;
    const auto* Part=Parts.Find(J.Task.PartId);if(!Part||!Part->Rigid.IsValid())return true;
    const auto& Camera=Part->Vision.Chassis;
    if(!Camera.Valid())return true;
    const FTransform CarFrame=Camera.OnMovingFixture(MeasuredCarriage);
    const FTransform Mount=J.TargetInVehicle*CarFrame;
    if(Step==2)
    {
        if(!Part->IsRetainedOn(Vehicle.Get())||Part->SpeedMps>.02)return true;
        const double Error=FVector::Distance(Part->Measured.GetLocation(),Mount.GetLocation())*10.;
        const double Angle=FMath::RadiansToDegrees(Part->Measured.GetRotation().AngularDistance(Mount.GetRotation()));
        if(Error>Part->Settings.PositionMm||Angle>Part->Settings.AngleDeg)return true;
        Reading.MeasuredCenter=Part->Measured.GetLocation();Reading.ResidualMm=Error;
        Reading.Source=TEXT("Chaos 장착 유지 관측 · 손목 카메라 장착 기준 대비");
    }
    else
    {
        Reading.MeasuredCenter=Mount.GetLocation();Reading.ResidualMm=Camera.ResidualMm;
        Reading.HitCount=Camera.Visible;
        Reading.Source=Step==0?TEXT("손목 카메라 차체 기준 · 첫 관측"):
            TEXT("손목 카메라 차체 기준 · 고정 유지/엔코더 추적 재확인");
        Reading.ExposureTime=Camera.ExposedAt;
    }
    Reading.SampleTime=Clock;Reading.Origin=Camera.CameraWorld.GetLocation();
    Reading.Confidence=1.;Reading.bValid=true;
    if(SensorDemoMode==3)
    {Reading.MeasuredCenter+=CarFrame.GetUnitAxis(EAxis::Y)*1.;Reading.Failure=TEXT("보조 표시 오차 +10 mm · 조립 제어에는 미반영");}
    J.ActiveLaserStep=Step;J.LaserOrigin=Reading.Origin;J.LaserAim=Reading.MeasuredCenter;
    return true;
}
bool UFactoryChaosSimulation::BeginRecovery(FFactoryChaosJob& J,const FRobotControlFeedback& Feedback)
{
    const bool RetryingBackoff=J.Stage==10 && J.ResumeStage==5;
    if(!Feedback.bTrackingDeviation||(J.Stage!=5&&J.Stage!=8&&!RetryingBackoff)||J.ForbiddenContacts||J.RecoveryAttempts>=2
        ||Feedback.LateralErrorMm>5||Feedback.AngleErrorDegrees>2)return false;
    auto* P=Parts.Find(J.Task.PartId);
    const double Now=GetWorld()->GetTimeSeconds();
    const auto HardContact=[&](const AFactoryPhysicsBody& B)
    {
        return B.LastContactTimeSeconds>=0. && Now-B.LastContactTimeSeconds<=MaxSampleAge && B.LastImpulseNs.Size()>10.;
    };
    if(!P||!P->Rigid.IsValid()||Clock-P->SampleTime>MaxSampleAge||P->SpeedMps>.5||HardContact(*P->Rigid.Get()))return false;
    if(UFactoryPhysicsConstraint::Broken(J.Stage==8?P->Mount:P->Grip))return false;
    for(auto B:J.Robot->ChaosPhysics->Links)if(!B||!B->HasFiniteState()||HardContact(*B))return false;
    P->bInterrupted=true;P->Verified.Reset();
    if(!RetryingBackoff){J.ResumeStage=J.Stage;J.Stage=9;}
    // A retry of the backoff retains its original goal and the shared attempt budget.
    ++J.RecoveryAttempts;J.Elapsed=J.Stable=0;J.bCommanded=false;
    // Halt is a finite motor hold at observed angles, never a velocity reset.
    J.Robot->Halt();J.Robot->bMotionBlocked=false;
    UE_LOG(LogTemp,Display,TEXT("CHAOS_RECOVERY task=%s attempt=%d from_stage=%d error_mm=%.3f angle_deg=%.3f"),*J.Task.Id,J.RecoveryAttempts,J.ResumeStage,Feedback.LateralErrorMm,Feedback.AngleErrorDegrees);
    return true;
}
void UFactoryChaosSimulation::SetSensorDemo(int32 Mode)
{
    if(Mode<0||Mode>3||!IsPrepared())return;
    if(LineRoot()==this)for(UFactoryChaosSimulation* Product:Following)if(IsValid(Product))Product->SetSensorDemo(Mode);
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
    const TCHAR* Modes[]={TEXT("정상"),TEXT("자세 관측 끊김"),TEXT("자세 전달 지연 300 ms"),TEXT("보조 스캔 표시 오차 +10 mm · 제어 미반영")};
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
    Out+=TEXT("\n관측 끊김·지연은 모든 진행 차량에 적용됩니다. 표시 오차는 다음 왼쪽 앞 휠 기록에만 적용됩니다.");
    if(!Failure.IsEmpty())Out+=TEXT("\n공정 중단: ")+Failure+TEXT("\n센서·파지 상태를 복원한 뒤 작업 재개를 누르세요. 부품 이탈 시 교체·재공급을 선택하세요.");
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
        if(P.FoldingSeat.IsValid())P.FoldingSeat->SampleGrip(Gripped);
        if(SeatRow(P.Id)) (P.Type==TEXT("Seat_Front_Row")?FrontRow:RearRow).SampleGrip(Gripped);
        if(Gripped)
        {
            if(P.GripObservedAt<0){P.GripObservedAt=Clock;P.PickupPosition=P.Measured.GetLocation();}
            P.CarriedDistanceCm=FMath::Max(P.CarriedDistanceCm,FVector::Distance(P.PickupPosition,P.Measured.GetLocation()));
        }
        if(P.GripObservedAt>=0&&P.bMounted&&!P.Grip&&P.MountedObservedAt<0)P.MountedObservedAt=Clock;
    }
}
bool UFactoryChaosSimulation::DriveCarriage(double Dt,double AttachedMassKg)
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
    // At an accepted station the guided carriage can rest inside the servo
    // deadband. A drift or external impulse re-engages the force on the next sample.
    if(!Docking && FMath::Abs(Distance)<.0005 && FMath::Abs(Speed)<.0005)
    {
        AppliedTransportForceN=0.;return true;
    }
    const double Capture=Docking?1.-FMath::Clamp(FMath::Abs(Distance)/.12,0.,1.):0.;
    double CarriedMass=Vehicle->MassKg+Carriage->MassKg;
    if(AttachedMassKg>=0.)CarriedMass+=AttachedMassKg;
    else for(const auto& Pair:Parts)if(Pair.Value.Rigid.IsValid()&&IsValid(Pair.Value.Mount)&&!UFactoryPhysicsConstraint::Broken(Pair.Value.Mount))
        CarriedMass+=Pair.Value.FoldingSeat.IsValid()?AFactoryFoldingBench::TransportMassKg:Pair.Value.Rigid->MassKg;
    // Reserve motor force for drag and the physical load on the carrier.
    const double Brake=FMath::Min(2.8,.6*MotorForceLimitN/FMath::Max(1.,CarriedMass));
    const double Ramp=FMath::Sqrt(2.*Brake*FMath::Abs(Distance));
    const double Desired=FMath::Sign(Distance)*FMath::Min3(CruiseSpeedMps,Ramp,(3.5+1.5*Capture)*FMath::Abs(Distance));
    AppliedTransportForceN=FMath::Clamp(CarriedMass*(Desired-Speed)*(7.+5.*Capture),-MotorForceLimitN,MotorForceLimitN);
    B->AddForce(Axis*(AppliedTransportForceN*100));
    return FMath::Abs(Distance)<.002&&FMath::Abs(Speed)<.005;
}
bool UFactoryChaosSimulation::ConfirmVehicleDock(const FTransform& Dock,bool CarriageSettled,bool ExitPlane)
{
    if(!CarriageSettled)return false;
    const FVector Error=Dock.GetLocation()-MeasuredVehicle.GetLocation();
    const double Along=FVector::DotProduct(Error,RailAxis);
    // A stopped, guided vehicle may cross the exit plane. Keep the transverse
    // alignment test; index the actual carrier if the chassis is still short.
    const FVector DockError=ExitPlane && Along<0.?Error-RailAxis*Along:Error;
    if(DockError.Size()>=.2)
    {
        // A carrier encoder can reach its target with a small remaining chassis
        // offset. Index the real motor using the observed residual along its rail.
        if((!ExitPlane || Along>0.) && FMath::Abs(Along)>.04)CarriageTarget=MeasuredCarriage.GetLocation()+RailAxis*Along;
        return false;
    }
    return ExitPlane || MeasuredVehicle.GetRotation().AngularDistance(Dock.GetRotation())<FMath::DegreesToRadians(.5);
}

void UFactoryChaosSimulation::ReuseLockedChassisView(FFactoryChaosPart& Part) const
{
    if(Part.Vision.Chassis.Valid()||!Vehicle.IsValid()||UFactoryPhysicsConstraint::Broken(ChassisClamp.Get()))return;
    for(const auto& Pair:Parts)
    {
        const auto& Previous=Pair.Value;
        const auto& Shot=Previous.Vision.Chassis;
        if(Previous.Id==Part.Id||!Shot.Valid()||Shot.CameraId!=Part.SensorRobotId||Clock<Shot.ExposedAt)continue;
        // Same vehicle, camera and stationary dock. Never transfer a pose between
        // arms or cars, or across a conveyor move. The original exposure time is retained.
        if(FVector::Dist(Shot.EncoderAtExposure.GetLocation(),MeasuredCarriage.GetLocation())>.5 ||
            Shot.EncoderAtExposure.GetRotation().AngularDistance(MeasuredCarriage.GetRotation())>FMath::DegreesToRadians(.25))continue;
        Part.Vision.Chassis=Shot;
        Part.Vision.Chassis.ReusedFrom=Shot.ReusedFrom.IsEmpty()?Previous.Id:Shot.ReusedFrom;
        UE_LOG(LogTemp,Display,TEXT("WRIST_CHASSIS_DATUM robot=%s prior=%s next=%s exposure_s=%.3f"),
            *Shot.CameraId,*Part.Vision.Chassis.ReusedFrom,*Part.Id,Shot.ExposedAt);
        return;
    }
}

bool UFactoryChaosSimulation::ConfirmDoorPickup(FFactoryChaosJob& J,FFactoryChaosPart& P,
    const FTransform& Actual,const FTransform& Command)
{
    auto& Pickup=J.DoorPickup;
    auto& View=Pickup.ContactView;
    if(Pickup.ViewStartedAt<0.)Pickup.ViewStartedAt=Clock;
    if(!J.Robot->WristCamera->ObserveWithStation(*P.Rigid.Get(),P.FeedGoal,FTransform::Identity,
        J.Task.RobotId,Clock,View,DoorStation))
    {
        if(Clock-Pickup.ViewStartedAt>2.5)
            Fault(J.Task.Id+TEXT(" · 흡착 직전 도어 표면 재측정 실패 · ")+View.Reason,&J);
        return false;
    }

    const FTransform Observed=P.TCPInPart*View.ObjectWorld;
    const FTransform Surface=P.TCPInPart*P.Rigid->VisualPose();
    const FVector Offset=Observed.GetLocation()-Actual.GetLocation();
    const double ObservedAngle=FMath::RadiansToDegrees(Observed.GetRotation().AngularDistance(Actual.GetRotation()));
    Pickup.ErrorMm=10.*FVector::Dist(Actual.GetLocation(),Surface.GetLocation());
    Pickup.AngleDegrees=FMath::RadiansToDegrees(Actual.GetRotation().AngularDistance(Surface.GetRotation()));
    const bool InRegion=Offset.Size()<=1. && ObservedAngle<=3. &&
        P.Rigid->InCaptureRegion(P.TCPInPart,Actual,1.,3.);
    UE_LOG(LogTemp,Display,TEXT("DOOR_PICKUP_CONTACT task=%s correction=%d optical_mm=%.3f physical_mm=%.3f physical_deg=%.3f normal_mm=%.3f rack_shift_mm=%.3f survey_age_s=%.3f view=%d accepted=%d"),
        *J.Task.Id,Pickup.Corrections,10.*Offset.Size(),Pickup.ErrorMm,Pickup.AngleDegrees,
        -10.*FVector::DotProduct(Offset,Observed.GetUnitAxis(EAxis::Z)),
        10.*FVector::Dist(Observed.GetLocation(),(P.TCPInPart*P.Vision.Pickup.ObjectWorld).GetLocation()),
        Clock-P.Vision.Pickup.ExposedAt,View.StationView,InRegion);
    if(InRegion)return true;
    if(Pickup.Corrections>=5 || Offset.Size()>3. || ObservedAngle>10.)
    {
        Fault(FString::Printf(TEXT("%s · 도어 흡착 접촉 영역 불일치 · 위치 %.1f mm / 각도 %.2f° · 재정렬 %d회"),
            *J.Task.Id,Pickup.ErrorMm,Pickup.AngleDegrees,Pickup.Corrections),&J);
        return false;
    }

    // Use measured surface and TCP to close the loop. A small tracking trim may
    // slide the cups across the skin, but must not drive them through the panel.
    FVector Normal=Observed.GetUnitAxis(EAxis::Z);
    const FVector Outside=DoorStation.GetUnitAxis(EAxis::Y)*(J.Task.Id.EndsWith(TEXT("fr")) || J.Task.Id.EndsWith(TEXT("rr"))?1.:-1.);
    if(Normal.Dot(Outside)<0.)Normal=-Normal;
    const FVector Tangent=FVector::VectorPlaneProject(Offset,Normal);
    Pickup.TangentTrim=FVector::VectorPlaneProject(Pickup.TangentTrim+Tangent.GetClampedToMaxSize(.6),Normal).GetClampedToMaxSize(1.6);
    // Contact already supplies the normal constraint. Apply tangential trim
    // from the free side so wrist rotation cannot wedge a cup into the skin.
    const double NormalTrim=FMath::Clamp((Command.GetLocation()-Actual.GetLocation()).Dot(Normal),.12,.25);
    FTransform NextGoal=Observed;
    NextGoal.AddToTranslation(Pickup.TangentTrim+Normal*NormalTrim);
    Pickup.CorrectedGoal=NextGoal;
    if((Pickup.Corrections>=1 || Pickup.AngleDegrees>2.5) && (!Pickup.bLiftedForReseat || Pickup.AngleDegrees>3.))
    {
        // Release lateral static friction on the rack-supported skin, centre
        // the empty cups above the measured patch, then approach it again.
        Pickup.ReseatGoal=NextGoal;Pickup.CorrectedGoal->AddToTranslation(Normal*3.);
        Pickup.bLiftedForReseat=true;
    }
    ++Pickup.Corrections;
    Pickup.ViewStartedAt=-1.;
    View={};
    J.bCommanded=false;
    J.Stable=J.Elapsed=0.;
    return false;
}

void UFactoryChaosSimulation::StepJob(FFactoryChaosJob& J,double Dt)
{
    auto* P=Parts.Find(J.Task.PartId);
    if(!P||!P->Rigid.IsValid()||!J.Robot.IsValid()){Fault(TEXT("작업/부품/로봇 연결 소실"),&J);return;}
    if(VehicleSampleTime<0||Clock-VehicleSampleTime>MaxSampleAge){Fault(TEXT("차체 자세 관측 미수신·만료"),&J);return;}
    J.Robot->SetMotionPart(P->Rigid->Visual.Get(),(J.Stage>=2&&J.Stage<=6)||(J.Stage>=9&&J.ResumeStage==5),P->Type==TEXT("wheel"));
    if(J.Stage==0&&!P->bFeedArrived)return;
    if(J.Stage<=1&&UFactoryPhysicsConstraint::Broken(P->Supply)){Fault(J.Task.Id+TEXT(" · 촬영 기준인 픽업 정지구가 풀렸습니다."),&J);return;}
    if(!P->Settings.SensorsConnected){Fault(TEXT("로봇 자세 센서 분리 · ")+J.Task.RobotId,&J);return;}
    if(UFactoryPhysicsConstraint::Broken(ChassisClamp.Get())){Fault(TEXT("차체 고정이 풀려 손목 카메라의 장착 기준을 사용할 수 없습니다."),&J);return;}
    const bool SampleExpired=P->SampleTime<0||Clock-P->SampleTime>MaxSampleAge;
    // The servo is holding while its next trajectory is being checked. Keep
    // observing real grip/hinge/measurement faults during that wait. Start
    // the physical movement timeout only when the planner can run the motion.
    const bool Planning=J.Robot->IsMotionPlanning() || J.PendingAssembly.IsValid();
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
    if(Door && J.Stage==0)ParkedDoorArms.Remove(J.Robot);
    auto& Eyes=P->Vision;
    if(J.Stage==0&&!Eyes.Chassis.Valid())ReuseLockedChassisView(*P);
    auto& Camera=*J.Robot->WristCamera;
    Camera.SetMount(J.Robot->ToolInLastJointCm.Inverse()*J.Robot->GetTCPWorld());
    // The arrival switch and the locked carrier provide coarse aim points. Only a
    // registered depth frame authorizes grasping or entering the installation approach.
    const bool NeedPickup=J.Stage<=1;
    // Survey work is sliced across frames. Start the optical acquisition
    // timeout when a model is available for an actual camera exposure.
    if((NeedPickup && !Eyes.Pickup.Valid() && !P->Rigid->PrepareOpticalLandmarks(32,FPlatformTime::Seconds()+.002)) ||
       ((J.Stage==0 || J.Stage>=4) && !Eyes.Chassis.Valid() && !Vehicle->PrepareOpticalLandmarks(32,FPlatformTime::Seconds()+.002)))
    {J.Elapsed=0.;return;}
    if(!Eyes.Pickup.Valid() && J.Stage<=1)
    {
        const bool Seen=Camera.ObserveWithStation(*P->Rigid.Get(),P->FeedGoal,FTransform::Identity,J.Task.RobotId,Clock,Eyes.Pickup,Door?DoorStation:WheelStation);
        if(!Seen && NeedPickup)
        {
            if(J.Elapsed>4.)Fault(J.Task.Id+TEXT(" · 손목 카메라 픽업 관측 실패 · ")+Eyes.Pickup.Reason,&J);
            return;
        }
    }
    J.Robot->bGuardApproach=J.Stage==0 && Eyes.Pickup.Valid();
    J.Robot->SurveyedPickup=P->Rigid;
    if(Eyes.Pickup.Valid())J.Robot->SurveyedBodyFrame=P->Rigid->ShapeInVisual*Eyes.Pickup.ObjectWorld;
    const FVector Aim=J.Stage<=1?P->FeedGoal:P->MeasuredTarget.TransformPosition(P->Rigid->ShapeInVisual.GetLocation());
    FTransform Look;
    if(Camera.ScanTravel(J.Robot->PreviewTCP(.6,Look)?Look.GetLocation():Aim,Clock,nullptr,
        IsValid(P->Grip)?P->Rigid.Get():nullptr,Runtime()->bShowTravelDepth))
    {++P->TravelScans;P->TravelReturns+=Camera.DepthReturns.Num();}
    if(!Eyes.Chassis.Valid() && (Eyes.Pickup.Valid()||J.Stage>=2))
    {
        const FVector ChassisAim=(Door?DoorStation:WheelStation).TransformPosition(Vehicle->ShapeInVisual.GetLocation());
        const bool Seen=Camera.ObserveWithStation(*Vehicle.Get(),ChassisAim,MeasuredCarriage,J.Task.RobotId,Clock,Eyes.Chassis,Door?DoorStation:WheelStation);
        if(!Seen && (J.Stage>=4 || J.Stage==0))
        {
            if(J.Elapsed>5.)Fault(J.Task.Id+TEXT(" · 손목 카메라 차체 관측 실패 · ")+Eyes.Chassis.Reason,&J);
            return;
        }
    }
    const FTransform CarFrame=Eyes.Chassis.Valid()?Eyes.Chassis.OnMovingFixture(MeasuredCarriage):(Door?DoorStation:WheelStation);
    if(!Door&&(J.Stage<=1||J.Stage>=4))AdvanceWheelLaser(J,J.Stage<=1?0:J.Stage<=6?1:2,Dt);
    const FTransform Closed=J.TargetInVehicle*CarFrame;
    const FTransform Mount=Door?FactoryDoorHinge::Present(Closed,J.DoorHingeInTarget,Presentation):Closed;
    if(J.Stage>=2&&J.Stage<=6&&UFactoryPhysicsConstraint::Broken(P->Grip))
    {if(BeginWheelRecovery(J))return;Fault(TEXT("파지 연결 이상 · 파손 또는 연결점 허용 오차 초과"),&J);return;}
    auto Next=[&](){++J.Stage;J.Elapsed=J.Stable=0;J.bCommanded=false;};
    const FTransform Pickup=Eyes.Pickup.Valid()?Eyes.Pickup.ObjectWorld:P->SupplyDatum;
    FTransform Goal=P->TCPInPart*Pickup;
    FVector Out=CarFrame.TransformVectorNoScale(FVector(0,J.Task.Id.EndsWith(TEXT("fl"))||J.Task.Id.EndsWith(TEXT("rl"))?-1:1,0));
    if(!P->AutomaticPath.IsSet())
    {
        P->AutomaticPath=Runtime()->IsAutoPathPlanningEnabled();
        BeginProgram(*P,J.Task.Id,J.Robot->GetActorTransform(),Mount,J.Robot->ToolInLastJointCm,J.Robot.Get());
        if(Door)
        {
            UE_LOG(LogTemp,Display,TEXT("DOOR_PATH_MODE task=%s mode=%s"),*J.Task.Id,
                P->AutomaticPath.GetValue()?TEXT("online_joint_legs"):TEXT("preset"));
        }
        else
        {
            UE_LOG(LogTemp,Display,TEXT("WHEEL_PATH_MODE task=%s mode=%s"),*J.Task.Id,
                P->AutomaticPath.GetValue()?TEXT("reverse_assembly"):TEXT("preset"));
            ObserveWheelContacts(*J.Robot.Get(),*P->Rigid.Get());
            Goal=P->TCPInPart*Pickup;
        }
        if(P->Verified.IsValid())
            if(const auto* Home=P->Verified->Motions.Find(13))J.HomePath=*Home;
    }
    if(!Door && P->AutomaticPath.Get(false) && !J.AssemblyPath)
    {
        if(!PlanWheel(J,*P,Mount,Out))return;
        J.HomePath=J.AssemblyPath->Legs[FAssemblyPath::Home];Goal=P->TCPInPart*Pickup;
    }
    if(J.ForbiddenContacts){Fault(TEXT("금지된 물리 접촉 · ")+J.ForbiddenPair,&J);return;}
    const FVector LeadIn=Door?Out-CarFrame.GetUnitAxis(EAxis::X)*.7:Out;
    if(Door&&J.Stage>=7&&P->Mount)
    {
        if(UFactoryPhysicsConstraint::Broken(P->Mount)){Fault(TEXT("도어 힌지 구속 파손 또는 이탈"),&J);return;}
        if(J.Stage!=12 && J.Stage!=13)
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
    if(J.Stage==0)
    {
        if(J.AssemblyPath)Goal=J.AssemblyPath->Legs[0].GoalTCP.GetRelativeTransform(J.PathInput.Pickup)*Pickup;
        else Goal.AddToTranslation(Out*25+FVector(0,0,20));
        if(Move(J,Goal))Next();
    }
    else if(J.Stage==1)
    {
        if(J.DoorPickup.CorrectedGoal.IsSet())Goal=J.DoorPickup.CorrectedGoal.GetValue();
        if(Move(J,Goal))
        {
            const auto Actual=J.Robot->GetTCPWorld();
            auto* Tool=J.Robot->ChaosPhysics->ToolBody();
            const double GoalDistance=FVector::Distance(Actual.GetLocation(),Goal.GetLocation());
            const double GoalAngle=Actual.GetRotation().AngularDistance(Goal.GetRotation());
            if(J.DoorPickup.ReseatGoal.IsSet())
            {
                if(GoalDistance>.8 || Tool->GetPhysicsLinearVelocityAtPoint(Actual.GetLocation()).Size()>2.)return;
                J.DoorPickup.CorrectedGoal=J.DoorPickup.ReseatGoal;J.DoorPickup.ReseatGoal.Reset();
                J.Stable=0.;J.bCommanded=false;return;
            }
            const bool NearCommand=GoalDistance<=1. && GoalAngle<=FMath::DegreesToRadians(2.);
            const auto& Links=J.Robot->ChaosPhysics->Links;
            const bool AtDoorSurface=Door && !Links.IsEmpty() && P->Rigid->LastContact==Links.Last()->PartId &&
                P->Rigid->LastContactTimeSeconds>=0. && GetWorld()->GetTimeSeconds()-P->Rigid->LastContactTimeSeconds<=.25;
            const bool StoppedNearDoor=Door && GoalDistance<=3. && ((AtDoorSurface && GoalAngle<=FMath::DegreesToRadians(10.)) ||
                (GoalAngle<=FMath::DegreesToRadians(4.) && J.Robot->IsAtJointTarget(.6)));
            if((!NearCommand && !StoppedNearDoor) || Tool->GetPhysicsLinearVelocityAtPoint(Actual.GetLocation()).Size()>2 ||
                Tool->GetPhysicsAngularVelocityInRadians().Size()>.05)
            {J.Stable=0;return;}
            J.Stable+=Dt;if(J.Stable<.15)return;
            const double JawNormalN=P->Settings.FastParts.Contains(P->Id)?
                FMath::Max(0.,FMath::Min3(P->Settings.GripN,MechanicalGripCapacityN,J.Robot->WheelJaw.TotalForceN)):
                P->Settings.GripN*(MechanicalGripCapacityN/1500.);
            const double Capacity=Door?FMath::Min(P->Settings.VacuumPa,ActualVacuumPressurePa)*4*PI*.03*.03:
                JawNormalN*P->Settings.Friction;
            if(Capacity<=0){Fault(TEXT("파지 유지력 없음"),&J);return;}
            if(Door)
            {
                if(!ConfirmDoorPickup(J,*P,Actual,Goal))return;
            }
            else if(!P->Rigid->InCaptureRegion(P->TCPInPart,Actual,1,3)){Fault(TEXT("실제 파지 접촉 영역 불일치 · 센서/툴 보정 확인"),&J);return;}
            // Capture the actual contact pose, never snap the workpiece to the tool.
            P->Grip=AFactoryPhysicsBody::Connect(GetOwner(),P->Rigid->Body,J.Robot->ChaosPhysics->ToolBody(),Actual,Capacity,Capacity*.15);
            if(!IsValid(P->Grip)){Fault(TEXT("툴과 부품의 파지 구속 생성 실패"),&J);return;}
            if(Door || P->Settings.FastParts.Contains(P->Id))
            {
                const auto& Jaw=J.Robot->WheelJaw;
                const double PadX=Door?DoorGripperGeometry::PadOffsetCm:Jaw.HalfPadSpacingCm;
                const double PadY=Door?DoorGripperGeometry::PadOffsetCm:Jaw.HalfOpeningCm;
                const double Normal=Door?Capacity:JawNormalN;
                P->TransportGrip={PadX*.01,PadY*.01,Normal,P->Settings.Friction,Door};
                const double FootprintTorque=P->TransportGrip.TorqueLimitNm();
                if(FootprintTorque>0. && P->Settings.FastParts.Contains(P->Id))
                    P->Grip->SetAngularBreakable(true,FootprintTorque*10000.);
            }
            P->TCPInPart=Actual.GetRelativeTransform(P->Measured);
            J.Robot->ChaosPhysics->SetPayload(P->Rigid->Body,P->Rigid->MassKg);
            AFactoryPhysicsBody::Release(P->Supply);Next();
        }
        else J.Stable=0;
    }
    else if(J.Stage>=2&&J.Stage<=5)
    {
        if(J.AssemblyPath)
        {
            // Retarget the selected part pose using the actually captured grip and measured hub.
            const auto& Plan=*J.AssemblyPath;
            auto PartGoal=Plan.GripInPart.Inverse()*Plan.Legs[J.Stage].GoalTCP;
            if(J.Stage>=3)PartGoal=PartGoal.GetRelativeTransform(J.PathInput.Mount)*Mount;
            Goal=P->TCPInPart*PartGoal;
        }
        else if(J.Stage==2){Goal=P->TCPInPart*P->Measured;Goal.AddToTranslation(FVector(0,0,30));}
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
            if(J.Stage==5)J.Robot->HoldInsertionTarget();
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
            End.AddToTranslation(Door?LeadIn*25.:Out*J.WheelWithdrawalCm());
            J.RetentionSeconds=J.Stable;
            if(Door)
            {
                // Unload the pad normal to the open panel before retreating
                // diagonally past the adjacent rack and its waiting door.
                FVector Direction=(Mount.GetRotation()*Closed.GetRotation().Inverse()).RotateVector(Out);
                const auto& DoorBody=*P->Rigid.Get();
                if(DoorBody.LastContact.StartsWith(J.Robot->GetName()) &&
                    GetWorld()->GetTimeSeconds()-DoorBody.LastContactTimeSeconds<.15)
                {
                    FVector Normal=DoorBody.LastContactNormalWorld.GetSafeNormal();
                    if(Normal.Dot(Direction)<0.)Normal=-Normal;
                    if(Normal.Dot(Direction)>.75)Direction=Normal;
                }
                auto PadClear=Released;
                PadClear.AddToTranslation(2.5*Direction);
                J.DoorPadClearanceInVehicle=PadClear.GetRelativeTransform(MeasuredVehicle);
            }
            J.ReleasedTCPInVehicle=MeasuredVehicle.InverseTransformPosition(Released.GetLocation());
            J.WithdrawalEndInVehicle=End.GetRelativeTransform(MeasuredVehicle);
            P->bMounted=!Door;Next();
        }
    }
    else if(J.Stage==8)
    {
        if(!J.WithdrawalEndInVehicle.IsSet()||UFactoryPhysicsConstraint::Broken(P->Mount))
        {Fault(TEXT("후퇴 기준점 또는 부품 장착 연결 소실"),&J);return;}
        const bool ClearingPad=J.DoorPadClearanceInVehicle.IsSet();
        Goal=(ClearingPad?J.DoorPadClearanceInVehicle.GetValue():J.WithdrawalEndInVehicle.GetValue())*MeasuredVehicle;
        const FVector Start=MeasuredVehicle.TransformPosition(J.PadClearanceEndInVehicle.Get(J.ReleasedTCPInVehicle));
        const FVector Direction=(Goal.GetLocation()-Start).GetSafeNormal();
        const FTransform Actual=J.Robot->GetTCPWorld();
        if(!ClearingPad && !J.bCommanded && !J.bHaltedAtWithdrawalEnd &&
            (Door || FVector::DotProduct(Actual.GetLocation()-Start,Direction)>=100.*P->WheelWidthM))
        {
            Goal.SetRotation(Actual.GetRotation().GetNormalized());
            J.WithdrawalEndInVehicle=Goal.GetRelativeTransform(MeasuredVehicle);
        }
        if(ClearingPad && !J.bCommanded && !J.bHaltedAtWithdrawalEnd)
        {
            // A released pad is no longer keyed to a hinge. Measure its settled
            // orientation at the start of each withdrawal stroke, so the empty
            // tool does not rotate against a panel to recover an old setpoint.
            const double Turn=Actual.GetRotation().GetNormalized().AngularDistance(Goal.GetRotation().GetNormalized());
            if(Turn>FMath::DegreesToRadians(.45) || J.RecoveryAttempts>0)
            {
                auto* Tool=J.Robot->ChaosPhysics->ToolBody();
                const FVector Shift=Actual.GetLocation()-Start;
                const double Along=Shift.Dot(Direction);
                const double Across=(Shift-Along*Direction).Size();
                // The 6 cm radius pad may sweep at most 2 mm from its measured
                // release attitude. The installed hinge, contact and joint path
                // still undergo the normal retained-part and empty-tool checks.
                const double Rim=12.*FMath::Sin(.5*Turn);
                if(Rim>.2 || Across>.5 || Along<-.2 || Along>FVector::Dist(Goal.GetLocation(),Start)+.5)
                {Fault(FString::Printf(TEXT("빈 도어 공구 해제 자세 이탈 · %.2f도 · 패드 가장자리 %.2fmm · 횡방향 %.2fmm · 축방향 %.2fmm"),
                    FMath::RadiansToDegrees(Turn),10.*Rim,10.*Across,10.*Along),&J);return;}
                if(Tool->GetPhysicsLinearVelocityAtPoint(Actual.GetLocation()).Size()>.2 ||
                    Tool->GetPhysicsAngularVelocityInRadians().Size()>.01)
                {
                    if(J.Elapsed>6.)Fault(TEXT("해제된 도어 공구의 재측정 대기 초과"),&J);
                    return;
                }
                // Preserve the original outward clearance plane. After a
                // tracking stop, clear the surface before asking for lateral
                // correction. Always bound drift against the original stroke.
                Goal.SetRotation(Actual.GetRotation().GetNormalized());
                J.DoorPadClearanceInVehicle=Goal.GetRelativeTransform(MeasuredVehicle);
                if(J.RecoveryAttempts>0 && Along>=0. && Across<=.35 &&
                    FVector::Dist(Goal.GetLocation(),Start)-Along>.2)
                    Goal.AddToTranslation(Shift-Direction*Along);
                UE_LOG(LogTemp,Display,TEXT("DOOR_EMPTY_PAD_MEASURED task=%s turn_deg=%.3f rim_mm=%.3f"),
                    *J.Task.Id,FMath::RadiansToDegrees(Turn),10.*Rim);
            }
        }
        const FVector Remaining=Goal.GetLocation()-Actual.GetLocation();
        const double RemainingAlongCm=FVector::DotProduct(Remaining,Direction);
        if(J.bHaltedAtWithdrawalEnd && !ClearingPad && RemainingAlongCm>.5)
        {
            // Physics can settle behind the plane after braking. Reconnect
            // outward from the measured pose if more travel is still needed.
            J.bHaltedAtWithdrawalEnd=false;J.bCommanded=false;J.Stable=0.;
        }
        if(RemainingAlongCm<=0.&&!J.bHaltedAtWithdrawalEnd)
        {
            // An already-cleared tool must never be driven back toward the part.
            J.Robot->Halt();J.bHaltedAtWithdrawalEnd=true;
        }
        if(ClearingPad && J.bHaltedAtWithdrawalEnd && Remaining.Size()>.5)
        {Fault(FString::Printf(TEXT("도어 패드 근접 해제 자세 이탈 · 위치 %.1f mm"),Remaining.Size()*10.),&J);return;}
        if(J.bHaltedAtWithdrawalEnd||Move(J,Goal))
        {
            auto* Tool=J.Robot->ChaosPhysics->ToolBody();
            const bool Cleared=ClearingPad ?
                Remaining.Size()<=.5 && Actual.GetRotation().AngularDistance(Goal.GetRotation())<=FMath::DegreesToRadians(.5) :
                RemainingAlongCm<=.5;
            const bool Measured=Cleared
                &&Tool->GetPhysicsLinearVelocityAtPoint(Actual.GetLocation()).Size()<=.2
                &&Tool->GetPhysicsAngularVelocityInRadians().Size()<=.01;
            J.Stable=Measured?J.Stable+Dt:0.;
            if(J.Stable<.2)return;
            if(ClearingPad)
            {
                const double PadTravel=FVector::DotProduct(Actual.GetLocation()-Start,Direction);
                J.DoorPadClearanceInVehicle.Reset();
                J.PadClearanceEndInVehicle=MeasuredVehicle.InverseTransformPosition(Actual.GetLocation());
                J.bHaltedAtWithdrawalEnd=false;J.bCommanded=false;J.Elapsed=J.Stable=0.;
                UE_LOG(LogTemp,Display,TEXT("DOOR_PAD_CLEAR task=%s travel_cm=%.3f"),*J.Task.Id,PadTravel);
                return;
            }
            const FVector Released=MeasuredVehicle.TransformPosition(J.ReleasedTCPInVehicle);
            J.VerifiedWithdrawalCm=FVector::DotProduct(Actual.GetLocation()-Released,(Goal.GetLocation()-Released).GetSafeNormal());
            UE_LOG(LogTemp,Display,TEXT("WITHDRAWAL_VERIFIED task=%s travel_cm=%.3f error_mm=%.3f ahead_mm=%.3f lateral_mm=%.3f"),
                *J.Task.Id,J.VerifiedWithdrawalCm,Remaining.Size()*10.,-10.*RemainingAlongCm,10.*(Remaining-Direction*RemainingAlongCm).Size());
            if(Door){J.Stage=11;J.Elapsed=J.Stable=0;J.bCommanded=false;}
            else
            {
                if(!P->IsRetainedOn(Vehicle.Get())||P->Grip||J.ForbiddenContacts)
                {Fault(TEXT("빈팔 후퇴 후 허브 고정 검사 실패"),&J);return;}
                J.RetreatAt=Clock;
                J.Stage=13;J.bCommanded=false;J.Elapsed=J.Stable=0.;
            }
        }
    }
    else if(J.Stage==13)
    {
        if(!P->IsRetainedOn(Vehicle.Get()) || IsValid(P->Grip)){Fault(TEXT("원위치 복귀 중 장착 유지 실패"),&J);return;}
        J.Robot->SetMotionPart(nullptr,false,!Door);
        if(!J.bCommanded)
        {
            J.Robot->FactoryRouteId.Reset();J.Robot->FactorySpeedFraction=P->Settings.Return;
            const auto* Prior=P->Verified.IsValid()?P->Verified->Motions.Find(13):nullptr;
            const bool Known=Prior && Prior->GoalTCP.Equals(J.HomePath.GoalTCP,.001) &&
                J.Robot->TryKnownMotion(*Prior,J.HomePath.GoalTCP,true,true);
            if(Known)++P->ReplayedLegs;
            if(!Known && !(J.HomePath.Samples.Num()>1 && J.Robot->TryKnownMotion(J.HomePath,J.HomePath.GoalTCP,false,true)))
            {
                if(!J.PendingAssembly)J.PendingAssembly=FactoryAssemblyPathPlanner::BeginHome(*J.Robot.Get(),!Door);
                FAssemblyPath Home;FString Why;
                const auto Progress=J.PendingAssembly->Advance(Home,Why);
                if(Progress==FactoryAssemblyPathPlanner::EProgress::Pending)return;
                J.PendingAssembly.Reset();
                if(Progress==FactoryAssemblyPathPlanner::EProgress::Failed)
                {Fault(J.Task.Id+TEXT(" · 빈팔 원위치 경로 실패 · ")+Why,&J);return;}
                J.HomePath=MoveTemp(Home.Legs[FAssemblyPath::Home]);
                if(!J.Robot->TryKnownMotion(J.HomePath,J.HomePath.GoalTCP,false,true))
                {Fault(J.Task.Id+TEXT(" · 복귀 경로 시작 자세 이탈"),&J);return;}
            }
            if(P->Settings.FastParts.Contains(P->Id) && !P->bInterrupted && J.RecoveryAttempts==0)
                J.Robot->MonitorFastTransit();
            J.bCommanded=true;
        }
        J.Stable=J.Robot->AtFactoryHome()?J.Stable+Dt:0.;
        if(J.Stable>=.2)
        {
            const auto& Motion=J.Robot->CurrentMotion();
            if(Motion.Samples.Num()>1)
            {
                auto& Saved=P->Candidate.Motions.Add(13,Motion);
                Saved.Duration*=FMath::Clamp(J.Robot->FactorySpeedFraction,.1,1.);
            }
            P->bHomeConfirmed=true;
            if(Door)ParkedDoorArms.Add(J.Robot);
            if(J.AssemblyPath)
            {
                J.CommandedAssemblyLegs|=uint8(1u<<FAssemblyPath::Home);
                J.FirstPassedWall=FPlatformTime::Seconds()-J.PlanStartWall;
                J.PlanPassedUtc=FDateTime::UtcNow();
                if(!P->bInterrupted && !J.AssemblyPath->bCacheHit && !J.AssemblyPath->Save(J.PathCache,J.PathInput,J.Robot->GetActorTransform()))
                    UE_LOG(LogTemp,Warning,TEXT("FACTORY_WHEEL_CACHE_WRITE task=%s"),*J.Task.Id);
            }
            FinishProgram(*P);
            J.bComplete=true;++CompletedTasks;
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
        else {P->bMounted=true;RegisterInstalledBody(P->Rigid.Get());J.Stage=13;J.bCommanded=false;J.Stable=J.Elapsed=0.;}
    }
}
void UFactoryChaosSimulation::PrepareNextOpticalSurface()
{
    if(OpticalQueue.IsEmpty())return;
    auto* Body=OpticalQueue[0].Get();
    if(!Body || Body->PrepareOpticalLandmarks(12,FPlatformTime::Seconds()+.0015))OpticalQueue.RemoveAt(0,1,EAllowShrinking::No);
}
void UFactoryChaosSimulation::TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick)
{
    Super::TickComponent(Dt,Type,Tick);
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryWheelRecoveryTest"))){TickWheelRecoveryCheck(Dt);return;}
    PrepareNextOpticalSurface();
    if(LineOwner.IsValid())return;
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryDoorStationTest"))){TickDoorCheck(Dt);if(TestPhase==99)return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest"))){TickModuleCheck(Dt);return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosTest"))){TickChecks(Dt);return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosCycleTest"))&&TickCycleCheck())return;
    if(!IsPrepared())return;
    if(Pipeline)
    {
        if(Vehicle.IsValid())StepProduct(Dt);
        for(UFactoryChaosSimulation* Other:Following)if(Other->Vehicle.IsValid())
        {
            Other->bPublishMeasurements=bPublishMeasurements;
            Other->StepProduct(Dt);
        }
        Pipeline->Observe(*this,FMath::Min(Dt,UPhysicsSettings::Get()->MaxPhysicsDeltaTime));
        return;
    }
    StepProduct(Dt);
}
void UFactoryChaosSimulation::StepProduct(float Dt)
{
    if(bStockStaged || !Vehicle.IsValid())return;
    for(auto& Pair:WheelRecoveryMachines)if(IsValid(Pair.Value)
        &&(!bRunning||Pair.Value->Cleared()||Pair.Value->Failed()))Pair.Value->Advance(Dt,false,bRunning);
    if(LineOwner.IsValid())PrepareNextOpticalSurface();
    Dt=FMath::Min(Dt,UPhysicsSettings::Get()->MaxPhysicsDeltaTime);
    Clock+=Dt;
    LineRoot()->RefreshSafetyActors();
    AdvanceFeeds(Dt);
    UpdateVacuumGrips(Dt);
    Sample();
    double AttachedMassKg=0.;
    UpdateDoorLaserScan(Dt);
    if(bRunning&&FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosCycleTest"))
        &&FMath::FloorToInt(Clock/5.)!=FMath::FloorToInt((Clock-Dt)/5.))
        UE_LOG(LogTemp,Display,TEXT("PRODUCT_PROGRESS t=%.1f stage=%d complete=%d carriage_error_cm=%.2f velocity_cm_s=%.2f number=%d"),
            Clock,int32(LineStage),CompletedTasks,FVector::Distance(MeasuredCarriage.GetLocation(),CarriageTarget),MeasuredCarriageVelocity.Size(),LineNumber);
    for(auto B:Bodies)if(!B.IsValid()||!B->HasFiniteState()){Fault(TEXT("물리 상태 무효"));return;}
    for(auto* Connection:Connections)if(UFactoryPhysicsConstraint::Broken(Connection)){Fault(TEXT("차체·운반대·지지대 연결 유지 실패"));return;}
    for(auto& Pair:Parts)
    {
        auto& Part=Pair.Value;
        if(!(Part.bMounted||IsValid(Part.Mount)))continue;
        if(!UFactoryPhysicsConstraint::Broken(Part.Mount))
        {
            if(Part.Rigid.IsValid())AttachedMassKg+=Part.FoldingSeat.IsValid()?AFactoryFoldingBench::TransportMassKg:Part.Rigid->MassKg;
            continue;
        }
        Part.bMounted=false;Part.bNeedsMountRepair=true;
        AFactoryPhysicsBody::Release(Part.Mount);
        UnregisterInstalledBody(Part.Rigid.Get());
        Fault(TEXT("장착 모듈 연결 소실 · ")+Part.Id,nullptr,Part.Id);
    }
    const bool Docked=DriveCarriage(Dt,AttachedMassKg);
    if(!bRunning)
    {
        // Only the product carrying the current payload drives the shared wrist.
        // Physics and gravity continue to run while the operator reads the fault.
        if(bResumeThisProduct && !WaitingDock.IsSet())
            for(int32 I=ModuleIndex;I<=ModuleIndex+1;++I)if(IsCurrentModule(I))
            {
                const auto* Held=Parts.Find(ModuleSequence[I]);
                if(Held && Held->Rigid.IsValid() && !UFactoryPhysicsConstraint::Broken(Held->Grip))
                    Handler(Held->Id).HoldWithPayload(*Held);
            }
        if(!LineRoot()->Pipeline){SeatHandler.Hold();RightSeatHandler.Hold();GlassHandler.Hold();}
        return;
    }
    auto* R=Runtime();
    if(!LineOwner.IsValid())R->SimulationSeconds=Clock;
    if(LineStage!=ELineStage::Wheels || WaitingDock.IsSet())
        for(auto& J:Jobs)if(!J.bComplete && J.Stage==13 && J.Task.PartType==TEXT("wheel"))
        {
            StepRobotJob(J,Dt);if(!bRunning)return;
        }
    if(WaitingDock.IsSet())
    {
        DockWaitSeconds+=Dt;
        TransferTo(WaitingDock.GetValue(),WaitingStage);
        return;
    }
    PhaseTime+=Dt;
    if(LineStage==ELineStage::DockWheels||LineStage==ELineStage::DockCabin||LineStage==ELineStage::DockDoors||LineStage==ELineStage::Outfeed)TransferSeconds+=Dt;
    else AssemblySeconds+=Dt;
    if(LineStage==ELineStage::DockWheels||LineStage==ELineStage::DockCabin||LineStage==ELineStage::DockDoors)
    {
        // Overlap cold LOD-tree construction with the first carrier trip.
        // This snapshot is only for warming the shared immutable mesh cache.
        // Job admission always captures the actual docked scene again.
        if(LineStage==ELineStage::DockWheels && LineNumber==1 && PhaseTime<4. &&
           LineRoot()->Pipeline && FApp::CanEverRender())
        {
            for(const auto& Job:Jobs)
                if(Job.Task.PartType==TEXT("wheel") && Job.Robot.IsValid())
                {
                    FRobotMotionScene Warm;
                    Warm.Capture(*Job.Robot.Get(),nullptr,false);
                    Warm.PrepareGeometry(false);
                    break;
                }
        }
        const auto& Station=LineStage==ELineStage::DockWheels?WheelStation:LineStage==ELineStage::DockCabin?ModuleDock(ModuleSequence[ModuleIndex]):DoorStation;
        StableTime=ConfirmVehicleDock(Station,Docked)?StableTime+Dt:0;
        if(StableTime>.4){LineStage=LineStage==ELineStage::DockWheels?ELineStage::Wheels:LineStage==ELineStage::DockCabin?ELineStage::Cabin:ELineStage::Doors;PhaseTime=StableTime=0;R->RunState=EFactoryRunState::Approach;}
        else if(PhaseTime>90){Fault(FString::Printf(TEXT("차체 도킹 실패 · 위치 편차 mm %s · 회전 %.3f°"),
            *((MeasuredVehicle.GetLocation()-Station.GetLocation())*10.).ToCompactString(),
            FMath::RadiansToDegrees(MeasuredVehicle.GetRotation().AngularDistance(Station.GetRotation()))));return;}
    }
    else if(LineStage==ELineStage::Cabin)
    {
        StepCabin(Dt);
        if(!bRunning)return;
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
            FinalInspectionAt=Clock;
            FTransform Exit=DoorStation;Exit.AddToTranslation(RailAxis*FactoryP2Line::ExitTravelCm);
            TransferTo(Exit,ELineStage::Outfeed);
        }
    }
    else if(LineStage==ELineStage::Outfeed)
    {
        FTransform Exit=DoorStation;Exit.AddToTranslation(RailAxis*FactoryP2Line::ExitTravelCm);
        StableTime=ConfirmVehicleDock(Exit,Docked,true)?StableTime+Dt:0.;
        if(StableTime>.4)
        {
            FString Detail;
            if(!InspectProduct(Detail)){Fault(TEXT("반출 재검사 · ")+Detail);return;}
            R->CompletionInterval=R->PreviousExit>=0?R->SupplyClock-R->PreviousExit:-1.;
            R->PreviousExit=R->SupplyClock;++R->ExitedVehicles;
            bRunning=false;R->LastCycleSeconds=Clock;
            if(auto* Flow=LineRoot()->Pipeline.Get())Flow->Outfeed(*this);
            R->RunState=LineRoot()->HasActiveLine()?EFactoryRunState::Transfer:EFactoryRunState::Complete;
            if(R->RecentOutfeeds.Num()==2)R->RecentOutfeeds.RemoveAt(0);
            R->RecentOutfeeds.Add(FString::Printf(TEXT("%d호차 %s · %d/%d · %.1f초"),
                R->ExitedVehicles,*ProductId.ToString(EGuidFormats::Digits).Left(8),CompletedTasks,OperationCount(),R->LastCycleSeconds));
            WriteProductResult(true);
            if(FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosCycleTest")) && FParse::Param(FCommandLine::Get(),TEXT("FactoryTwoProducts")))
            {
                // Record at the physical exit before supply can begin the next
                // product on the next runtime tick. Exercise automatic supply.
                TestValues.Add(TEXT("outfeed/")+ProductId.ToString(EGuidFormats::Digits),R->ExitedVehicles);
                if(R->ExitedVehicles==1)TestValues.Add(TEXT("first_exit"),R->SupplyClock);
            }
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
            if(LineStage==ELineStage::Doors && RearDoorPending(J.Task.Id))continue;
            if(Busy.Contains(J.Robot.Get()))continue;
            Busy.Add(J.Robot.Get());
            StepRobotJob(J,Dt);if(!bRunning)return;
        }

        if(!Done && LineStage==ELineStage::Wheels && LineRoot()->Pipeline && WheelStationClearForTransfer())
        {
            UE_LOG(LogTemp,Display,TEXT("WHEEL_STATION_RELEASE t=%.3f · empty arm returning outside carrier sweep"),Clock);
            Done=true;
        }
        if(Done)
        {
            if(LineStage==ELineStage::Wheels)TransferTo(CabinDock,ELineStage::DockCabin);
            else {LineStage=ELineStage::Inspection;PhaseTime=StableTime=0;}

        }
    }
    for(auto& Job:Jobs)if(Job.ActiveLaserStep!=INDEX_NONE&&Clock-Job.Laser[Job.ActiveLaserStep].SampleTime>=1.25)
        Job.ActiveLaserStep=INDEX_NONE;
    UpdateWheelLaserVisual();
    // Keep transitions immediate and avoid formatting one string per vehicle per tick.
    if((!LineOwner.IsValid() || !LineRoot()->Vehicle.IsValid()) &&
       (PhaseTime<=Dt || FMath::FloorToInt(Clock*10.)!=FMath::FloorToInt((Clock-Dt)*10.)))
        R->Status=LineRoot()->Summary();
}
bool UFactoryChaosSimulation::StepCabinPart(FFactoryChaosPart& Part,double Dt,bool PrepareOnly)
{
    auto* R=Runtime();
    auto& ModuleStation=Handler(Part.Id);
    const FString Group=FFactoryModuleStation::Group(Part.Id);
    if(!GroupStart.Contains(Group))GroupStart.Add(Group,Clock);
    if(!Part.Settings.SensorsConnected){Fault(TEXT("로봇 자세 센서 분리 · ")+Part.SensorRobotId+TEXT(" · ")+Part.Id,nullptr,Part.Id);return false;}
    if(!Part.bFeedArrived)return false;
    if(const auto* Arm=R->CabinArmFor(Part.Id);Arm && UpdateSafetyHold(Part,*Arm,Dt))
    {
        if(Part.Grip && UFactoryPhysicsConstraint::Broken(Part.Grip))
        {Fault(Part.Id+TEXT(" · 안전 정지 중 파지 연결 소실"),nullptr,Part.Id);return false;}
        ModuleStation.HoldWithPayload(Part);
        return false;
    }
    if(UFactoryPhysicsConstraint::Broken(ChassisClamp.Get())){Fault(TEXT("차체 고정 이상 · 카메라 장착 기준 무효"));return false;}
    if(!Part.Vision.Chassis.Valid())ReuseLockedChassisView(Part);
    if(Part.Candidate.Part.IsEmpty())
    {
        const auto* Arm=R->CabinArmFor(Part.Id);
        if(!Arm){Fault(Part.Id+TEXT(" · 로봇 누락"));return false;}
        BeginProgram(Part,Part.Id,Arm->WorkFrame(),Part.MountInVehicle*MeasuredVehicle,Arm->Home().GetRelativeTransform(Arm->WorkFrame()));
    }
    const auto Result=ModuleStation.Step(GetOwner(),*Vehicle.Get(),Part,Dt,Clock,MaxSampleAge,ActualVacuumPressurePa,ModuleDock(Part.Id),MeasuredCarriage,PrepareOnly);
    Part.StationToolId=ModuleStation.ToolInstanceId();
    Part.EmptyToolTravelCm=ModuleStation.MeasuredRackTravelCm;
    if(Part.bMounted)RegisterInstalledBody(Part.Rigid.Get());
    if(Result==EFactoryModuleStep::Failed)
    {
        Fault(R->ObjectName(Part.SensorRobotId)+TEXT(" · ")+ModuleDisplayName(Part.Id)+TEXT(" · ")+ModuleStation.Error,nullptr,Part.Id);
        auto& Issue=R->Inspection().InteractionIssue.GetValue();
        Issue.RobotId=Part.SensorRobotId;Issue.PartId=Issue.TaskId=Part.Id;
        Issue.Objects={Part.SensorRobotId,Part.Id,TEXT("vehicle_1")};return false;
    }
    if(PrepareOnly)return ModuleStation.PreparedFor(Part.Id);
    if(Result==EFactoryModuleStep::Complete)
    {
        if(!Part.bMounted||UFactoryPhysicsConstraint::Broken(Part.Mount)||IsValid(Part.Grip))
        {Fault(Part.Id+TEXT(" · 장착 인계 확인 실패"));return false;}
        FString RowIssue;
        if(const auto* Row=SeatRow(Part.Id);Row && !Row->CheckVisuals(Part.Rigid->VisualPose(),RowIssue))
        {Fault(RowIssue);return false;}
        if(!Part.bHomeConfirmed){Fault(Part.Id+TEXT(" · 원위치 확인 누락"));return false;}
        FinishProgram(Part);
        ++CompletedTasks;
        ModuleStation.FinishJob();
        return true;
    }
    return false;
}

void UFactoryChaosSimulation::StepCabin(double Dt)
{
    if(!ModuleSequence.IsValidIndex(ModuleIndex)){Fault(TEXT("조립할 모듈 인덱스 오류"));return;}
    const FString& First=ModuleSequence[ModuleIndex];
    const FString Group=FFactoryModuleStation::Group(First);
    auto& L=Parts.FindChecked(First);
    if(!FrontSeats.bConsidered && ModuleIndex==0 && LineRoot()->bSplitSeatHandlers &&
        First==TEXT("module:Seat_Front_L") && ModuleSequence.IsValidIndex(1) &&
        ModuleSequence[1]==TEXT("module:Seat_Front_R") && !WaitingDock.IsSet() &&
        !FParse::Param(FCommandLine::Get(),TEXT("FactorySerialSeats")))
    {
        auto& R=Parts.FindChecked(ModuleSequence[1]);
        if(L.bFeedArrived && R.bFeedArrived && L.SensorRobotId!=R.SensorRobotId && &Handler(L.Id)!=&Handler(R.Id))
        {
            // Snapshot both jobs at the dock. No pickup command is issued
            // before the planned occupied volumes of both robots are known.
            const bool ReadyL=StepCabinPart(L,Dt,true);
            if(!bRunning)return;
            const bool ReadyR=StepCabinPart(R,Dt,true);
            if(!bRunning || !ReadyL || !ReadyR)return;
            const double Before=FPlatformTime::Seconds();
            if(!FrontSeats.Plan(Handler(L.Id),L,Handler(R.Id),R,Vehicle->VisualPose()))
            {
                // Replan the right arm from the actual parked wrist after
                // the left seat is installed. Do not reuse this admission.
                FString Why;
                if(!Handler(R.Id).ResumeCheckpoint(true,Why)){Fault(Why,nullptr,R.Id);return;}
                R.Candidate=FFactoryCycleProgram();R.Verified.Reset();R.AutomaticPath.Reset();
                FrontSeats.Overlap=nullptr;
            }
            FrontSeats.PlanSeconds=FPlatformTime::Seconds()-Before;
            UE_LOG(LogTemp,Display,TEXT("FRONT_PAIR_PLAN parallel=%d gate=%d release_after=%d wall_ms=%.3f %s"),
                FrontSeats.bParallel,FrontSeats.Gate,FrontSeats.ReleaseAfter,FrontSeats.PlanSeconds*1000.,*FrontSeats.Decision);
        }
        else if(!L.bFeedArrived || !R.bFeedArrived)return;
        else {FrontSeats.bConsidered=true;FrontSeats.Decision=TEXT("독립 로봇 두 대 필요");}
    }
    if(FrontSeats.Active())
    {
        auto& R=Parts.FindChecked(ModuleSequence[ModuleIndex+1]);
        if(!FrontSeats.Observe(Handler(L.Id),L,Handler(R.Id),R,Dt))
        {Fault(TEXT("앞좌석 반입 중 두 시트의 이동 여유 부족 · 좌우 로봇 정지"),nullptr,R.Id);return;}
        for(int32 I=0;I<2 && bRunning;++I)
        {
            if(!FrontSeats.Pending(I))continue;
            auto& Part=I?R:L;
            if(!StepCabinPart(Part,Dt))continue;
            FrontSeats.HomeAt[I]=Clock;
            UE_LOG(LogTemp,Display,TEXT("FRONT_PAIR_HOME part=%s time_s=%.3f"),*Part.Id,Clock);
        }
        if(!bRunning || FrontSeats.Active())return;
        if(!L.IsRetainedOn(Vehicle.Get()) || !R.IsRetainedOn(Vehicle.Get()) ||
           !L.bHomeConfirmed || !R.bHomeConfirmed || !L.StationToolId || !R.StationToolId ||
           L.StationToolId==R.StationToolId || L.Grip || R.Grip)
        {Fault(TEXT("앞좌석 두 곳의 장착·복귀 인계 실패"));return;}
        UE_LOG(LogTemp,Display,TEXT("FRONT_PAIR_DONE held_s=%.3f ingress_s=%.3f wait_s=%.3f"),
            FrontSeats.HeldTogether,FrontSeats.InsideTogether,FrontSeats.WaitSeconds);
        FrontSeats.Overlap=nullptr;
        ModuleIndex+=2;
    }
    else
    {
        if(!StepCabinPart(L,Dt))return;
        ++ModuleIndex;
    }
    if(ModuleIndex==ModuleSequence.Num() || Group!=FFactoryModuleStation::Group(ModuleSequence[ModuleIndex]))
        GroupEnd.Add(Group,Clock);
    if(ModuleIndex==ModuleSequence.Num())TransferTo(DoorStation,ELineStage::DockDoors);
    else if(!ModuleDock(First).Equals(ModuleDock(ModuleSequence[ModuleIndex])))
        TransferTo(ModuleDock(ModuleSequence[ModuleIndex]),ELineStage::DockCabin);
}

void UFactoryChaosSimulation::StepRobotJob(FFactoryChaosJob& J,double Dt)
{
    auto* Arm=J.Robot.Get();
    if(J.WheelRecoveryPhase){AdvanceWheelRecovery(J,Dt);return;}
    const auto Reserved=[Arm](const UFactoryChaosSimulation* Product)
    {return Product->Jobs.ContainsByPredicate([Arm](const FFactoryChaosJob& Other){return Other.WheelRecoveryPhase && Other.Robot.Get()==Arm;});};
    const auto* Root=LineRoot();
    if(Reserved(Root))return;
    for(const UFactoryChaosSimulation* Product:Root->Following)if(Reserved(Product))return;
    const int32 Hits=Arm?Arm->TaughtRouteHits:0,Plans=Arm?Arm->PlannedRouteCount:0;
    ON_SCOPE_EXIT { if(Arm){J.RouteHits+=Arm->TaughtRouteHits-Hits;J.OnlinePlans+=Arm->PlannedRouteCount-Plans;} };
    // Inspect the physical connection first so a dropped part is not
    // misreported as a mere tracking error when both happen together.
    if(auto* Part=Parts.Find(J.Task.PartId))
    {
        if(J.Stage>=2 && J.Stage<=6 && UFactoryPhysicsConstraint::Broken(Part->Grip))
        {if(BeginWheelRecovery(J))return;Fault(TEXT("파지 연결 이상 · 부품 유지 실패"),&J);return;}
        const bool WasHeld=Part->bSafetyHeld;
        if(Arm && UpdateSafetyHold(*Part,*Arm,Dt))
        {
            if(!WasHeld){Arm->Halt();J.bCommanded=false;J.PendingAssembly.Reset();}
            return;
        }
    }
    const int32 BeforeSkips=Arm?Arm->SkippedTransitChecks():0;
    ON_SCOPE_EXIT {if(Arm)if(auto* P=Parts.Find(J.Task.PartId))P->SkippedDuplicateChecks+=Arm->SkippedTransitChecks()-BeforeSkips;};
    FRobotControlFeedback Feedback;
    if(!J.Robot.IsValid()||!J.Robot->StepControlWithFeedback(Dt,Feedback))
    {
        if(J.Robot.IsValid()&&BeginRecovery(J,Feedback))return;
        Fault(J.Task.Id+TEXT(" · 로봇 제어 실패 · ")+(J.Robot.IsValid()?J.Robot->LastStatus:TEXT("로봇 없음")),&J);return;
    }
    StepJob(J,Dt);
}

bool UFactoryChaosSimulation::WheelStationClearForTransfer() const
{
    for(const auto& Job:Jobs)
        if(Job.Task.PartType==TEXT("wheel") && !Job.bComplete &&
            (Job.Stage!=13 || Job.WheelRecoveryPhase || !Job.bCommanded || Job.RetreatAt<0.))return false;

    FBox Occupied=Vehicle->Body->Bounds.GetBox()+Carriage->Body->Bounds.GetBox();
    for(const auto& It:Parts)if(IsValid(It.Value.Mount)&&It.Value.Rigid.IsValid())
        Occupied+=It.Value.Rigid->Body->Bounds.GetBox();
    const FBox Corridor=(Occupied+Occupied.ShiftBy(CabinDock.GetLocation()-MeasuredVehicle.GetLocation())).ExpandBy(2.);
    for(const auto& J:Jobs)
    {
        if(J.Task.PartType!=TEXT("wheel") || J.bComplete)continue;
        const auto* Part=Parts.Find(J.Task.PartId);
        if(!Part || Part->bSafetyHeld || !Part->IsRetainedOn(Vehicle.Get()) || Part->Grip)return false;
        const auto* Arm=J.Robot.Get();
        if(!Arm || !Arm->ChaosPhysics || !Arm->ChaosPhysics->Ready() || Arm->IsMotionPlanning())return false;
        const auto& Path=Arm->CurrentMotion().Samples;
        if(Path.Num()<2)return false;
        const auto& Links=Arm->ChaosPhysics->Links;
        for(const auto& Link:Links)if(!Link || !Link->Body || Link->Body->Bounds.GetBox().Intersect(Corridor))return false;
        // Verify each return sweep against the entire carrier travel envelope.
        for(int32 K=1;K<Path.Num();++K)
        {
            const auto& A=Path[K-1];const auto& B=Path[K];
            double Travel=0.;for(int32 I=0;I<A.Num();++I)Travel+=FMath::Abs(B[I]-A[I]);
            const int32 N=FMath::Max(1,FMath::CeilToInt(Travel/FMath::DegreesToRadians(1.)));
            for(int32 T=0;T<=N;++T)
            {
                auto Q=A;for(int32 I=0;I<Q.Num();++I)Q[I]=FMath::Lerp(A[I],B[I],double(T)/N);
                FTransform TCP;TArray<FTransform> Frames;
                if(!FRobotKinematics::ForwardKinematics(Arm->GetDefinitions(),Q,Arm->ToolInLastJointCm,TCP,&Frames))return false;
                double Chain=0.;FVector Prev=FVector::ZeroVector;
                for(const auto& Frame:Frames){Chain+=FVector::Dist(Prev,Frame.GetLocation());Prev=Frame.GetLocation();}
                Chain+=FVector::Dist(Prev,TCP.GetLocation());
                for(int32 I=0;I<Links.Num();++I)
                {
                    const auto* Link=Links[I].Get();const auto Ext=Link->Body->GetUnscaledBoxExtent();
                    const auto Pose=Link->ShapeInVisual*Frames[I]*Arm->GetActorTransform();
                    const double Margin=(Chain+Ext.Size()+Link->ShapeInVisual.GetLocation().Size())*Travel/(2.*N);
                    if(FBox(-Ext,Ext).TransformBy(Pose).ExpandBy(Margin).Intersect(Corridor))return false;
                }
                const auto& Jaw=Arm->WheelJaw;const double Pad=100.*Jaw.PadRadiusM;
                const FVector Ext(Jaw.HalfPadSpacingCm+Pad,Jaw.HalfOpeningCm+2.*Pad,Pad);
                if(FBox(-Ext,Ext).TransformBy(TCP*Arm->GetActorTransform()).ExpandBy((Chain+Ext.Size())*Travel/(2.*N)).Intersect(Corridor))return false;
            }
        }
    }
    return true;
}

void UFactoryChaosSimulation::TransferTo(const FTransform& Destination,ELineStage DockStage)
{
    auto* Root=LineRoot();
    if(auto* Flow=Root->Pipeline.Get())
    {
        if(!Flow->ClearToDock(*Root,LineNumber,Destination.GetLocation()))
        {
            if(!WaitingDock.IsSet())UE_LOG(LogTemp,Display,TEXT("P2_LINE_WAIT number=%d stage=%d line_s=%.3f stop_x_cm=%.1f"),LineNumber,int32(DockStage),Runtime()->SupplyClock,Destination.GetLocation().X);
            if(!WaitingDock.IsSet())WaitingDock=Destination;
            WaitingStage=DockStage;return;
        }
        if(LineOwner.IsValid() && (DockStage==ELineStage::DockCabin||DockStage==ELineStage::DockDoors))
        {
            const auto Kind=DockStage==ELineStage::DockDoors?FFactoryPipeline::EStock::Door:
                FFactoryModuleStation::UsesGlassArm(ModuleSequence[ModuleIndex])?FFactoryPipeline::EStock::Glass:FFactoryPipeline::EStock::Seat;
            if(!Flow->Supply(*this,Kind)){Fault(TEXT("해당 공정의 부품 공급 실패"));return;}
        }
        UE_LOG(LogTemp,Display,TEXT("P2_LINE_TRANSFER number=%d stage=%d line_s=%.3f stop_x_cm=%.1f"),LineNumber,int32(DockStage),Runtime()->SupplyClock,Destination.GetLocation().X);
    }
    const FVector Target=Destination.GetLocation();
    WaitingDock.Reset();
    CarriageTarget=MeasuredCarriage.GetLocation()+Target-MeasuredVehicle.GetLocation();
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
        if(Part.LastVacuumJoint.Get()==Part.Grip && Part.LastVacuumLimitN==CapacityN)continue;
        Part.LastVacuumJoint=Part.Grip;Part.LastVacuumLimitN=CapacityN;
        Part.Grip->SetLinearBreakable(true,CapacityN*100.);
        double TorqueLimit=CapacityN*(Door?.15:.20);
        if(Door && Part.TransportGrip.IsValid())
        {
            auto Grip=Part.TransportGrip;Grip.NormalN=CapacityN;
            TorqueLimit=Grip.TorqueLimitNm();
        }
        Part.Grip->SetAngularBreakable(true,TorqueLimit*10000.);
    }
}
UPhysicsConstraintComponent* FFactoryChaosPart::CreateAssemblyMount(AActor* Owner,AFactoryPhysicsBody& Car,const FTransform& Pose) const
{
    if(!Rigid.IsValid())return nullptr;
    const bool Wheel=Type==TEXT("wheel");
    const bool Glass=Type==TEXT("Windshield")||Type==TEXT("RearGlass");
    const double ForceN=Wheel?50000.:Glass?9000.:25000.;
    const double TorqueNm=Wheel?5000.:Glass?1200.:3500.;
    auto* Support=FoldingSeat.IsValid()?FoldingSeat->DockSupport(&Car):&Car;
    if(!Support || (FoldingSeat.IsValid() && !FoldingSeat->AlignedToJig(*this)))return nullptr;
    return AFactoryPhysicsBody::Connect(Owner,Rigid->Body,Support->Body,Pose,ForceN,TorqueNm);
}

bool FFactoryChaosPart::IsRetainedOn(const AFactoryPhysicsBody* Car) const
{
    if(!IsValid(Car)||!Rigid.IsValid()||!bMounted||UFactoryPhysicsConstraint::Broken(Mount))return false;
    UPrimitiveComponent *First=nullptr,*Second=nullptr;
    FName FirstBone,SecondBone;
    Mount->GetConstrainedComponents(First,FirstBone,Second,SecondBone);
    const auto* Support=FoldingSeat.IsValid()?FoldingSeat->DockSupport(Car):Car;
    return Support && ((First==Rigid->Body.Get()&&Second==Support->Body.Get()) ||
                       (Second==Rigid->Body.Get()&&First==Support->Body.Get()));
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
        if(P->FoldingSeat.IsValid()&&!P->FoldingSeat->IsLatched()){Detail=TEXT("후석 등받이 잠금 유지 실패");return false;}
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
{
    if(const auto* P=Parts.Find(Id);P && P->Rigid.IsValid()){Pose=P->Rigid->VisualPose();return true;}
    for(const UFactoryChaosSimulation* Other:Following)if(Other->PartPose(Id,Pose))return true;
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
    case ELineStage::Wheels:return Jobs.ContainsByPredicate([](const auto& J){return !J.bComplete && J.Stage==13 && J.Task.PartType==TEXT("wheel");})
        ? TEXT("휠 로봇 원위치 복귀"):TEXT("휠 장착");
    case ELineStage::DockDoors:return TEXT("도어 도크 이송");
    case ELineStage::Doors:return Jobs.ContainsByPredicate([](const auto& J){return !J.bComplete && J.Stage==13 && J.Task.PartType==TEXT("door");})
        ? TEXT("도어 로봇 대기 자세 복귀"):TEXT("도어 장착");
    case ELineStage::Inspection:return TEXT("최종 검사");
    case ELineStage::Outfeed:return TEXT("완성차 반출");
    default:return {};
    }
}
FString UFactoryChaosSimulation::Summary() const
{
    if(bStockStaged)return TEXT("생산 대기 · 첫 차체와 부품이 공급 위치에 준비되었습니다.");
    if(Pipeline && !Following.IsEmpty() && HasActiveLine())return LineWorkText()+TEXT("\n")+WheelRecoverySummary();
    FString Out=FString::Printf(TEXT("Chaos 강체 %d개 · 작업 %d/%d · %.2f초\n차체 구동력 %.0f N · 진공 차압 %.0f Pa\n"),BodyCount,CompletedTasks,OperationCount(),Clock,AppliedTransportForceN,ActualVacuumPressurePa);
    if(Runtime()->bDoorOnlyPreview)Out+=TEXT("문 전용 시험 · 선행 부품은 시험 초기 상태 · 차량 전체 생산 결과 아님\n");
    if(!Failure.IsEmpty())Out+=Failure+TEXT("\n");
    const TCHAR* Phases[]={TEXT("휠 공정 반입"),TEXT("휠 장착"),TEXT("실내 공정 이송"),TEXT("시트·유리 장착"),TEXT("도어 공정 이송"),TEXT("도어 장착"),TEXT("최종 유지 검사"),TEXT("완성차 반출")};
    Out+=FString::Printf(TEXT("차체 %s · %s\n"),*ProductId.ToString(EGuidFormats::Digits).Left(8),Phases[static_cast<uint8>(LineStage)]);
    for(const FString Name:{FString(TEXT("전석 조립")),FString(TEXT("후석 조립")),FString(TEXT("고정 유리 장착"))})
    {
        const double* StartTime=GroupStart.Find(Name);
        if(!StartTime){Out+=Name+TEXT(" · 대기\n");continue;}
        const double* EndTime=GroupEnd.Find(Name);
        const TCHAR* State=EndTime?TEXT("완료"):bRunning?TEXT("진행 중"):TEXT("중단");
        const double Time=EndTime?*EndTime:bRunning?Clock:Runtime()->SimulationSeconds;
        Out+=FString::Printf(TEXT("%s · %s · %.1f초\n"),*Name,State,Time-*StartTime);
    }
    for(int32 I=ModuleIndex;I<=ModuleIndex+1;++I)if(IsCurrentModule(I))
    {
        const auto& Id=ModuleSequence[I];
        const auto& Station=Handler(Id);
        const FString TaskStatus=Station.WaitingForOtherSeat()?FString(TEXT("중앙 구간 대기")):Station.Status;
        Out+=FString(FFactoryModuleStation::Group(Id))+(FrontSeats.Active()?TEXT(" 병렬 · "):TEXT(" · "))+ModuleDisplayName(Id)+TEXT(" · ")+TaskStatus+TEXT("\n");
    }
    const TCHAR* Stages[]={TEXT("공급 접근"),TEXT("파지 자세 확인"),TEXT("들어 올리기"),TEXT("장착 구역 운반"),TEXT("장착 전 정렬"),TEXT("직선 삽입"),TEXT("안착 검사"),TEXT("연결 유지 검사"),TEXT("툴 복귀"),TEXT("흔들림 감쇠"),TEXT("복구 후퇴"),TEXT("힌지 회전 · 도어 닫기"),TEXT("래치 무구동 유지 검사"),TEXT("빈팔 원위치 복귀")};
    for(const auto& J:Jobs)
    {
        const auto* Spec=FactoryTasks::Find(J.Task.Id);
        Out+=FString::Printf(TEXT("%s · %s · %s · 복구 %d/2\n"),*Runtime()->ObjectName(J.Task.RobotId),Spec?*Spec->Label:*J.Task.Id,J.bComplete?TEXT("연결 유지 확인 완료"):Stages[FMath::Clamp(J.Stage,0,13)],J.RecoveryAttempts);
    }
    return Out+WheelRecoverySummary()+TEXT("\n체결은 유한 강도 구속 모델입니다. 볼트 축력·접착 경화·응력 품질은 미평가. 물성/충돌 형상은 가정값입니다.");
}
void UFactoryChaosSimulation::PublishInspection()
{
    auto* R=Runtime();if(!R)return;
    for(UFactoryChaosSimulation* Other:Following)Other->PublishInspection();
    if(bShipped && !Vehicle.IsValid())return;
    const FString ProductPrefix=SensorPrefix();
    auto Publish=[&](FString Id,FString Label,FString Object,FString Unit,double Value,double SampleTime,bool Valid,bool Connected=true,const TCHAR* CameraSource=nullptr)
    {
        FFactorySensorValue V;V.Id=ProductPrefix+Id;V.Label=ProductPrefix.IsEmpty()?Label:FString::Printf(TEXT("%d호차 · %s"),LineNumber,*Label);
        V.ObjectId=Object;V.Unit=Unit;V.Value=Value;V.SampleTime=SampleTime;V.ClockTime=Clock;V.MaxAge=MaxSampleAge;
        V.Connected=Vehicle.IsValid()&&Connected;V.Valid=Valid;V.ExposureRecord=CameraSource!=nullptr;
        V.Source=CameraSource?CameraSource:TEXT("Chaos 실제 상태 / 이상적 가상 센서");R->Inspection().Publish(V);
    };
    auto PublishSource=[&](FString Id,FString Label,FString Object,FString Unit,double Value,double Time,bool Valid,FString Source)
    {FFactorySensorValue V;V.Id=ProductPrefix+Id;V.Label=ProductPrefix.IsEmpty()?Label:FString::Printf(TEXT("%d호차 · %s"),LineNumber,*Label);
        V.ObjectId=Object;V.Unit=Unit;V.Value=Value;V.SampleTime=Time;V.ClockTime=Clock;V.MaxAge=MaxSampleAge;
        V.Valid=Valid;V.Connected=Vehicle.IsValid();V.Source=Source;R->Inspection().Publish(V);};
    for(const auto& Job:Jobs)if(Job.WheelRecoveryPhase)
    {
        const bool Occupied=RecoveryZoneOccupied(Job.Robot.Get());
        PublishSource(Job.Task.Id+TEXT(".safety.occupied"),TEXT("회수 구역 작업자·장비 점유"),Job.Task.RobotId,TEXT("0/1"),Occupied?1.:0.,Clock,true,TEXT("가상 구역 센서 · 실제 작업자/장비 위치"));
        PublishSource(Job.Task.Id+TEXT(".recovery.phase"),TEXT("휠 회수·재공급 단계"),Job.Task.RobotId,TEXT("단계"),Job.WheelRecoveryPhase,Clock,true,TEXT("복구 실행기"));
    }
    for(const auto& Pair:Parts)
    {
        const auto& P=Pair.Value;
        if(P.Supply||P.bFeedArrived)Publish(P.Id+TEXT(".arrived"),TEXT("공급 도착"),P.SensorRobotId,TEXT("0/1"),P.bFeedArrived?1.:0.,P.SampleTime,P.SampleTime>=0.,P.Settings.SensorsConnected);
        if(!P.SensorRobotId.IsEmpty())
        {
            const auto Key=P.SensorRobotId+TEXT(".")+P.Id;
            if(P.SafetyStops)
                PublishSource(Key+TEXT(".safety.occupied"),P.Id+TEXT(" · 작업자 안전 정지"),P.SensorRobotId,TEXT("0/1"),
                    P.bSafetyHeld?1.:0.,Clock,true,TEXT("작업자·회수 장비 실측 위치"));
            auto View=[&](const TCHAR* Kind,const TCHAR* Label,const FFactoryWristReading& Shot,FVector Position)
            {
                if(!Shot.Attempts)return;
                const FString Base=Key+TEXT(".vision.")+Kind;
                const FString Name=P.Id+TEXT(" · ")+Label;
                const FString ViewSource=Shot.StationView==INDEX_NONE?FString(TEXT("손목 깊이 카메라 · 촬영 시점 기준")):
                    FString::Printf(TEXT("작업장 깊이 카메라 %d/8 · 촬영 시점 기준"),Shot.StationView+1);
                const TCHAR* Source=*ViewSource;
                Publish(Base+TEXT(".marks"),Name+TEXT(" 기준점"),P.SensorRobotId,TEXT("개"),Shot.Visible,Shot.AttemptAt,true,P.Settings.SensorsConnected,Source);
                for(int Axis=0;Axis<3;++Axis)
                {
                    const TCHAR* Suffix=Axis==0?TEXT("X"):Axis==1?TEXT("Y"):TEXT("Z");
                    Publish(Base+Suffix,Name+TEXT(" 카메라 ")+Suffix,P.SensorRobotId,TEXT("cm"),Position[Axis],Shot.AttemptAt,Shot.Valid(),P.Settings.SensorsConnected,Source);
                }
            };
            View(TEXT("pickup"),TEXT("픽업"),P.Vision.Pickup,P.Vision.Pickup.CentreInCameraCm);
            const auto& CarView=P.Vision.Chassis;
            View(TEXT("chassis"),TEXT("장착 기준"),CarView,
                CarView.CameraWorld.InverseTransformPosition((P.MountInVehicle*CarView.ObjectWorld).GetLocation()));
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
            PublishSource(Prefix+TEXT(".hits"),TEXT("손목 관측 기준점 수"),J.Task.PartId,TEXT("개"),
                L.HitCount,L.SampleTime,L.bValid,TEXT("Chaos 강체 기반 가상 8 cm 스캔 프록시"));
            PublishSource(Prefix+TEXT(".residual_mm"),TEXT("관측 정합/장착 위치 오차"),J.Task.PartId,TEXT("mm"),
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

bool UFactoryChaosSimulation::WheelCloseupTarget(int32 PreferredIndex,int32& WheelIndex,
    FVector& Wheel,FVector& Hub,FQuat& BodyRotation,FString& Stage,int32* JobStage) const
{
    if(const auto* P=ObservationProduct(false);P!=this)return P->WheelCloseupTarget(PreferredIndex,WheelIndex,Wheel,Hub,BodyRotation,Stage,JobStage);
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
    Stage=Selected->WheelRecoveryPhase?Selected->WheelRecoveryStatus:Selected->bComplete?TEXT("완료"):LineStage!=ELineStage::Wheels?TEXT("휠 공정 대기")
        :Stages[FMath::Clamp(Selected->Stage,0,8)];
    return true;
}

bool UFactoryChaosSimulation::ActiveWheelLaserVisual(FVector& Origin,FVector& Center,FQuat& Rotation,float& Progress) const
{
    if(const auto* P=ObservationProduct(false);P!=this)return P->ActiveWheelLaserVisual(Origin,Center,Rotation,Progress);
    if(!bEnableFrontLeftLaser||!bRunning||LineStage!=ELineStage::Wheels||!Vehicle.IsValid())return false;
    for(const FFactoryChaosJob& J:Jobs)if(J.Task.Id==TEXT("wheel_fl")&&J.ActiveLaserStep!=INDEX_NONE)
    {
        Origin=J.LaserOrigin;Center=J.LaserAim;
        Rotation=Vehicle->VisualPose().GetRotation();
        Progress=FMath::Clamp(float((Clock-J.Laser[J.ActiveLaserStep].SampleTime)/1.25),0.f,1.f);
        return true;
    }
    return false;
}

bool UFactoryChaosSimulation::DoorCloseupTarget(int32 PreferredIndex,int32& Index,FVector& Door,FVector& Hinge,
    FQuat& VehicleRotation,FString& Stage,int32& JobStage) const
{
    if(const auto* P=ObservationProduct(true);P!=this)return P->DoorCloseupTarget(PreferredIndex,Index,Door,Hinge,VehicleRotation,Stage,JobStage);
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
    if(const auto* P=ObservationProduct(true);P!=this)return P->DoorProgressSummary(PreferredIndex);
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
    if(const auto* P=ObservationProduct(true);P!=this)return P->DoorInspectionFrame(Index,View);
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
    const FTransform CarFrame=Part->Vision.Chassis.Valid()?Part->Vision.Chassis.OnMovingFixture(MeasuredCarriage):MeasuredVehicle;
    const FTransform Closed=Job->TargetInVehicle*CarFrame;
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
    if(const auto* P=ObservationProduct(true);P!=this)return P->DoorInspectionSummary(Index);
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
    if(const auto* P=ObservationProduct(false);P!=this)return P->WheelLaserSummary();
    FString Text=ObservationProductLabel(false)+TEXT(" · 손목 관측/장착 유지\n");
    for(int32 Step=0;Step<3;++Step)
    {
        FFactoryChaosLaserReading R;bool Active=false;ReadWheelLaser(Step,R,Active);
        Text+=FString::Printf(TEXT("%d단계: %s · %s\n"),Step+1,R.bValid?TEXT("확인"):TEXT("대기"),*R.Source);
    }
    return Text;
}

bool UFactoryChaosSimulation::ReadWheelLaser(int32 Step,FFactoryChaosLaserReading& Reading,bool& Active) const
{
    if(const auto* P=ObservationProduct(false);P!=this)return P->ReadWheelLaser(Step,Reading,Active);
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

const UFactoryChaosSimulation* UFactoryChaosSimulation::ObservationProduct(bool Door) const
{
    if(LineRoot()!=this)return this;
    const UFactoryChaosSimulation* Selected=nullptr;int Best=-1;
    auto Consider=[&](const UFactoryChaosSimulation* P)
    {
        if(!P||!P->Vehicle.IsValid()||P->bShipped)return;
        const bool Relevant=P->LineStage==(Door?ELineStage::Doors:ELineStage::Wheels);
        const int Rank=Relevant&&P->bRunning?100:P->bRunning?20:1;
        if(Rank>Best){Selected=P;Best=Rank;}
    };
    Consider(this);for(const UFactoryChaosSimulation* P:Following)Consider(P);
    return Selected?Selected:this;
}

FString UFactoryChaosSimulation::ObservationProductLabel(bool Door) const
{
    const auto* P=ObservationProduct(Door);
    return FString::Printf(TEXT("%d호차 · %s"),FMath::Max(1,P->LineNumber),*P->ProductId.ToString(EGuidFormats::Digits).Left(8));
}

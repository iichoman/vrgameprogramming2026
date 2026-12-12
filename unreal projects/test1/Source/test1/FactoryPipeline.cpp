#include "FactoryPipeline.h"
#include "FactoryCollisionShape.h"
#include "FactoryPhysicsBody.h"
#include "FactoryRuntime.h"
#include "RobotArm.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "FactoryExperimentSettings.h"
#include "Engine/World.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace
{
FFactoryPipeline::EStock FeedFor(const FString& Id)
{
    using EStock=FFactoryPipeline::EStock;
    if(Id.StartsWith(TEXT("part_wheel_")))return EStock::Wheel;
    if(Id.StartsWith(TEXT("part_door_")))return EStock::Door;
    return FFactoryModuleStation::UsesGlassArm(Id)?EStock::Glass:EStock::Seat;
}
}

void FFactoryPipeline::Capture(UFactoryChaosSimulation& First)
{
    Wheel=First.WheelStation; Cabin=First.CabinDock; Door=First.DoorStation; Axis=First.RailAxis;
    Modules=First.ModuleSequence;
    for(const auto& Job:First.Jobs)Tasks.Add(Job.Task);
    TSet<const USceneComponent*> Roots;
    for(auto B:First.Bodies)if(B.IsValid())Roots.Add(B->Visual.Get());
    double Tail=TNumericLimits<double>::Max(),Nose=-Tail;
    for(auto B:First.Bodies)
    {
        auto* Visual=B->Visual.Get();
        auto& S=Stock.AddDefaulted_GetRef();
        S.Id=B->PartId; S.Shape=B->ShapeInVisual; S.Inlet=B->VisualPose();
        S.Mass=B->MassKg; S.Extent=B->Body->GetUnscaledBoxExtent(); S.CCD=B->Body->BodyInstance.bUseCCD;
        auto* Geometry=B->Body->GetBodySetup();
        if(Geometry && !Geometry->AggGeom.ConvexElems.IsEmpty())S.Geometry.Reset(Geometry);
        if(B==First.Vehicle)S.Kind=EStock::Chassis;
        else if(B==First.Carriage)S.Kind=EStock::Carriage;
        else if(const auto* Part=First.Parts.Find(S.Id))
        {
            S.Kind=Part->bMounted?EStock::Installed:FeedFor(S.Id);
            S.Type=Part->Type; S.Grip=Part->TCPInPart; S.Mount=Part->MountInVehicle;
            S.Hinge=Part->DoorHingeInPart; S.FeedGoal=Part->FeedGoal; S.FeedAxis=Part->FeedAxis;
            S.Radius=Part->WheelRadiusM; S.Width=Part->WheelWidthM; S.Sensor=Part->SensorRobotId;
            S.Settings=Part->Settings; S.Datums=Part->RowDatums; S.DockPlan=Part->DockPlan;
        }
        else S.Kind=EStock::Support;
        if(S.Kind==EStock::Chassis || S.Kind==EStock::Installed || S.Kind==EStock::Carriage || S.Kind==EStock::Support)
        {
            const FBox Box=B->Body->Bounds.GetBox();
            const double Center=(Box.GetCenter()-First.Vehicle->VisualPose().GetLocation()).Dot(Axis);
            const double Extent=Box.GetExtent().Dot(Axis.GetAbs());
            Tail=FMath::Min(Tail,Center-Extent); Nose=FMath::Max(Nose,Center+Extent);
        }
        if(const auto* Module=Cast<AVehicleProcessModule>(Visual->GetOwner()))S.MeshOffset=Module->MeshOffsetCm;
        TArray<USceneComponent*> Tree;Visual->GetChildrenComponents(true,Tree);Tree.Add(Visual);
        for(auto* Candidate:Tree)
        {
            auto* Mesh=Cast<UStaticMeshComponent>(Candidate);
            if(!Mesh || !Mesh->GetStaticMesh() || !Mesh->IsVisible() || Mesh->bHiddenInGame || Mesh->GetOwner()->IsHidden())continue;
            // An attached wheel, seat or door has its own physical/visual owner.
            auto* Ancestor=Candidate;
            while(Ancestor!=Visual && Ancestor && !Roots.Contains(Ancestor))Ancestor=Ancestor->GetAttachParent();
            if(Ancestor!=Visual)continue;
            auto& Surface=S.Surfaces.AddDefaulted_GetRef();
            Surface.Mesh.Reset(Mesh->GetStaticMesh()); Surface.Tags=Mesh->ComponentTags;
            Surface.Local=Mesh->GetComponentTransform().GetRelativeTransform(Visual->GetComponentTransform());
            for(const auto& Material:Mesh->OverrideMaterials)Surface.Materials.Emplace(Material.Get());
        }
    }
    // Project both bumpers and the carrier onto the calibrated rail. Include
    // braking and sampling clearance before reserving a downstream dock.
    RequiredPitch=Nose-Tail+8.;
    UE_LOG(LogTemp,Display,TEXT("P2_LINE_READY stock=%d pitch_cm=%.2f wheel=%s seat=%s glass=%s door=%s"),
        Stock.Num(),RequiredPitch,*Wheel.GetLocation().ToString(),*Cabin.GetLocation().ToString(),
        *First.GlassDock.GetLocation().ToString(),*Door.GetLocation().ToString());
}

AFactoryPhysicsBody* FFactoryPipeline::MakeBody(UFactoryChaosSimulation& P,const FStockBody& S)
{
    FActorSpawnParameters Spawn;Spawn.Owner=P.GetOwner();Spawn.ObjectFlags|=RF_Transient;
    Spawn.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    auto* World=P.GetWorld();
    AVehicleProcessModule* Visual=nullptr;
    if(S.Id==AFactoryFoldingBench::PartId)Visual=P.FoldingBench.Get();
    else if(S.Id==FString(TEXT("module:"))+AFactoryFoldingBench::JigId && P.FoldingBench.IsValid())Visual=P.FoldingBench->Receiver();
    else
    {
        Visual=World->SpawnActor<AVehicleProcessModule>(AVehicleProcessModule::StaticClass(),S.Inlet,Spawn);
        if(!Visual)return nullptr;
        P.ProductVisuals.Add(Visual);
        Visual->ModuleId=FName(*S.Type); Visual->MeshOffsetCm=S.MeshOffset;
        Visual->ReferencePoseInVehicle=S.Mount;Visual->bHasReferencePose=true;
        Visual->VehicleFrame=P.Vehicle.IsValid()?P.Vehicle->Visual->GetOwner():nullptr;
        for(const auto& Surface:S.Surfaces)
        {
            auto* Mesh=NewObject<UStaticMeshComponent>(Visual,NAME_None,RF_Transient);
            Visual->AddInstanceComponent(Mesh);Mesh->SetupAttachment(Visual->GetRootComponent());
            Mesh->SetMobility(EComponentMobility::Movable);Mesh->SetStaticMesh(Surface.Mesh.Get());
            Mesh->SetRelativeTransform(Surface.Local);Mesh->ComponentTags=Surface.Tags;
            Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            for(int32 I=0;I<Surface.Materials.Num();++I)Mesh->SetMaterial(I,Surface.Materials[I].Get());
            Mesh->RegisterComponent();
        }
    }
    if(!Visual)return nullptr;
    Visual->SetActorTickEnabled(false);
    Visual->DetachFromActor(FDetachmentTransformRules::KeepWorldTransform);
    Visual->SetActorTransform(S.Inlet);Visual->SetActorHiddenInGame(false);
    auto* Body=World->SpawnActor<AFactoryPhysicsBody>(Spawn);
    if(!Body)return nullptr;
    P.Bodies.Add(Body);
    Body->PartId=S.Id;Body->Visual=Visual->GetRootComponent();Body->ShapeInVisual=S.Shape;
    Body->ConfigureBox(S.Shape*S.Inlet,S.Extent,S.Mass,false);
    ApplyFactoryContactMaterial(*Body,P.ContactFriction,P.ContactRestitution);
    // Select the per-vehicle filter while the shape is still a single box.
    // Avoid a second filter rebuild over the entire cooked hull collection.
    if(P.bUsesMountedChannel && (S.Kind==EStock::Chassis || S.Kind==EStock::Installed))
    {
        Body->Body->SetCollisionObjectType(P.MountedChannel);
        Body->Body->SetCollisionResponseToChannel(P.MountedChannel,ECR_Ignore);
    }
    if(Body->Body->BodyInstance.bUseCCD!=S.CCD)Body->Body->SetUseCCD(S.CCD);
    if(S.Geometry.IsValid())CastChecked<UFactoryCollisionShape>(Body->Body)->UseCookedProductShape(S.Geometry.Get());
    Body->Body->SetMassOverrideInKg(NAME_None,S.Mass,true);
    Body->EnableDynamics(true);P.TotalMassKg+=S.Mass;
    if(P.Vehicle.IsValid())Body->PrimaryActorTick.AddPrerequisite(P.Vehicle.Get(),P.Vehicle->PrimaryActorTick);
    return Body;
}

bool FFactoryPipeline::MakePart(UFactoryChaosSimulation& P,const FStockBody& S)
{
    auto* Body=MakeBody(P,S);
    if(!Body)return false;
    auto& Part=P.Parts.Add(S.Id);
    Part.Id=S.Id;Part.Type=S.Type;Part.Rigid=Body;Part.MountInVehicle=S.Mount;Part.TCPInPart=S.Grip;Part.NominalGrip=S.Grip;
    Part.DoorHingeInPart=S.Hinge;Part.WheelRadiusM=S.Radius;Part.WheelWidthM=S.Width;
    Part.SensorRobotId=S.Sensor;Part.Settings=S.Settings;Part.RowDatums=S.Datums;
    Part.DockPlan=S.DockPlan;
    if(Part.DockPlan)P.OpticalQueue.Add(Body);
    if(S.Id==AFactoryFoldingBench::PartId)Part.FoldingSeat=P.FoldingBench;
    if(S.Kind==EStock::Installed)
    {
        P.RegisterInstalledBody(Body);
        Part.Mount=AFactoryPhysicsBody::Connect(P.GetOwner(),Body->Body,P.Vehicle->Body,Body->GetActorTransform(),100000,50000);
        Part.bMounted=IsValid(Part.Mount);
        if(S.Id==FString(TEXT("module:"))+AFactoryFoldingBench::JigId && P.FoldingBench.IsValid())
            P.FoldingBench->BindJig(Body,Part.Mount);
        return Part.bMounted;
    }
    Part.FeedAxis=S.FeedAxis;Part.FeedGoal=S.FeedGoal;
    Part.SupplyDatum=S.Inlet;
    Part.RecoveryNominalTCP=Part.TCPInPart;
    Part.SupplyDatum.AddToTranslation(Part.FeedGoal-(S.Shape*S.Inlet).GetLocation());
    return P.ConnectFeedRail(Part);
}

bool FFactoryPipeline::Supply(UFactoryChaosSimulation& P,EStock Kind)
{
    for(const auto& S:Stock)if(S.Kind==Kind && !P.Parts.Contains(S.Id) && !MakePart(P,S))return false;
    P.BodyCount=P.Bodies.Num()+P.Robots.Num()*6;
    return true;
}

bool FFactoryPipeline::Admit(UFactoryChaosSimulation& P)
{
    const double Start=FPlatformTime::Seconds();
    auto* Root=P.LineRoot();
    P.ProductId=FGuid::NewGuid();P.LineNumber=NextNumber++;P.AdmittedAt=P.Runtime()->SupplyClock;
    P.WheelStation=Wheel;P.CabinDock=Cabin;P.GlassDock=Root->GlassDock;P.DoorStation=Door;P.RailAxis=Axis;
    P.Robots=Root->Robots;P.ModuleSequence=Modules;
    for(const ECollisionChannel Channel:{ECC_GameTraceChannel2,ECC_GameTraceChannel3,ECC_GameTraceChannel4})
    {
        auto Uses=[&](const UFactoryChaosSimulation* Other)
        {return Other && Other!=&P && Other->bUsesMountedChannel && Other->MountedChannel==Channel;};
        if(Uses(Root)||Root->Following.ContainsByPredicate([&](const auto& Other){return Uses(Other.Get());}))continue;
        P.bUsesMountedChannel=true;P.MountedChannel=Channel;break;
    }
    // The new vehicle has its own mounted-to-mounted filter. It blocks every
    // other vehicle, loose part and robot on the line.
    for(auto Kind:{EStock::Chassis,EStock::Carriage,EStock::Support})
        for(const auto& S:Stock)if(S.Kind==Kind)
        {
            auto* Body=MakeBody(P,S);if(!Body)return false;
            P.RegisterInstalledBody(Body);
            if(Kind==EStock::Chassis)P.Vehicle=Body;
            else if(Kind==EStock::Carriage)
            {
                P.Carriage=Body;
                auto* Rail=AFactoryPhysicsBody::Connect(P.GetOwner(),Body->Body,nullptr,FTransform(FRotationMatrix::MakeFromX(Axis).ToQuat(),Body->GetActorLocation()));
                if(!Rail)return false;
                Rail->SetLinearXLimit(LCM_Free,0);P.Connections.Add(Rail);
                P.ChassisClamp=AFactoryPhysicsBody::Connect(P.GetOwner(),P.Vehicle->Body,Body->Body,P.Vehicle->GetActorTransform(),100000,100000);
                P.Connections.Add(P.ChassisClamp.Get());
            }
            else P.Connections.Add(AFactoryPhysicsBody::Connect(P.GetOwner(),Body->Body,P.Carriage->Body,Body->GetActorTransform(),100000,50000));
        }
    if(!P.Vehicle.IsValid()||!P.Carriage.IsValid()||P.Connections.Contains(nullptr))return false;
    const auto* Bench=Stock.FindByPredicate([](const auto& S){return S.Id==AFactoryFoldingBench::PartId;});
    if(!Bench)return false;
    P.FoldingBench=AFactoryFoldingBench::BuildAt(P.Vehicle->Visual->GetOwner(),Bench->Mount,P.Failure);
    if(!P.FoldingBench.IsValid())return false;
    P.FoldingBench->SetActorHiddenInGame(true);
    if(!Supply(P,EStock::Installed)||!Supply(P,EStock::Wheel))return false;
    for(const auto& T:Tasks)
    {
        const auto* Original=Root->Jobs.FindByPredicate([&](const auto& J){return J.Task.Id==T.Id;});
        if(!Original||!Original->Robot.IsValid())return false;
        auto& J=P.Jobs.AddDefaulted_GetRef();J.Task=T;J.TargetInVehicle=Original->TargetInVehicle;
        J.DoorHingeInTarget=Original->DoorHingeInTarget;J.Robot=Original->Robot;
    }
    P.OpticalQueue.Insert(P.Vehicle,0);
    P.CarriageTarget=P.Carriage->Body->GetComponentLocation()+Wheel.GetLocation()-P.Vehicle->VisualPose().GetLocation();
    P.ActualVacuumPressurePa=P.VacuumPressurePa;P.bRunning=true;P.PreparationWallSeconds=FPlatformTime::Seconds()-Start;
    UE_LOG(LogTemp,Display,TEXT("P2_LINE_INFEED number=%d product=%s line_s=%.3f"),P.LineNumber,*P.ProductId.ToString(EGuidFormats::Digits),P.AdmittedAt);
    return true;
}

bool FFactoryPipeline::ClearToDock(const UFactoryChaosSimulation& Root,int32 Sequence,const FVector& Destination) const
{
    auto Clear=[&](const UFactoryChaosSimulation& Other)
    {
        if(Other.LineNumber>=Sequence || Other.bShipped)return true;
        if(Destination.Equals(Wheel.GetLocation(),.2) && Other.Jobs.ContainsByPredicate([](const auto& J)
            {return J.Task.PartType==TEXT("wheel") && !J.bComplete;}))return false;
        return Other.Vehicle.IsValid() && Other.LastSample>=0. && Other.Clock-Other.LastSample<=Other.MaxSampleAge &&
            (Other.MeasuredVehicle.GetLocation()-Destination).Dot(Axis)>=RequiredPitch;
    };
    if(!Clear(Root))return false;
    for(const UFactoryChaosSimulation* Other:Root.Following)if(!Clear(*Other))return false;
    return true;
}

void UFactoryChaosSimulation::BeginLineIfEnabled()
{
    if(Runtime()->bDoorOnlyPreview || !Runtime()->bAssembleRearSeatAsRow || !SingleWheelCase.IsEmpty())return;
    for(const TCHAR* Test:{TEXT("FactoryModuleStationTest"),TEXT("FactoryDoorStationTest"),TEXT("FactoryChaosTest"),
        TEXT("FactoryChaosWheelsOnly"),TEXT("FactoryNoGripTest"),TEXT("FactoryChaosRecoveryTest"),TEXT("FactoryChaosBreakGripTest")})
        if(FParse::Param(FCommandLine::Get(),Test))return;
    Pipeline=MakeShared<FFactoryPipeline>();Pipeline->Capture(*this);
    const auto* R=Runtime();
    const bool Pace=R->Layout.P2PitchCm<=0. && FParse::Param(FCommandLine::Get(),TEXT("FactoryP2Performance")) &&
        !FParse::Param(FCommandLine::Get(),TEXT("FactoryImmediateSupply"));
    Pipeline->bPaceBatch=Pace && R->SupplyMode==AFactoryRuntime::ESupplyMode::Manual && R->PendingVehicles==2;
    Pipeline->bPaceContinuous=Pace && R->SupplyMode==AFactoryRuntime::ESupplyMode::WhenWheelFree;
    if(Pipeline->bPaceBatch || Pipeline->bPaceContinuous)
        UE_LOG(LogTemp,Display,TEXT("P2_PACED_INFEED release=glass_dock order=%d"),R->PendingVehicles);
    LineNumber=Runtime()->ExitedVehicles+1;Pipeline->NextNumber=LineNumber+1;AdmittedAt=Runtime()->SupplyClock;
    UE_LOG(LogTemp,Display,TEXT("P2_LINE_INFEED number=%d product=%s line_s=%.3f"),LineNumber,*ProductId.ToString(EGuidFormats::Digits),AdmittedAt);
}

bool UFactoryChaosSimulation::TryAdmitQueuedVehicle()
{
    if(!Pipeline || !HasActiveLine() || !Pipeline->ClearToDock(*this,Pipeline->NextNumber,WheelStation.GetLocation()))return false;
    const auto* R=Runtime();
    const bool Batch=Pipeline->bPaceBatch && R->SupplyMode==AFactoryRuntime::ESupplyMode::Manual && R->PendingVehicles==1;
    const bool Continuous=Pipeline->bPaceContinuous && R->SupplyMode==AFactoryRuntime::ESupplyMode::WhenWheelFree && R->PendingVehicles==0;
    if(Batch || Continuous)
    {
        // Pull from the real predecessor, never a timer. The glass operations
        // leave the wheel pair time to finish before the next cabin handoff.
        // An absent glazing station or a different line program must not stall.
        const auto* Previous=Following.IsEmpty()?this:Following.Last().Get();
        if(Previous && Previous->bRunning && Previous->ModuleSequence.IsValidIndex(Previous->ModuleIndex))
        {
            const int32 Glass=Previous->ModuleSequence.IndexOfByKey(TEXT("module:Windshield"));
            const int32 Rear=Previous->ModuleSequence.IndexOfByKey(TEXT("module:RearGlass"));
            if(Glass>0 && Rear>Glass && Previous->ModuleIndex<Glass &&
                (Previous->LineStage==ELineStage::DockCabin || Previous->LineStage==ELineStage::Cabin))return false;
        }
    }
    Pipeline->bPaceBatch=false;
    auto* Other=NewObject<UFactoryChaosSimulation>(GetOwner(),NAME_None,RF_Transient);
    GetOwner()->AddInstanceComponent(Other);Other->LineOwner=this;
    Other->PrimaryComponentTick.bStartWithTickEnabled=false;Other->RegisterComponent();Other->SetComponentTickEnabled(false);
    Other->ChassisMassKg=ChassisMassKg;Other->CarriageMassKg=CarriageMassKg;
    Other->MotorForceLimitN=MotorForceLimitN;Other->CruiseSpeedMps=CruiseSpeedMps;Other->MechanicalGripCapacityN=MechanicalGripCapacityN;
    Other->VacuumPressurePa=VacuumPressurePa;Other->VacuumLeakPerSecond=VacuumLeakPerSecond;
    Other->ContactFriction=ContactFriction;Other->ContactRestitution=ContactRestitution;
    Other->RecoverySafetyRadiusCm=RecoverySafetyRadiusCm;
    Other->bPublishMeasurements=bPublishMeasurements;Other->SamplePeriod=SamplePeriod;Other->MaxSampleAge=MaxSampleAge;
    Other->SensorDemoMode=SensorDemoMode;Other->SensorDemoStarted=SensorDemoMode?0.:-1.;
    Other->bEnableFrontLeftLaser=bEnableFrontLeftLaser;
    Following.Add(Other);
    if(!Pipeline->Admit(*Other))
    {
        Fault(TEXT("다음 차량 반입 구성 실패 · ")+Other->Failure);
        return false;
    }
    return true;
}

bool UFactoryChaosSimulation::HasActiveLine() const
{
    return bRunning || Following.ContainsByPredicate([](const auto& Other){return Other && Other->bRunning;});
}

FString UFactoryChaosSimulation::LineWorkText() const
{
    FString Lines;
    auto Add=[&](const UFactoryChaosSimulation& P)
    {
        if(P.LineNumber<=0||P.bShipped)return;
        const FString Stage=P.WaitingDock.IsSet()?TEXT("앞차 출발 대기"):P.ActiveProcessName();
        if(!Lines.IsEmpty())Lines+=TEXT("\n");
        Lines+=FString::Printf(TEXT("%d호차 · %s · %d/%d"),P.LineNumber,*Stage,P.CompletedTasks,P.OperationCount());
    };
    Add(*this);for(const UFactoryChaosSimulation* P:Following)Add(*P);
    if(Pipeline && (Pipeline->bPaceBatch || Pipeline->bPaceContinuous) && HasActiveLine())
    {
        const auto* Previous=Following.IsEmpty()?this:Following.Last().Get();
        if(Previous && Previous->bRunning && Previous->ModuleSequence.IsValidIndex(Previous->ModuleIndex) &&
            Previous->ModuleSequence.IndexOfByKey(TEXT("module:Windshield"))>Previous->ModuleIndex &&
            (Previous->LineStage==ELineStage::Cabin || Previous->LineStage==ELineStage::DockCabin))
            Lines+=TEXT("\n다음 차체 · 앞차 시트 공정 완료 후 투입");
    }
    return Lines;
}

void FFactoryPipeline::Outfeed(UFactoryChaosSimulation& P)
{
    P.bShipped=true;
    // Retain a full line of receipts, including the separate glazing bay.
    if(Shipments.Num()>=4)Shipments.RemoveAt(0);
    auto& Record=Shipments.AddDefaulted_GetRef();Record.Id=P.ProductId;Record.Entry=P.AdmittedAt;Record.Exit=P.Runtime()->SupplyClock;
    UE_LOG(LogTemp,Display,TEXT("P2_LINE_OUTFEED number=%d product=%s line_s=%.3f tasks=%d"),P.LineNumber,*P.ProductId.ToString(EGuidFormats::Digits),Record.Exit,P.CompletedTasks);
}

void UFactoryChaosSimulation::RetireProduct()
{
    // The last qualified car remains visible at the exit until more stock is
    // on the line. Only a confirmed physical outfeed reaches this boundary.
    if(!bShipped||!Vehicle.IsValid())return;
    const FString Prefix=SensorPrefix();
    for(auto It=Runtime()->Inspection().Sensors.CreateIterator();It;++It)
        if(It.Key().StartsWith(Prefix))It.RemoveCurrent();
    TSet<TWeakObjectPtr<UPrimitiveComponent>> ShippedPrimitives;
    if(!LineOwner.IsValid())
    {
        for(const auto& Pair:ResetVisuals)if(auto* Root=Pair.Key.Get())
        {
            TArray<USceneComponent*> Tree;Root->GetChildrenComponents(true,Tree);Tree.Add(Root);
            for(auto* C:Tree)if(auto* Primitive=Cast<UPrimitiveComponent>(C))
            {
                ShippedPrimitives.Add(Primitive);
                if(auto* Mesh=Cast<UStaticMeshComponent>(Primitive);Mesh && Mesh->IsVisible())
                {ShippedMeshes.Add(Mesh);Mesh->SetVisibility(false);}
            }
        }
    }
    ReleaseProductBodies();
    // Destroying a physics follower restores its original editor mesh profile.
    // Removed stock must no longer obstruct the exit. Restore those profiles
    // only on an explicit reset after restoring the original inlet poses.
    for(auto Primitive:ShippedPrimitives)if(Primitive.IsValid() && Primitive->GetCollisionEnabled()!=ECollisionEnabled::NoCollision)
    {
        ShippedCollision.Add(Primitive,Primitive->GetCollisionEnabled());
        Primitive->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    }
}

void FFactoryPipeline::Observe(UFactoryChaosSimulation& Root,double Dt)
{
    TArray<UFactoryChaosSimulation*,TInlineAllocator<4>> Active;
    if(Root.bRunning)Active.Add(&Root);
    for(UFactoryChaosSimulation* P:Root.Following)if(P->bRunning)Active.Add(P);
    PeakInLine=FMath::Max(PeakInLine,Active.Num());
    int32 Loaded=0;
    for(int32 I=0;I<Active.Num();++I)
    {
        const auto* P=Active[I];
        for(const auto& Part:P->Parts)if(IsValid(Part.Value.Grip) && Part.Value.GripObservedAt>=0.)
        {++Loaded;break;}
        if(I==0 || P->LastSample<0. || Active[I-1]->LastSample<0.)continue;
        const double Pitch=(Active[I-1]->MeasuredVehicle.GetLocation()-P->MeasuredVehicle.GetLocation()).Dot(Axis);
        MinPitch=FMath::Min(MinPitch,Pitch);
        if(Pitch<RequiredPitch-2.)
        {Root.Fault(FString::Printf(TEXT("차체 간격 미달 · 실측 %.1f cm / 예약 %.1f cm"),Pitch,RequiredPitch));return;}
    }
    if(Loaded>=2)WorkOverlap+=Dt;
    if(!Active.IsEmpty())
    {
        Root.RetireProduct();
        for(int32 I=Root.Following.Num()-1;I>=0;--I)
        {
            auto* Other=Root.Following[I].Get();
            if(!Other->bShipped)continue;
            Other->RetireProduct();Root.Following.RemoveAt(I);Other->DestroyComponent();
        }
    }
}

#include "FactoryRuntime.h"
#include "FactoryP2Line.h"
#include "RobotArm.h"
#include "FactoryWristCamera.h"
#include "CamryAssembly.h"
#include "VehicleProcessTest.h"
#include "FactoryPhysicsBody.h"
#include "FactoryCabinArm.h"
#include "GameFramework/WorldSettings.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "FactoryChaosSimulation.h"
#include "Misc/App.h"
#include "AutonomousAssemblyLine.h"
#include "FactoryEquipment.h"
#include "FactoryAssemblyEquipment.h"
#include "WheelAssemblyCell.h"
#include "DoorAssemblyCell.h"
#include "FactoryEquipmentRegistry.h"
#include "FactoryViewport.h"
#include "FactoryProcessRunner.h"
#include "FactoryMotionController.h"
#include "Components/SceneComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Components/StaticMeshComponent.h"
#include "Components/InputComponent.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Engine/GameViewportClient.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Kismet/GameplayStatics.h"
#include "Blueprint/WidgetLayoutLibrary.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "HAL/FileManager.h"
#include "Widgets/SWidget.h"
#include "DrawDebugHelpers.h"

namespace
{
bool Active(EFactoryRunState S) { return S>=EFactoryRunState::Approach && S<=EFactoryRunState::Verify; }
bool Finite(double V) { return FMath::IsFinite(V); }
constexpr double FixedStep=1.0/120.0;
const FVector VehicleOriginOffset(240,0,25);
FLinearColor ShellColor(.34,.40,.47);
void Color(UStaticMeshComponent* C,FLinearColor Value)
{
    auto* Base=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/DigitalTwin/Factory/Runtime/M_FactoryTint"));
    if(!Base)return;
    auto* M=UMaterialInstanceDynamic::Create(Base,C);M->SetVectorParameterValue(TEXT("Tint"),Value);C->SetMaterial(0,M);
}
}

AFactoryRuntime::AFactoryRuntime()
{
    PrimaryActorTick.bCanEverTick=true;
    PrimaryActorTick.TickGroup=TG_PrePhysics;
    ChaosSimulation=CreateDefaultSubobject<UFactoryChaosSimulation>(TEXT("ChaosSimulation"));
    AssemblyProcess=CreateDefaultSubobject<UFactoryAssemblyProcessRunner>(TEXT("AssemblyProcess"));
    WheelProcess=CreateDefaultSubobject<UFactoryWheelProcessRunner>(TEXT("WheelProcess"));
    RootComponent=CreateDefaultSubobject<USceneComponent>(TEXT("FactoryOrigin"));
    RootComponent->SetMobility(EComponentMobility::Movable);
}

UStaticMeshComponent* AFactoryRuntime::MakeMesh(USceneComponent* Parent,UStaticMesh* Mesh,FTransform Transform,bool Visible)
{
    auto* C=NewObject<UStaticMeshComponent>(this,NAME_None,RF_Transactional);
    AddInstanceComponent(C);C->SetupAttachment(Parent);C->SetMobility(EComponentMobility::Movable);
    C->SetStaticMesh(Mesh);C->SetRelativeTransform(Transform);C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    C->SetCastShadow(false);C->SetVisibleInRayTracing(false);C->SetAffectDistanceFieldLighting(false);
    C->SetVisibility(Visible);C->SetHiddenInGame(!Visible);C->RegisterComponent();GeneratedComponents.Add(C);
    return C;
}
void AFactoryRuntime::ClearGenerated()
{
    if(ChaosSimulation)ChaosSimulation->Clear();
    if(InspectionState)InspectionState->RestoreOverlays();
    RightSeatArm=SeatArm=GlassArm=nullptr;
    TArray<AFactoryEquipment*> Old;
    for(TActorIterator<AFactoryEquipment> It(GetWorld());It;++It)if(It->GetOwner()==this||(AssemblyRuntimeId.IsValid()&&It->ActorHasTag(AssemblyRuntimeTag())))Old.Add(*It);
    for(auto* A:Old)A->Destroy();
    // Recover arms whose old adapter/reference was lost during reinstancing.
    if(AssemblyRuntimeId.IsValid())
    {
        TArray<ARobotArm*> Orphans;
        for(TActorIterator<ARobotArm> It(GetWorld());It;++It)if(It->ActorHasTag(AssemblyRuntimeTag()))Orphans.Add(*It);
        for(auto* A:Orphans)A->Destroy();
    }
    Equipment.Empty();
    for(int32 I=GeneratedComponents.Num()-1;I>=0;--I)
        if(IsValid(GeneratedComponents[I])){RemoveInstanceComponent(GeneratedComponents[I]);GeneratedComponents[I]->DestroyComponent();}
    GeneratedComponents.Empty();VehicleRoot=WheelRoot=nullptr;
}
void AFactoryRuntime::BuildShell()
{
    HallRoot=NewObject<USceneComponent>(this);AddInstanceComponent(HallRoot);HallRoot->SetupAttachment(RootComponent);HallRoot->SetMobility(EComponentMobility::Movable);HallRoot->RegisterComponent();GeneratedComponents.Add(HallRoot);
    auto* Cube=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube"));
    auto Box=[&](FVector P,FVector S,FLinearColor Tint,bool Solid=false){
        auto* C=MakeMesh(HallRoot,Cube,FTransform(FQuat::Identity,P+FVector(Layout.HallOrigin,0),S/100.));Color(C,Tint);
        if(Solid){C->SetCollisionProfileName(TEXT("BlockAll"));C->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);}return C;};
    Box(FVector(Layout.LengthCm/2,0,-15),FVector(Layout.LengthCm,Layout.WidthCm,30),FLinearColor(.18,.21,.25),true);
    for(double Sign:{-1.,1.})
    {
        Box(FVector(Layout.LengthCm/2,Sign*Layout.WidthCm/2,60),FVector(Layout.LengthCm,24,120),ShellColor,true);
        for(double X=0;X<=Layout.LengthCm;X+=1200)
            Box(FVector(X,Sign*(Layout.WidthCm/2-15),350),FVector(30,30,700),ShellColor,true);
        double EndLength=(Layout.WidthCm-800)*.5;
        for(double X:{0.,Layout.LengthCm})Box(FVector(X,Sign*(400+EndLength/2),60),FVector(24,EndLength,120),ShellColor,true);
    }
}
void AFactoryRuntime::ApplyPlaybackRate(int32 Rate)
{
    auto* Settings=GetWorld()->GetWorldSettings();
    PlaybackRate=Rate;
    Settings->SetTimeDilation(OriginalDilation*Rate);
    Settings->MaxUndilatedFrameTime=OriginalMaxFrameTime;
    if(bAssembleRearSeatAsRow || Rate>1)
    {
        // The controller and the physics scene must advance the same duration;
        // expensive frames slow playback rather than skipping solver time.
        const auto* Physics=UPhysicsSettings::Get();
        const double Budget=FMath::Min<double>(Physics->MaxPhysicsDeltaTime,Physics->MaxSubsteps*Physics->MaxSubstepDeltaTime);
        Settings->MaxUndilatedFrameTime=FMath::Min<double>(OriginalMaxFrameTime,Budget/Settings->GetEffectiveTimeDilation());
    }
    bNeedsPanel=true;
}
void AFactoryRuntime::CyclePlaybackRate()
{
    ApplyPlaybackRate(PlaybackRate==1?2:PlaybackRate==2?4:1);
}
void AFactoryRuntime::BuildTransportTrack()
{
    auto* L=TestAssemblyLine.Get();auto* Cell=L?L->WheelCell.Get():nullptr;
    if(!bAssembleRearSeatAsRow||!Cell||!Cell->Assembly||!Cell->TransportCarriage)return;
    auto* Car=Cell->Assembly.Get();auto* Carrier=Cell->TransportCarriage.Get();
    const FVector Axis=L->DoorStationOffsetCm.GetSafeNormal();
    if(Axis.IsNearlyZero())return;
    const FQuat Q=FRotationMatrix::MakeFromXZ(Axis,FVector::UpVector).ToQuat();
    FBox Hull(ForceInit);
    for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)
        if(It->VehicleFrame==Car && It->ModuleId.ToString().StartsWith(TEXT("Body_")))
            Hull+=AFactoryPhysicsBody::VisibleBounds(It->GetRootComponent()).TransformBy(It->GetActorTransform().ToMatrixWithScale()*Car->GetActorTransform().ToInverseMatrixWithScale());
    if(!Hull.IsValid)return;
    const FVector Extent=Hull.GetExtent(),Centre=Hull.GetCenter();
    const FVector DeckSize(1.30*Extent.X,.90*Extent.Y,10.);
    const FTransform Deck(Q,Car->GetActorTransform().TransformPosition(FVector(Centre.X,Centre.Y,Hull.Min.Z-10.)));
    auto* Cube=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube"));
    for(AActor* Host:{static_cast<AActor*>(this),static_cast<AActor*>(Carrier)})
    {
        TInlineComponentArray<UStaticMeshComponent*> Meshes(Host);
        for(auto* Mesh:Meshes)if(Mesh->ComponentHasTag(TEXT("FactorySkidTrack"))){GeneratedComponents.Remove(Mesh);Mesh->DestroyComponent();}
    }
    auto* Original=Cast<UStaticMeshComponent>(Carrier->GetRootComponent());
    if(Original){Original->SetVisibility(false,false);Original->SetHiddenInGame(true,false);}
    auto Add=[&](AActor* Host,FVector P,FVector Size,FLinearColor Tint)
    {
        auto* C=NewObject<UStaticMeshComponent>(Host,NAME_None,RF_Transactional);
        Host->AddInstanceComponent(C);C->SetMobility(EComponentMobility::Movable);C->SetupAttachment(Host->GetRootComponent());
        C->SetStaticMesh(Cube);C->SetCollisionEnabled(ECollisionEnabled::NoCollision);C->SetCastShadow(false);
        C->SetWorldTransform(FTransform(Q,P,Size/100.));C->ComponentTags.Add(TEXT("FactorySkidTrack"));
        if(Host==this)
        {
            C->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
            C->SetCollisionResponseToAllChannels(ECR_Ignore);
            C->SetCollisionResponseToChannel(FactoryOptics::TraceChannel,ECR_Block);
        }
        else C->ComponentTags.Add(TEXT("MotionIgnore"));
        C->RegisterComponent();Color(C,Tint);GeneratedComponents.Add(C);
        return C;
    };
    Add(Carrier,Deck.GetLocation(),DeckSize,FLinearColor(.34,.38,.40))->ComponentTags.Add(TEXT("VehiclePallet"));
    const FVector Relative=Deck.GetLocation()-Car->GetActorLocation();
    if(Layout.P2PitchCm>0.)
    {
        const FVector Wheel=L->WheelStationPose().GetLocation()+Relative;
        const FVector Entry=Wheel+L->WheelStationPose().TransformVectorNoScale(Cell->TransportStartOffsetCm);
        const FVector Exit=Wheel+L->DoorStationOffsetCm+Axis*FactoryP2Line::ExitTravelCm;
        if(FactoryP2Line::FitTraverse(*Carrier,Deck,DeckSize,Entry,Exit))
        {
            // Low outer guards and two end caps replace the second rail set.
            // The original guide shoes, belts, slide and drive remain visible.
            const FVector Mid=(Entry+Exit)*.5;
            const double HalfSpan=FVector::Distance(Entry,Exit)*.5+DeckSize.X*.5+98.;
            const FVector Foot(Mid.X,Mid.Y,2.);
            const FLinearColor Channel(.19f,.25f,.28f),End(.80f,.45f,.09f);
            for(double S:{-1.,1.})
            {
                Add(this,Foot+Q.GetAxisY()*(S*36.5),FVector(2*HalfSpan,3.5,4.),Channel);
                Add(this,Foot+Axis*(S*HalfSpan),FVector(3.,76.5,4.),End);
            }
            return;
        }
    }
    FVector From=Deck.GetLocation()-Axis*(Extent.X*.75);
    FVector To=L->WheelStationPose().GetLocation()+L->DoorStationOffsetCm+Axis*(300.+Extent.X*.75)+Relative;
    To.Z=From.Z;From.Z-=9.;To.Z-=9.;
    const double Length=FVector::Distance(From,To),Gauge=DeckSize.Y*.70;
    for(double Sign:{-1.,1.})
        Add(this,(From+To)*.5+Q.GetAxisY()*Sign*Gauge*.5,FVector(Length,6.,8.),FLinearColor(.17,.22,.25));
    const int32 Ties=FMath::Max(1,FMath::CeilToInt(Length/65.));
    for(int32 I=0;I<=Ties;++I)
        Add(this,FMath::Lerp(From,To,double(I)/Ties)-FVector::UpVector*5.,FVector(10.,Gauge+20.,3.),FLinearColor(.30,.34,.37));
}
bool AFactoryRuntime::RefreshAssemblyHardware()
{
    FString Error;
    if(!FFactoryLayout::FromJson(InitialLayoutJson,Layout,Error))return false;
    EnsureRegistry();
    if(!InitializeAssemblyCatalog())return false;
    for(const auto& Item:Layout.Items)
    {
        if(!AFactoryCabinArm::IsHandler(Item.TypeId))continue;
        AFactoryCabinArm* Arm=nullptr;
        for(TActorIterator<AFactoryCabinArm> It(GetWorld());It;++It)
            if(It->GetOwner()==this && It->ItemId==Item.Id){Arm=*It;break;}
        if(!Arm)
        {
            FActorSpawnParameters Spawn;Spawn.Owner=this;Spawn.ObjectFlags=RF_Transactional;
            Arm=GetWorld()->SpawnActor<AFactoryCabinArm>(AFactoryCabinArm::StaticClass(),Item.Transform(),Spawn);
        }
        if(!Arm)return false;
        Arm->Modify();Arm->Tags.AddUnique(AssemblyRuntimeTag());Arm->Configure(Item);
#if WITH_EDITOR
        Arm->SetActorLabel(Item.NameKo);
#endif
    }
    if(Layout.P2PitchCm>0.)
    {
        // Editor refresh only. Replace our old hall geometry, never user actors.
        if(IsValid(HallRoot))
        {
            TArray<USceneComponent*> Old;
            HallRoot->GetChildrenComponents(true,Old);Old.Insert(HallRoot.Get(),0);
            for(int32 I=Old.Num()-1;I>=0;--I)
                if(IsValid(Old[I]) && Old[I]->GetOwner()==this && GeneratedComponents.Contains(Old[I]))
                {
                    GeneratedComponents.Remove(Old[I]);RemoveInstanceComponent(Old[I]);Old[I]->DestroyComponent();
                }
        }
        BuildShell();BuildProductionFloor();
    }
    BuildTransportTrack();InitialLayoutJson=Layout.ToJson();return !InitialLayoutJson.IsEmpty();
}
FString AFactoryRuntime::DepthMonitor() const
{
    TArray<FString> Lines;
    for(const auto& Item:Layout.Items)
    {
        const auto* Equip=Equipment.FindRef(Item.Id).Get();const UFactoryWristCamera* Camera=nullptr;
        if(const auto* Cabin=Cast<AFactoryCabinArm>(Equip))Camera=Cabin->WristCamera;
        if(const auto* Cell=Cast<AFactoryAssemblyEquipment>(Equip);Cell && Cell->GetArm())Camera=Cell->GetArm()->WristCamera;
        if(Camera)Lines.Add(Item.DisplayName()+TEXT(" · ")+Camera->ScanSummary());
    }
    return FString::Join(Lines,TEXT("\n"));
}
void AFactoryRuntime::BuildProductionFloor()
{
    // Clear longitudinal logistics aisles, pedestrian crossings and staging
    // bays on both sides of the assembly spine. Paint has no blocking body.
    auto* Cube=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube"));
    auto Paint=[&](double X,double Y,double W,double H,FLinearColor T){
        const FVector P(Layout.HallOrigin+FVector2D(X,Y),.35);
        auto* C=MakeMesh(HallRoot,Cube,FTransform(FQuat::Identity,P,FVector(W,H,.35)/100.));
        C->ComponentTags.Add(TEXT("MotionIgnore"));Color(C,T);
    };
    const double L=Layout.LengthCm,Half=Layout.WidthCm*.5;
    if(Layout.P2PitchCm>0. && TestAssemblyLine)
    {
        // Uncluttered P2. The two logistics lanes are clear of the gantry
        // posts. Each pair of corner marks is centred on an actual stop.
        const double X0=TestAssemblyLine->WheelStationPose().GetLocation().X-Layout.HallOrigin.X;
        const FLinearColor Lane(.095f,.18f,.19f),Edge(.78f,.57f,.16f),Mark(.56f,.66f,.68f);
        for(double S:{-1.,1.})
        {
            const double Y=S*(Half-144.);
            Paint(L*.5,Y,L-80.,155.,Lane);
            Paint(L*.5,Y-S*82.,L-80.,5.,Edge);
            for(int32 Bay=0;Bay<=FactoryP2Line::Door;++Bay)
            {
                const double X=X0+Layout.P2PitchCm*Bay;
                for(double E:{-1.,1.})
                {
                    Paint(X+E*261.,S*139.,5.,64.,Mark);
                    Paint(X+E*227.,S*168.5,63.,5.,Mark);
                }
                Paint(X,S*154.,54.,7.,Edge);
            }
        }
        return;
    }
    auto Fixture=[&](FVector P,FVector Size,FLinearColor Finish){
        P+=FVector(Layout.HallOrigin,0);
        auto* C=MakeMesh(HallRoot,Cube,FTransform(FQuat::Identity,P,Size/100.));
        Color(C,Finish);
        C->SetCollisionProfileName(TEXT("BlockAll"));
        C->SetGenerateOverlapEvents(false);
        C->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    };
    const FLinearColor Steel(.15f,.22f,.26f),Beam(.83f,.37f,.08f);
    for(double Side:{-1.,1.})
    {
        const double Y=Side*(Half-140.);
        Paint(L*.5,Y,L-50.,180.,FLinearColor(.10,.25,.24));
        for(double Edge:{-1.,1.})Paint(L*.5,Y+Edge*90,L-50.,6.,FLinearColor(.92,.70,.13));
        for(double X=240.;X<L-240.;X+=600.)
        {
            for(int I=0;I<5;++I)Paint(X+I*22,Y,11,170,FLinearColor(.7,.76,.73));
            Paint(X,Side*(Half-385),6,260,FLinearColor(.55,.60,.61));
            Paint(X+110,Side*(Half-515),220,6,FLinearColor(.55,.60,.61));
            // Replenishment racks occupy the marked bays; keep a forklift
            // approach at each crossing. On narrow custom floors omit them.
            if(Half>=1250. && X+330.<L-100.)
            {
                const double BayX=X+165.,BayY=Side*(Half-375.);
                for(double Dx:{-95.,95.})for(double Dy:{-37.,37.})
                    Fixture(FVector(BayX+Dx,BayY+Dy,84),FVector(6,6,168),Steel);
                for(double Z:{18.,92.,162.})
                    Fixture(FVector(BayX,BayY,Z),FVector(200,84,7),Beam);
            }
        }
    }
}
void AFactoryRuntime::BuildVehicle()
{
    auto AddRoot=[&](USceneComponent* Parent){auto* C=NewObject<USceneComponent>(this,NAME_None,RF_Transactional);
        AddInstanceComponent(C);C->SetupAttachment(Parent);C->SetMobility(EComponentMobility::Movable);C->RegisterComponent();GeneratedComponents.Add(C);return C;};
    if(auto* Station=Equipment.FindRef(Layout.StationId).Get())
    {
        VehicleRoot=AddRoot(Station->GetRootComponent());VehicleRoot->SetRelativeLocation(VehicleOriginOffset);
        for(const auto& Part:BodyMeshes)if(Part.Mesh)MakeMesh(VehicleRoot,Part.Mesh,FTransform::Identity,Part.bPreviewVisible);
    }
    WheelRoot=AddRoot(RootComponent);
    for(const auto& Part:WheelMeshes)if(Part.Mesh)
        MakeMesh(WheelRoot,Part.Mesh,FTransform(FQuat::Identity,-WheelPivotCm),Part.bPreviewVisible);
}
void AFactoryRuntime::Rebuild(bool bRefreshPanel)
{
    EnsureRegistry();
    if(bUseAssemblyIntegration&&TestAssemblyLine)
    {if(TestAssemblyLine->WheelCell){TestAssemblyLine->WheelCell->LeftRobot=nullptr;TestAssemblyLine->WheelCell->RightRobot=nullptr;}if(TestAssemblyLine->DoorCell)TestAssemblyLine->DoorCell->Robot=nullptr;}
    ClearGenerated();BuildShell();
    if(bUseAssemblyIntegration && TestAssemblyLine){BuildProductionFloor();BuildTransportTrack();}
    for(const auto& Item:Layout.Items)
    {
        FActorSpawnParameters P;P.Owner=this;P.ObjectFlags|=RF_Transient;
        const auto* D=Registry->Find(Item.EffectiveTypeId());
        if(!D)continue;
        if(!GetWorld()->IsGameWorld() && AFactoryCabinArm::IsHandler(Item.EffectiveTypeId()))
            P.ObjectFlags=RF_Transactional;
        auto* A=GetWorld()->SpawnActor<AFactoryEquipment>(D->ActorClass,Item.Transform(),P);
        if(!A)continue;
        if(AssemblyRuntimeId.IsValid())A->Tags.AddUnique(AssemblyRuntimeTag());
        UStaticMesh* Override=D->VisualMesh;
        for(const auto& V:VisualOverrides)if(V.EquipmentKind.ToString()==FFactoryLayout::KindName(Item.Kind))Override=V.Mesh;
        A->Configure(Item,Override);
        if(auto* Arm=Cast<AFactoryCabinArm>(A))
        {
            if(Item.TypeId==TEXT("glazing_robot"))GlassArm=Arm;
            else if(Item.TypeId==TEXT("seat_robot_right"))RightSeatArm=Arm;
            else SeatArm=Arm;
        }
        A->SetLabelVisible(Item.Kind==EFactoryItemKind::Zone?bZoneLabels:bEquipmentLabels);Equipment.Add(Item.Id,A);
    }
    if(bUseAssemblyIntegration)BindAssemblyRobots();else BuildVehicle();ResetCycle();RefreshHighlights();UpdateCamera();bNeedsPanel|=bRefreshPanel;
}
void AFactoryRuntime::BuildPreview()
{
    Registry=nullptr;
    FString Error;
    if(InitialLayoutJson.IsEmpty())Layout=FFactoryLayout::Default();
    else if(!FFactoryLayout::FromJson(InitialLayoutJson,Layout,Error)){Status=Error;return;}
    if(bUseAssemblyIntegration && !Layout.bCabinCellsInitialized)
    {
        // Only the built-in map template is condensed. Loading saved A/B slots
        // uses InitializeAssemblyCatalog and preserves their dimensions/zones.
        const auto Prototype=FFactoryLayout::LegacyDefault();
        Layout.Items.RemoveAll([&](const FFactoryLayoutItem& I){
            const auto* Default=Prototype.Find(I.Id);
            if(!Default || I.Kind!=EFactoryItemKind::Zone || I.NameKo!=Default->NameKo)return false;
            Layout.ProcessOrder.Remove(I.Id);
            return true;
        });
        Layout.HallOrigin=FVector2D(-1250.,0.);
        Layout.LengthCm=4100.;Layout.WidthCm=3000.;
    }
    EnsureRegistry();if(!Registry->Validate(Layout,Error)){Status=Error;return;}
    if(bUseAssemblyIntegration&&!InitializeAssemblyCatalog())return;
    InitialLayoutJson=Layout.ToJson();Rebuild();
}
bool AFactoryRuntime::VerifySetup() const
{
    FFactoryLayout Check;FString Error;
    return FFactoryLayout::FromJson(InitialLayoutJson,Check,Error) && BodyMeshes.Num()>0 && WheelMeshes.Num()==2
        && WheelMeshes[0].Mesh && WheelMeshes[1].Mesh && !WheelPivotCm.ContainsNaN();
}

void AFactoryRuntime::BeginPlay()
{
    Super::BeginPlay();
    OriginalMaxFrameTime=GetWorld()->GetWorldSettings()->MaxUndilatedFrameTime;
    OriginalDilation=GetWorld()->GetWorldSettings()->TimeDilation;
    if(bAssembleRearSeatAsRow)ApplyPlaybackRate(PlaybackRate);
    if(ChaosSimulation)ChaosSimulation->PrimaryComponentTick.AddPrerequisite(this,PrimaryActorTick);
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosTest"))||FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosCycleTest"))
        ||FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest"))||FParse::Param(FCommandLine::Get(),TEXT("FactoryDoorStationTest")))
    {
        const bool RealtimeStation=FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest")) &&
            FParse::Param(FCommandLine::Get(),TEXT("FactoryRealtimeStation"));
        const bool RealtimeLine=FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosCycleTest")) &&
            FParse::Param(FCommandLine::Get(),TEXT("FactoryRealtimeLine"));
        if(!RealtimeStation && !RealtimeLine)
        {
            double Hz=120;
            FParse::Value(FCommandLine::Get(),TEXT("FactoryChaosHz="),Hz);
            FApp::SetUseFixedTimeStep(true);
            FApp::SetFixedDeltaTime(1./FMath::Clamp(Hz,15.,240.));
        }
        // Keep cooked LODs and the full physics world available for unattended runs.
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryNoView")))
            if(auto* Viewport=GetWorld()->GetGameViewport())Viewport->bDisableWorldRendering=true;
    }
    if(TestAssemblyLine)TestAssemblyLine->SetActorTickEnabled(false);
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryRuntimeAutoTest")))
    { bUseAssemblyIntegration=false; InitialLayoutJson=FFactoryLayout::Default().ToJson(); }
    LoadViewSettings();BuildPreview();
    // Explicit P2 performance launch only. No slot is written, no production
    // is queued and all per-part switches remain editable in the normal UI.
    if(bAssembleRearSeatAsRow && FixedProduction() && FParse::Param(FCommandLine::Get(),TEXT("FactoryP2Performance")))
    {
        SetAutoPathPlanningEnabled(false);
        int32 Count=0;
        for(auto& Item:Layout.Items)
        {
            if(Item.Kind!=EFactoryItemKind::ArticulatedRobot)continue;
            if(AFactoryCabinArm::IsHandler(Item.TypeId))
            {
                const auto Ports=Item.Robot.CabinPorts.IsSet()?Item.Robot.CabinPorts.GetValue():CabinPortsFor(Item.TypeId);
                for(const auto& Id:Ports)Item.Robot.FastParts.Add(Id);
            }
            else for(const auto& Task:Layout.Tasks)if(Task.RobotId==Item.Id)
                Item.Robot.FastParts.Add(Task.PartId.IsEmpty()?TEXT("part_")+Task.Id:Task.PartId);
            Count+=Item.Robot.FastParts.Num();
        }
        ApplyPlaybackRate(4);
        Status=TEXT("고속 실행 · 4배속 · 기본 경로 우선 · 로봇별 설정 변경 가능");
        UE_LOG(LogTemp,Display,TEXT("P2_PERFORMANCE fast_parts=%d rate=%d auto=%d"),Count,PlaybackRate,IsAutoPathPlanningEnabled());
    }
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryProductionFloorTest")))
    {
        const bool Rig=IsValid(SeatArm)&&IsValid(GlassArm)&&SeatArm!=GlassArm &&
            SeatArm->Tracks(SeatArm->Home())&&GlassArm->Tracks(GlassArm->Home());
        FString Reason;
        FFactoryLayout Roundtrip;
        const bool Saved=FFactoryLayout::FromJson(Layout.ToJson(),Roundtrip,Reason)
            && Roundtrip.bCabinCellsInitialized && Roundtrip.Find(TEXT("default_seat_robot"))
            && Roundtrip.Find(TEXT("default_glazing_robot"));
        auto* Settings=GetWorld()->GetWorldSettings();
        CyclePlaybackRate();
        bool Speed=PlaybackRate==2 && FMath::IsNearlyEqual(Settings->TimeDilation,OriginalDilation*2);
        CyclePlaybackRate();
        Speed &= PlaybackRate==4 && FMath::IsNearlyEqual(Settings->TimeDilation,OriginalDilation*4)
            && Settings->MaxUndilatedFrameTime*Settings->GetEffectiveTimeDilation()<=UPhysicsSettings::Get()->MaxPhysicsDeltaTime+.00001;
        CyclePlaybackRate();
        Speed &= PlaybackRate==1 && Settings->MaxUndilatedFrameTime<=OriginalMaxFrameTime &&
            Settings->MaxUndilatedFrameTime*Settings->GetEffectiveTimeDilation()<=UPhysicsSettings::Get()->MaxPhysicsDeltaTime+.00001;
        const bool Ok=Rig&&Saved&&Speed&&ValidateAssemblyBindings(Reason);
        UE_LOG(LogTemp,Display,TEXT("FACTORY_FLOOR_TEST passed=%d robots=%d layout=%d playback=%d detail=%s"),Ok,Rig,Saved,Speed,*Reason);
        FPlatformMisc::RequestExitWithStatus(false,Ok?0:1);
        return;
    }
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryRobotLifecycleTest")))
    {const bool OK=RunRobotLifecycleChecks();FPlatformMisc::RequestExitWithStatus(false,OK?0:1);return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryTaskAutoTest")))
    {const bool Ok=RunTaskAssignmentChecks();FPlatformMisc::RequestExitWithStatus(false,Ok?0:1);return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryModularAutoTest")))
    {const bool Ok=RunModularEditorChecks();FPlatformMisc::RequestExitWithStatus(false,Ok?0:1);return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryAssemblyAutoTest")))
    { const bool Ok=RunAssemblyIntegrationChecks(); FPlatformMisc::RequestExitWithStatus(false,Ok?0:1); return; }
    const bool bTest=FParse::Param(FCommandLine::Get(),TEXT("FactoryRuntimeAutoTest"));
    bCapturing=FParse::Param(FCommandLine::Get(),TEXT("FactoryLineOverviewCapture"))||FParse::Param(FCommandLine::Get(),TEXT("FactoryRuntimeCapture"))||FParse::Param(FCommandLine::Get(),TEXT("FactoryInspectionCapture"))||FParse::Param(FCommandLine::Get(),TEXT("FactoryRobotSpeedCapture"));
    if(bTest){RunChecks();return;}
    if(!bUseAssemblyIntegration)Status=TEXT("편집 모드: 설비를 드래그하거나 속성 값을 변경하세요. 배치는 A/B 슬롯에 따로 저장됩니다.");
    if(!bCapturing && !bUseAssemblyIntegration && (IFileManager::Get().FileExists(*SlotPath(TEXT("A")))
        || IFileManager::Get().FileExists(*(SlotPath(TEXT("A"))+TEXT(".bak")))))LoadLayout(TEXT("A"));
    History.Clear();SavedSnapshot=Layout.ToJson();RefreshDirty();
    auto* PC=UGameplayStatics::GetPlayerController(this,0);
    if(PC)
    {
        bInputConfigured=true;PC->bShowMouseCursor=true;PC->SetIgnoreMoveInput(true);PC->SetIgnoreLookInput(true);
        FInputModeGameAndUI Mode;Mode.SetHideCursorDuringCapture(false);Mode.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);PC->SetInputMode(Mode);
        ViewCamera=GetWorld()->SpawnActor<ACameraActor>();PC->SetViewTarget(ViewCamera);
        FocusWorkcell();CreatePanel();bNeedsPanel=false;
    }
}
void AFactoryRuntime::EndPlay(const EEndPlayReason::Type Reason)
{
    if(GEngine && GEngine->GameViewport && Panel.IsValid())GEngine->GameViewport->RemoveViewportWidgetContent(Panel.ToSharedRef());
    if(PlaybackRate!=1 || bAssembleRearSeatAsRow)
    {
        auto* Settings=GetWorld()->GetWorldSettings();
        Settings->SetTimeDilation(OriginalDilation);
        Settings->MaxUndilatedFrameTime=OriginalMaxFrameTime;
    }
    Panel.Reset();PanelScroll.Reset();
    WheelCloseupBrush.Reset();
    WheelCloseupDragHandle.Reset();
    if(IsValid(WheelCloseupCapture))
    {WheelCloseupCapture->TextureTarget=nullptr;WheelCloseupCapture->DestroyComponent();WheelCloseupCapture=nullptr;}
    WheelCloseupTarget=nullptr;
    if(bInputConfigured)if(auto* PC=UGameplayStatics::GetPlayerController(this,0))
    {PC->SetIgnoreMoveInput(false);PC->SetIgnoreLookInput(false);PC->bShowMouseCursor=false;PC->SetInputMode(FInputModeGameOnly());}
    if(InspectionState)
    {
        InspectionState->RestoreOverlays();
        // Strong material references otherwise keep their Outer (this actor)
        // and the old PIE world alive until GC can never destroy this state.
        InspectionState->SelectedMaterial.Reset();InspectionState->IssueMaterial.Reset();
        InspectionState.Reset();
    }
    Super::EndPlay(Reason);
}
void AFactoryRuntime::RecoverAssemblyAfterReload()
{
    if(bAssemblyReloadPending)
    {
        bAssemblyReloadPending=false;
        if(bUseAssemblyIntegration)
        {
            StopCycle();
            if(!InitializeAssemblyCatalog()){RunState=EFactoryRunState::Fault;return;}
            Rebuild();
            Status=TEXT("코드 재로드 후 로봇 연결을 재구성했습니다. 배치는 유지하며 실행은 초기화했습니다.");
        }
    }
}
void AFactoryRuntime::SetAutoPathPlanningEnabled(bool Enabled)
{
    if(bAutoPlanAssemblyPaths==Enabled)return;
    bAutoPlanAssemblyPaths=Enabled;bNeedsPanel=true;
    if(ChaosSimulation)ChaosSimulation->RefreshSeatDockPlans();
}
void AFactoryRuntime::Tick(float Dt)
{
    Super::Tick(Dt);
    RecoverAssemblyAfterReload();
    if(bStockPlacementPending)
    {
        bStockPlacementPending=false;
        if(!ChaosSimulation->StageFirstProduct())Status=TEXT("공급대 준비 실패 · ")+ChaosSimulation->Failure;
    }
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryDirectAutoTest"))&&!bUIProbeDone&&GetWorld()->GetTimeSeconds()>.5)
    {bUIProbeDone=true;const bool Ok=RunDirectEditChecks();FPlatformMisc::RequestExitWithStatus(false,Ok?0:1);return;}
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryInspectionAutoTest"))&&!bUIProbeDone&&GetWorld()->GetTimeSeconds()>.8)
    {bUIProbeDone=true;const bool Ok=RunInspectionChecks();FPlatformMisc::RequestExitWithStatus(false,Ok?0:1);return;}
    if(FixedProduction())TickSupply(Dt);
    if(GetWorld()->GetTimeSeconds()>=Inspection().NextRefresh){RefreshInspection();Inspection().NextRefresh=GetWorld()->GetTimeSeconds()+.1;}
    if(FApp::CanEverRender())
    {
        EditorTick();
        if(bUseAssemblyIntegration && IsValid(TestAssemblyLine)){if(!ChaosSimulation||!ChaosSimulation->IsPrepared())TestAssemblyLine->DrawSensorVisualization();}
        else if(WheelProcess)WheelProcess->DrawFeatureVisualization();
        UpdateObjectHighlights();
    }
    /* Legacy input replaced by the Slate viewport surface.
    if(bDragging && CanEdit())
    {
        FVector Point;if(PointerOnFloor(Point) && !bCreateZone && Selected())
            SetSelectedPosition((Point.X+DragOffset.X)/100.,(Point.Y+DragOffset.Y)/100.);
        if(bCreateZone && PointerOnFloor(Point))
            DrawDebugBox(GetWorld(),(DragStart+Point)*.5+FVector(0,0,5),FVector(FMath::Abs(Point.X-DragStart.X)*.5,FMath::Abs(Point.Y-DragStart.Y)*.5,2),FColor::Green,false,0,0,3);
        if(auto* PC=UGameplayStatics::GetPlayerController(this,0))if(!PC->IsInputKeyDown(EKeys::LeftMouseButton))OnPointerUp();
    }
    */
    if(!bUseAssemblyIntegration&&Active(RunState))
    {
        // A slow geometry/render frame must not cause 120 expensive servo
        // updates in the next frame. Retain a bounded backlog, never enlarge Dt.
        SimRemainder=FMath::Min(SimRemainder+Dt,.1);
        int32 Budget=8;
        while(SimRemainder>=FixedStep && Budget-->0 && (Active(RunState)||bUseAssemblyIntegration))
        {SimRemainder-=FixedStep;StepSimulation(FixedStep);}
    }
    if(bDoorOnlyPreview&&!bDoorPreviewStarted)
    {
        bDoorPreviewStarted=true;
        FocusObject(TEXT("vehicle_1"));
        OpenDetails(EFactoryDetailTab::Process);
    }
    UpdateWheelCloseup(Dt);
    if(bNeedsPanel && bInputConfigured && !bDragging && !bDraggingPart){CreatePanel();bNeedsPanel=false;}
    SampleRobotSpeeds();
    if(bCapturing)CaptureRuntime(Dt);
}
void AFactoryRuntime::SelectItem(const FString& Id){bHallSelected=false;SelectedPartId.Empty();Inspection().LooseSelection.Empty();Inspection().FocusedIssue.Empty();SelectedId=Layout.Find(Id)?Id:FString();if(!SelectedId.IsEmpty())OpenDetails(EFactoryDetailTab::Selection);RefreshHighlights();bNeedsPanel=true;}
void AFactoryRuntime::RefreshHighlights()
{
    for(const auto& Item:Layout.Items)if(auto* A=Equipment.FindRef(Item.Id).Get())A->SetSelected(Item.Id==SelectedId,!Layout.Contains(Item));
}
void AFactoryRuntime::ApplyEditedItem()
{
    if(auto* Item=Selected())if(auto* A=Equipment.FindRef(Item->Id).Get())A->UpdatePlacement(*Item);
    if(bUseAssemblyIntegration){if(!bDragging){BindAssemblyRobots();ResetCycle();}}else RefreshPreviewWheel();RefreshHighlights();UpdateCamera();
}
void AFactoryRuntime::SetHallSize(double L,double W)
{
    if(!CanEdit() || !Finite(L) || !Finite(W))return;
    if(L<12||L>200||W<12||W>120){Status=TEXT("공장 길이는 12~200m, 폭은 12~120m로 설정하세요.");return;}
    BeginEdit();Layout.LengthCm=L*100;Layout.WidthCm=W*100;Rebuild(false);FinishDiscreteEdit();FitView();
    Status=TEXT("공장 크기를 변경했습니다. 설비 크기와 좌표는 유지되며 바깥 항목은 빨간색으로 표시됩니다.");
}
void AFactoryRuntime::SetSelectedPosition(double X,double Y)
{
    auto* Item=Selected();if(!CanEdit()||!Item||!Finite(X)||!Finite(Y)||FMath::Abs(X)>1000||FMath::Abs(Y)>1000)return;
    BeginEdit();Item->Position=FVector2D(X*100,Y*100);
    if(bSnap){Item->Position.X=FMath::GridSnap(Item->Position.X,SnapCm);Item->Position.Y=FMath::GridSnap(Item->Position.Y,SnapCm);}
    ApplyEditedItem();FinishDiscreteEdit();
}
void AFactoryRuntime::SetSelectedYaw(double Degrees)
{
    if(!CanEdit()||!Selected()||!Finite(Degrees))return;
    BeginEdit();Selected()->Yaw=FRotator::NormalizeAxis(Degrees);ApplyEditedItem();FinishDiscreteEdit();
}
void AFactoryRuntime::SetSelectedSize(double X,double Y)
{
    if(!CanEdit()||!Selected()||Selected()->Kind!=EFactoryItemKind::Zone||!Finite(X)||!Finite(Y)||X<.2||Y<.2||X>200||Y>200)return;
    BeginEdit();auto Desired=*Selected();Desired.Size=FVector2D(X*100,Y*100);*Selected()=ClampZoneChange(*Selected(),Desired);Rebuild(false);FinishDiscreteEdit();
}
void AFactoryRuntime::SetSelectedRole(const FString& NewRole)
{
    if(!CanEdit()||!Selected()||Selected()->Kind!=EFactoryItemKind::Zone)return;
    BeginEdit();const FString Old=Selected()->Role;Selected()->Role=NewRole;FString Error;
    if(!Layout.Validate(Error)){Selected()->Role=Old;Status=Error;FinishDiscreteEdit();return;}
    Rebuild();FinishDiscreteEdit();
}
void AFactoryRuntime::SetSelectedName(const FString& Ko,const FString& En)
{
    if(!CanEdit()||!Selected())return;
    BeginEdit();const FString OldKo=Selected()->NameKo,OldEn=Selected()->NameEn;
    Selected()->NameKo=Ko.TrimStartAndEnd();Selected()->NameEn=En.TrimStartAndEnd();FString Error;
    if(!Layout.Validate(Error)){Selected()->NameKo=OldKo;Selected()->NameEn=OldEn;Status=Error;FinishDiscreteEdit();return;}
    Rebuild();FinishDiscreteEdit();
}
void AFactoryRuntime::AddItem(EFactoryItemKind Kind)
{ AddRegisteredItem(FFactoryLayout::KindName(Kind),CameraCentre); }
void AFactoryRuntime::DeleteSelected()
{
    if(FixedProduction()||!CanEdit()||SelectedId.IsEmpty())return;
    BeginEdit();Layout.ProcessOrder.Remove(SelectedId);
    if(Layout.StationId==SelectedId)Layout.StationId.Empty();if(Layout.SupplyId==SelectedId)Layout.SupplyId.Empty();if(Layout.HandlerId==SelectedId)Layout.HandlerId.Empty();
    for(auto It=Layout.AssemblyBindings.CreateIterator();It;++It)if(It.Value()==SelectedId)It.RemoveCurrent();
    for(auto& T:Layout.Tasks)if(T.RobotId==SelectedId)T.RobotId.Empty();
    Layout.Items.RemoveAll([&](const auto& I){return I.Id==SelectedId;});SelectedId.Empty();Rebuild();FinishDiscreteEdit();
}
void AFactoryRuntime::BindSelected()
{
    if(!CanEdit()||!Selected())return;
    if(bUseAssemblyIntegration)
    {
        if(!AFactoryAssemblyEquipment::IsAssemblyType(Selected()->EffectiveTypeId()))return;
        BeginEdit();Layout.AssemblyBindings.Add(Selected()->EffectiveTypeId(),SelectedId);
        for(auto& T:Layout.Tasks)if(const auto* S=FactoryTasks::Find(T.Id))if(FactoryTasks::Supports(Selected()->EffectiveTypeId(),*S))T.RobotId=SelectedId;
        Rebuild();EndEdit();
        Status=TEXT("선택한 로봇을 해당 조립 작업에 연결했습니다. 같은 작업의 이전 로봇은 대기합니다.");return;
    }
    BeginEdit();switch(Selected()->Kind)
    {
    case EFactoryItemKind::VehicleStation:Layout.StationId=SelectedId;break;
    case EFactoryItemKind::WheelSupply:Layout.SupplyId=SelectedId;break;
    case EFactoryItemKind::ArticulatedRobot:
    case EFactoryItemKind::CartesianHandler:Layout.HandlerId=SelectedId;break;
    default:Status=TEXT("차량 정지대·휠 공급대·로봇을 선택해 연결하세요.");FinishDiscreteEdit();return;
    }
    Rebuild();FinishDiscreteEdit();Status=TEXT("선택한 설비를 휠 작업에 연결했습니다.");
}
FString AFactoryRuntime::SlotPath(const FString& Slot) const
{
    if(Slot!=TEXT("A") && Slot!=TEXT("B"))return FString();
    FString Dir=FPaths::ProjectSavedDir()/TEXT("FactoryLayouts");
    if(bUseAssemblyIntegration)Dir/=TEXT("AssemblyIntegration");
    if(bAssembleRearSeatAsRow)Dir/=TEXT("RearSeatRow");
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryRuntimeAutoTest")))Dir/=TEXT("AutomatedTests");
    return Dir/(TEXT("layout_")+Slot+TEXT(".json"));
}
bool AFactoryRuntime::SaveLayout(const FString& Slot)
{
    if(!CanEdit())return false;
    FString Error;if(!Layout.Validate(Error)){Status=Error;return false;}
    const FString Path=SlotPath(Slot);if(Path.IsEmpty())return false;
    IFileManager::Get().MakeDirectory(*FPaths::GetPath(Path),true);
    const FString Temp=Path+TEXT(".tmp");
    if(!FFileHelper::SaveStringToFile(Layout.ToJson(),*Temp,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
    {Status=TEXT("임시 배치를 저장하지 못했습니다. 기존 저장은 유지됩니다.");return false;}
    const FString Backup=Path+TEXT(".bak");
    const bool HadPrevious=IFileManager::Get().FileExists(*Path);
    if(HadPrevious && IFileManager::Get().Copy(*Backup,*Path,true,true)!=COPY_OK)
    {Status=TEXT("기존 배치 백업에 실패하여 저장을 중단했습니다.");return false;}
    if(!IFileManager::Get().Move(*Path,*Temp,true,true))
    {
        if(HadPrevious)IFileManager::Get().Copy(*Path,*Backup,true,true);
        Status=TEXT("배치 교체에 실패했습니다. 이전 배치는 .bak 파일에 보존됩니다.");return false;
    }
    SavedSnapshot=Layout.ToJson();RefreshDirty();Status=TEXT("배치 ")+Slot+TEXT(" 저장 완료 · ")+FPaths::GetCleanFilename(Path);return true;
}
bool AFactoryRuntime::LoadLayout(const FString& Slot)
{
    if(!CanEdit())return false;
    FString Json,Error;FFactoryLayout Candidate;const FString Path=SlotPath(Slot);
    if(Path.IsEmpty()){Status=TEXT("저장 슬롯이 올바르지 않습니다.");return false;}
    const bool FromBackup=!IFileManager::Get().FileExists(*Path);
    if(!FFileHelper::LoadFileToString(Json,*(FromBackup?Path+TEXT(".bak"):Path))){Status=TEXT("저장된 배치 파일을 읽을 수 없습니다.");return false;}
    if(!FFactoryLayout::FromJson(Json,Candidate,Error)){Status=TEXT("불러오기 거부: ")+Error;return false;}
    if(FixedProduction())
    {
        FFactoryLayout Fixed=Layout;
        for(auto& Item:Fixed.Items)
            if(const auto* Saved=Candidate.Find(Item.Id);Saved && Saved->EffectiveTypeId()==Item.EffectiveTypeId())
                Item.Robot=Saved->Robot;
        if(Candidate.bTasksInitialized)
        {
            for(const auto& Task:Candidate.Tasks)
                if(!Task.RobotId.IsEmpty() && !Fixed.Find(Task.RobotId))
                {Status=TEXT("기본 생산라인에 없는 로봇의 작업 할당입니다 · ")+Task.RobotId;return false;}
            Fixed.Tasks=Candidate.Tasks;
        }
        if(!FactoryTasks::Validate(Fixed,Error)){Status=Error;return false;}
        Candidate=MoveTemp(Fixed);
    }
    EnsureRegistry();if(!Registry->Validate(Candidate,Error)){Status=Error;return false;}
    if(bUseAssemblyIntegration){for(const auto& I:Candidate.Items)if(!IsPaletteTypeAllowed(I.EffectiveTypeId())){Status=TEXT("조립 모드에서 지원하지 않는 설비입니다.");return false;}}
    BeginEdit();Layout=MoveTemp(Candidate);SelectedId.Empty();if(bUseAssemblyIntegration&&!InitializeAssemblyCatalog())return false;Rebuild();EndEdit();SavedSnapshot=FromBackup?FString():Layout.ToJson();RefreshDirty();FitView();Status=TEXT("배치 ")+Slot+(FromBackup?TEXT(" 백업 복구 완료 · 다시 저장하세요."):TEXT(" 불러오기 완료"));return true;
}
void AFactoryRuntime::RestoreDefault()
{
    if(!CanEdit())return;BeginEdit();if(bUseAssemblyIntegration){FString Error;FFactoryLayout::FromJson(InitialLayoutJson,Layout,Error);}else Layout=FFactoryLayout::Default();SelectedId.Empty();Rebuild();FinishDiscreteEdit();FitView();Status=TEXT("기본 배치로 복원했습니다. 저장 파일은 유지됩니다.");
}
bool AFactoryRuntime::PointerOverPanel() const { return false; } // Slate hit testing owns UI isolation.
bool AFactoryRuntime::PointerOnFloor(FVector& Point) const
{
    auto* PC=UGameplayStatics::GetPlayerController(this,0);FVector O,D;
    if(!PC||!PC->DeprojectScreenPositionToWorld(PointerPixel.X,PointerPixel.Y,O,D)||FMath::Abs(D.Z)<.00001)return false;
    const double T=-O.Z/D.Z;if(T<0)return false;Point=O+D*T;return !Point.ContainsNaN();
}
void AFactoryRuntime::UpdateCamera()
{
    if(!ViewCamera)return;auto* C=ViewCamera->GetCameraComponent();C->SetFieldOfView(60);
    const FVector Target(CameraCentre.X,CameraCentre.Y,50);
    C->ProjectionMode=bTopView?ECameraProjectionMode::Orthographic:ECameraProjectionMode::Perspective;
    C->OrthoWidth=CameraWidth;
    const FRotator ViewRotation(bTopView?-90:CameraPitch,CameraYaw,0);
    const FVector P=Target-ViewRotation.Vector()*(bTopView?10000:CameraWidth*.9);
    ViewCamera->SetActorLocation(P);ViewCamera->SetActorRotation(ViewRotation);
}
void AFactoryRuntime::FitView(){CameraWidth=FMath::Max(Layout.LengthCm*1.5,Layout.WidthCm*2.4);CameraCentre=Layout.HallOrigin+FVector2D(Layout.LengthCm*.5-CameraWidth*.1,0);CameraYaw=-90;bTopView=true;UpdateCamera();}
void AFactoryRuntime::FocusWorkcell()
{
    if(bUseAssemblyIntegration)
    {
        CameraCentre=FVector2D(200,-120);CameraWidth=3200;CameraYaw=90;CameraPitch=-40;
        if(Layout.P2PitchCm>0. && TestAssemblyLine && TestAssemblyLine->WheelCell)
        {
            // Keep the entire feed-to-exit run to the right of the controls.
            // At yaw +90 screen-right is -X. Allow space for both end drives.
            const auto Wheel=TestAssemblyLine->WheelStationPose();
            const auto Entry=Wheel.TransformPositionNoScale(TestAssemblyLine->WheelCell->TransportStartOffsetCm);
            const auto Exit=Wheel.GetLocation()+TestAssemblyLine->DoorStationOffsetCm+FVector::ForwardVector*FactoryP2Line::ExitTravelCm;
            FVector2D View(1280.,720.);
            if(auto* Viewport=GetWorld()->GetGameViewport())Viewport->GetViewportSize(View);
            const double PanelFraction=FMath::Clamp(285./FMath::Max(1280.,View.X),.15,.21);
            const double Span=(FVector::Distance(Entry,Exit)+1080.)/(1.-PanelFraction);
            CameraWidth=Span/(1.8*FMath::Tan(FMath::DegreesToRadians(30.)));
            CameraCentre=FVector2D((Entry+Exit)*.5)+FVector2D(.5*PanelFraction*Span,90.);
            CameraPitch=-48.;
        }
    }
    else
    {
        auto* S=Layout.Find(Layout.StationId);
        CameraCentre=S?S->Position+FVector2D(100,-180):FVector2D(Layout.LengthCm*.5,0);
        CameraWidth=1800;CameraYaw=90;CameraPitch=-46;
    }
    bTopView=false;UpdateCamera();
}
void AFactoryRuntime::ToggleView(){bTopView=!bTopView;UpdateCamera();}
void AFactoryRuntime::ZoomIn(){CameraWidth=FMath::Max(250.,CameraWidth*.85);UpdateCamera();}
void AFactoryRuntime::ZoomOut(){CameraWidth=FMath::Min(30000.,CameraWidth/ .85);UpdateCamera();}
void AFactoryRuntime::OnWheelZoomIn(){if(!PointerOverPanel())ZoomIn();}
void AFactoryRuntime::OnWheelZoomOut(){if(!PointerOverPanel())ZoomOut();}

FVector AFactoryRuntime::HubWorld() const {auto* S=Layout.Find(Layout.StationId);return S?S->Transform().TransformPosition(VehicleOriginOffset+WheelPivotCm):FVector::ZeroVector;}
double AFactoryRuntime::VehicleYaw() const {auto* S=Layout.Find(Layout.StationId);return S?S->Yaw:0;}
FVector AFactoryRuntime::SupplyWorld() const {auto* A=Equipment.FindRef(Layout.SupplyId).Get();return A?A->Anchor():FVector::ZeroVector;}
double AFactoryRuntime::SupplyYaw() const {auto* S=Layout.Find(Layout.SupplyId);return S?S->Yaw:0;}
void AFactoryRuntime::RefreshPreviewWheel()
{
    if(WheelRoot && CanEdit()){WheelRoot->SetWorldLocation(SupplyWorld());WheelRoot->SetWorldRotation(FRotator(0,SupplyYaw(),0));}
    if(auto* H=Equipment.FindRef(Layout.HandlerId).Get())if(auto* C=H->Controller())H->UpdateTool(C->Pose().GetLocation(),C->Pose().Rotator().Yaw);
}
bool AFactoryRuntime::Obstructed(const FVector& A,const FVector& B,FString& Obstacle) const
{
    for(const auto& I:Layout.Items)
    {
        if(I.Kind==EFactoryItemKind::Zone||I.Id==Layout.HandlerId||I.Id==Layout.StationId||I.Id==Layout.SupplyId)continue;
        double Height=I.Kind==EFactoryItemKind::Conveyor?60:(I.Kind==EFactoryItemKind::WheelSupply?130:350);
        if(FMath::Min(A.Z,B.Z)-36>Height)continue;
        if(FFactoryLayout::SegmentHits(A,B,I,36)){Obstacle=I.DisplayName();return true;}
    }
    return false;
}
bool AFactoryRuntime::ValidateRun(FString& Error) const
{
    if(!Layout.Validate(Error))return false;
    if(bUseAssemblyIntegration)return AssemblyProcess&&AssemblyProcess->Validate(Error);
    if(!Equipment.FindRef(Layout.StationId).Get()||!Equipment.FindRef(Layout.SupplyId).Get()||!Equipment.FindRef(Layout.HandlerId).Get())
    {Error=TEXT("차량 정지대·휠 공급대·직교 이송장치를 각각 작업에 연결하세요.");return false;}
    for(const auto& I:Layout.Items)if(I.Kind!=EFactoryItemKind::Zone && !Layout.Contains(I))
    {Error=I.DisplayName()+TEXT(": 공장 외곽을 벗어났습니다.");return false;}
    for(int32 A=0;A<Layout.Items.Num();++A)for(int32 B=A+1;B<Layout.Items.Num();++B)
        if(Layout.Items[A].Kind!=EFactoryItemKind::Zone&&Layout.Items[B].Kind!=EFactoryItemKind::Zone
            &&FFactoryLayout::Overlaps(Layout.Items[A],Layout.Items[B]))
        {Error=TEXT("설비 바닥 영역 겹침: ")+Layout.Items[A].DisplayName()+TEXT(" / ")+Layout.Items[B].DisplayName();return false;}
    return WheelProcess&&WheelProcess->Validate(Error);
}
void AFactoryRuntime::RequestVehicle(int32 Count)
{
    if(bDoorOnlyPreview)return;
    if(!FixedProduction()||Count<=0||RunState==EFactoryRunState::Fault||RunState==EFactoryRunState::Stopped)return;
    if(!SupplyEnabled)
    {
        SupplyEnabled=true;NextSupply=SupplyClock+SupplyPeriod;
        UE_LOG(LogTemp,Display,TEXT("P2_LINE_ORDER count=%d"),Count);
    }
    PendingVehicles+=FMath::Min(Count,1024-PendingVehicles);
    bNeedsPanel=true;
}
void AFactoryRuntime::StartTwoVehicleBatch()
{
    if(!FixedProduction() || PendingVehicles || (!CanEdit() && RunState!=EFactoryRunState::Complete))return;
    SupplyMode=ESupplyMode::Manual;
    RequestVehicle(2);
}
void AFactoryRuntime::TickSupply(double Dt)
{
    if(bDoorOnlyPreview)return;
    if(FixedProduction() && (RunState==EFactoryRunState::Fault||RunState==EFactoryRunState::Stopped))return;
    // Timestamp admissions and exits on the same physics clock as each carrier.
    SupplyClock+=bAssembleRearSeatAsRow?FMath::Min(Dt,double(UPhysicsSettings::Get()->MaxPhysicsDeltaTime)):Dt;
    if(!SupplyEnabled)return;
    if(RunState==EFactoryRunState::Fault||RunState==EFactoryRunState::Stopped){SupplyEnabled=false;PendingVehicles=0;return;}
    const bool DemandFromFreeDock=bAssembleRearSeatAsRow && SupplyMode==ESupplyMode::WhenWheelFree;
    if(SupplyMode==ESupplyMode::Periodic && SupplyClock>=NextSupply)
    {
        const int32 Due=1+FMath::FloorToInt((SupplyClock-NextSupply)/SupplyPeriod);
        PendingVehicles=FMath::Min(PendingVehicles+Due,1024);NextSupply+=Due*SupplyPeriod;
    }
    if(PendingVehicles==0 && !DemandFromFreeDock)return;
    if(!CanEdit()&&RunState!=EFactoryRunState::Complete)
    {
        if(bAssembleRearSeatAsRow && ChaosSimulation->TryAdmitQueuedVehicle()){if(PendingVehicles>0)--PendingVehicles;bNeedsPanel=true;}
        return;
    }
    if(RunState==EFactoryRunState::Complete){AssemblyProcess->Reset();Inspection().Sensors.Empty();Inspection().InteractionIssue.Reset();}
    if(!CanEdit()||!StartCycle()){SupplyEnabled=false;PendingVehicles=0;bNeedsPanel=true;return;}
    if(PendingVehicles>0)--PendingVehicles;bNeedsPanel=true;
}
bool AFactoryRuntime::StartCycle(){Inspection().StartError.Empty();const bool OK=bUseAssemblyIntegration?AssemblyProcess->Start():(WheelProcess&&WheelProcess->Start());if(!OK)Inspection().StartError=Status;return OK;}
void AFactoryRuntime::StopCycle(){if(!FixedProduction()){SupplyEnabled=false;PendingVehicles=0;}if(bUseAssemblyIntegration)AssemblyProcess->Stop();else if(WheelProcess)WheelProcess->Stop();}
bool AFactoryRuntime::SkipToNextProcess()
{
    return bUseAssemblyIntegration&&AssemblyProcess&&AssemblyProcess->SkipToNextProcess();
}
void AFactoryRuntime::ResetCycle(){SupplyEnabled=false;PendingVehicles=0;ExitedVehicles=0;RecentOutfeeds.Reset();SupplyClock=0.;NextSupply=SupplyPeriod;PreviousExit=CompletionInterval=-1.;if(bUseAssemblyIntegration)AssemblyProcess->Reset();else if(WheelProcess)WheelProcess->Reset();if(InspectionState){InspectionState->Sensors.Empty();InspectionState->NextRefresh=0;InspectionState->StartError.Empty();InspectionState->InteractionIssue.Reset();}bNeedsPanel=true;}
void AFactoryRuntime::StepSimulation(double Dt){if(bUseAssemblyIntegration){Status=TEXT("Chaos 시간은 월드 물리 틱에서 진행합니다. 동기 StepSimulation 반복은 지원하지 않습니다.");return;}if(WheelProcess)WheelProcess->Step(Dt);}
FString AFactoryRuntime::StateText() const
{
    if(bUseAssemblyIntegration && ChaosSimulation)
    {
        const FString Process=ChaosSimulation->ActiveProcessName();
        if(!Process.IsEmpty())return Process;
    }
    if(bUseAssemblyIntegration){if(RunState==EFactoryRunState::Complete)return TEXT("조립 시퀀스 완료");if(RunState==EFactoryRunState::Transfer)return TEXT("통합 조립 실행 중");}
    switch(RunState){case EFactoryRunState::Editing:return TEXT("편집");case EFactoryRunState::Approach:return TEXT("공급점 접근");case EFactoryRunState::Pickup:return TEXT("휠 인수");case EFactoryRunState::Lift:return TEXT("휠 상승");case EFactoryRunState::Transfer:return TEXT("운반");case EFactoryRunState::Align:return TEXT("허브 접근");case EFactoryRunState::Verify:return TEXT("정렬·검사");case EFactoryRunState::Complete:return TEXT("정렬 완료");case EFactoryRunState::Stopped:return TEXT("정지");default:return TEXT("이상 중단");}
}
FString AFactoryRuntime::BindingText() const
{
    if(bUseAssemblyIntegration){FString Text=FString::Printf(TEXT("차체 반입 → 휠 4개 → 앞좌석 2개 → %s → 고정 유리 2개 → 도어 4개 → 최종 검사·반출\n"),
            bAssembleRearSeatAsRow?TEXT("후석 전체 세트 1개"):TEXT("후석 부품 5개"));
        for(const auto& T:Layout.Tasks){const auto* S=FactoryTasks::Find(T.Id);const auto* I=Layout.Find(T.RobotId);
            Text+=(S?S->Label:T.Id)+TEXT(": ")+(I?I->NameKo:TEXT("미할당"))+TEXT("\n");}return Text;}
    auto Name=[&](const FString& Id){auto* I=Layout.Find(Id);return I?I->NameKo:TEXT("미지정");};
    return TEXT("차량: ")+Name(Layout.StationId)+TEXT("\n공급: ")+Name(Layout.SupplyId)+TEXT("\n이송: ")+Name(Layout.HandlerId);
}
FString AFactoryRuntime::ValidationText() const
{
    if(bUseAssemblyIntegration){FString Error;return ValidateRun(Error)?TEXT("조립 로봇 연결 정상 · 실행 시 목표 도달 여부 검사"):Error;}
    const FString Key=Layout.ToJson();if(Key==ValidationKey&&!ValidationMessage.IsEmpty())return ValidationMessage;
    ValidationKey=Key;FString Error;
    if(!ValidateRun(Error))ValidationMessage=TEXT("실행 조건: ")+Error;
    else {int32 Outside=0;for(const auto& I:Layout.Items)if(!Layout.Contains(I))++Outside;
        ValidationMessage=Outside?FString::Printf(TEXT("작업 실행 가능 · 공장 밖 구역 %d개를 확인하세요."),Outside):TEXT("작업 실행 가능 · 구역은 용도 표시이며 인증된 안전구역이 아닙니다.");}
    return ValidationMessage;
}

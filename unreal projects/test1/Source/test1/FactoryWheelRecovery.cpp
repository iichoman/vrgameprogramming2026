#include "FactoryWheelRecovery.h"
#include "FactoryPhysicsBody.h"
#include "FactoryPhysicsConstraint.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"

AFactoryWheelRecovery::AFactoryWheelRecovery()
{
    PrimaryActorTick.bCanEverTick=false;
    SetRootComponent(CreateDefaultSubobject<USceneComponent>(TEXT("RecoveryWorker")));
    Tags.Add(TEXT("FactorySafetyPerson"));
}
UStaticMeshComponent* AFactoryWheelRecovery::Shape(USceneComponent* Parent,const TCHAR* Asset,FVector Scale,FVector Offset)
{
    auto* C=NewObject<UStaticMeshComponent>(this,NAME_None,RF_Transient);AddInstanceComponent(C);
    C->SetupAttachment(Parent);C->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,Asset));
    C->SetRelativeScale3D(Scale);C->SetRelativeLocation(Offset);
    C->SetCollisionEnabled(ECollisionEnabled::NoCollision);C->RegisterComponent();return C;
}
bool AFactoryWheelRecovery::Setup(AFactoryPhysicsBody* Fallen,FVector Outward,FVector Parking,double FloorZ)
{
    Load=Fallen;Out=Outward.GetSafeNormal2D();Home=Parking;Floor=FloorZ;
    if(!Load||Out.IsNearlyZero())return false;
    Home.Z=Floor+30.;Quarantine=Home+Out*90.;Quarantine.Z=Floor+Load->Body->Bounds.BoxExtent.Z+2.;
    TravelHeight=FMath::Max(Floor+85.,Load->Body->Bounds.GetBox().Max.Z+25.);
    for(TActorIterator<AFactoryPhysicsBody> It(GetWorld());It;++It)if(*It!=Load)Obstacles.Add(*It);
    for(TActorIterator<ARobotArm> It(GetWorld());It;++It)
        if(!It->IsHidden()&&It->ChaosPhysics&&It->ChaosPhysics->Active())Arms.Add(*It);
    const FVector Pickup=Load->Body->GetComponentLocation();
    bool ApproachFound=false;
    for(double Angle:{0.,-45.,45.,-90.,90.,180.})
    {
        Out=FRotator(0,Angle,0).RotateVector(Outward.GetSafeNormal2D());
        if(LaneClear(Pickup,Pickup,false)&&LaneClear(Home,Home,false)
            &&LaneClear(Pickup+Out*170.,Pickup+Out*170.,true)&&FindPath(Home,Pickup,false,ToolPath))
        {ApproachFound=true;break;}
    }
    if(!ApproachFound){BlockedReason=TEXT("차체·팔을 피할 회수 접근면 없음");return false;}
    FActorSpawnParameters P;P.Owner=this;P.ObjectFlags|=RF_Transient;P.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    Tool=GetWorld()->SpawnActor<AFactoryPhysicsBody>(P);if(!Tool)return false;
    Tool->ConfigureBox(FTransform(Home),FVector(4),25.,true);
    Tool->Body->SetCollisionResponseToAllChannels(ECR_Block);
    // The clamp has to reach the rejected wheel's centre. Other loose bodies
    // are excluded by the route checks; robot and product channels still block.
    Tool->Body->SetCollisionResponseToChannel(ECC_PhysicsBody,ECR_Ignore);
    Tool->Body->SetCollisionResponseToChannel(ECC_Visibility,ECR_Ignore);
    Tool->Tags.Add(TEXT("FactoryRecoveryMachine"));
    Guide=AFactoryPhysicsBody::Connect(this,Tool->Body,nullptr,Tool->GetActorTransform());
    if(!Guide)return false;
    Guide->SetLinearXLimit(LCM_Free,0);Guide->SetLinearYLimit(LCM_Free,0);Guide->SetLinearZLimit(LCM_Free,0);
    auto Frame=[&](const TCHAR* Name,USceneComponent* Parent)
    {auto* C=NewObject<USceneComponent>(this,FName(Name),RF_Transient);AddInstanceComponent(C);C->SetupAttachment(Parent);C->RegisterComponent();return C;};
    MachineFrame=Frame(TEXT("CartFrame"),GetRootComponent());WorkerFrame=Frame(TEXT("WorkerFrame"),GetRootComponent());
    ForkFrame=Frame(TEXT("CarriageFrame"),GetRootComponent());
    auto Part=[&](USceneComponent* Parent,const TCHAR* Asset,FVector Size,FVector Offset,FLinearColor Color)
    {auto* C=Shape(Parent,Asset,Size/100.,Offset);
        auto* Base=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/DigitalTwin/Factory/Runtime/M_FactoryTint"));
        if(!Base)Base=LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/BasicShapes/BasicShapeMaterial"));
        if(Base){auto* M=UMaterialInstanceDynamic::Create(Base,C);M->SetVectorParameterValue(TEXT("Tint"),Color);C->SetMaterial(0,M);}return C;};
    const TCHAR* Cube=TEXT("/Engine/BasicShapes/Cube.Cube");
    const TCHAR* Sphere=TEXT("/Engine/BasicShapes/Sphere.Sphere");
    const FLinearColor Steel(.12f,.16f,.2f),Blue(.05f,.3f,.65f),Black(.025f,.03f,.035f),Orange(1.f,.3f,.025f),Skin(.65f,.43f,.28f),Yellow(1.f,.8f,.05f);
    Machine=Part(MachineFrame,Cube,FVector(80,64,24),FVector(0,0,28),Blue);
    Part(MachineFrame,Cube,FVector(30,45,35),FVector(-22,0,55),Steel);
    for(double X:{-28.,28.})for(double Y:{-36.,36.})
    {auto* Wheel=Part(MachineFrame,TEXT("/Engine/BasicShapes/Cylinder.Cylinder"),FVector(23,23,12),FVector(X,Y,13),Black);Wheel->SetRelativeRotation(FRotator(0,0,90));}
    for(double Y:{-22.,22.})
    {
        Mast=Part(MachineFrame,Cube,FVector(9,9,150),FVector(25,Y,95),Steel);
        Part(ForkFrame,Cube,FVector(105,7,7),FVector(22,Y,0),Steel);
        Part(ForkFrame,Cube,FVector(6,7,44),FVector(65,Y,20),Blue);
    }
    Fork=Part(ForkFrame,Cube,FVector(12,55,35),FVector(-24,0,14),Blue);
    Part(MachineFrame,Cube,FVector(8,45,8),FVector(-50,0,100),Black);
    // Unit-scale scene pivots keep head/limb proportions independent of the torso scale.
    Operator=Part(WorkerFrame,Cube,FVector(26,42,45),FVector(0,0,113),Orange);
    Part(WorkerFrame,Cube,FVector(27,43,5),FVector(0,0,113),Yellow);
    Part(WorkerFrame,Cube,FVector(24,38,18),FVector(0,0,83),Steel);
    Part(WorkerFrame,Sphere,FVector(21,20,24),FVector(0,0,151),Skin);
    Part(WorkerFrame,Sphere,FVector(25,25,12),FVector(0,0,163),Yellow);
    for(double Sign:{-1.,1.})
    {
        auto* Leg=Frame(Sign<0?TEXT("LeftHip"):TEXT("RightHip"),WorkerFrame);Leg->SetRelativeLocation(FVector(0,Sign*11,79));
        Part(Leg,Cube,FVector(16,17,33),FVector(0,0,-17),Steel);
        Part(Leg,Cube,FVector(14,15,30),FVector(0,0,-48),Steel);
        Part(Leg,Cube,FVector(29,18,13),FVector(6,0,-70),Black);
        if(Sign<0)LeftLeg=Leg;else RightLeg=Leg;
        auto* Arm=Part(WorkerFrame,Cube,FVector(15,14,31),FVector(9,Sign*29,120),Orange);Arm->SetRelativeRotation(FRotator(-20,0,0));
        auto* Forearm=Part(WorkerFrame,Cube,FVector(29,12,12),FVector(25,Sign*29,103),Orange);Forearm->SetRelativeRotation(FRotator(-10,0,0));
        Part(WorkerFrame,Sphere,FVector(12),FVector(42,Sign*29,103),Skin);
    }
    SetActorLocation(Home-FVector(0,0,30.));
    MachineFrame->SetWorldLocationAndRotation(FVector(Home.X,Home.Y,Floor)+Out*90.,(-Out).Rotation());
    WorkerFrame->SetWorldLocationAndRotation(FVector(Home.X,Home.Y,Floor)+Out*170.,(-Out).Rotation());
    Goal=Home;return true;
}
void AFactoryWheelRecovery::SetPhase(int32 Next)
{
    if(Next==8&&Tool)
    {
        // The machine has physically returned home. Stop driving its empty
        // clamp here; the free world guide can accumulate solver energy after
        // the load is detached and send the tool far above the safety zone.
        auto* Joint=Guide.Get();AFactoryPhysicsBody::Release(Joint);Guide=nullptr;
        Tool->Body->SetPhysicsLinearVelocity(FVector::ZeroVector);
        Tool->Body->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
        Tool->Body->SetSimulatePhysics(false);
    }
    Phase=Next;Elapsed=Stable=0;ToolPath.Reset();PlannedToolGoal=FVector(1.e9);BlockedSeconds=0;
    UE_LOG(LogTemp,Display,TEXT("WHEEL_RECOVERY phase=%d load=%s"),Phase,*Load->PartId);
}
void AFactoryWheelRecovery::Drive(FVector Target)
{
    if(Phase==8)return;
    const FVector Here=Tool->Body->GetComponentLocation();
    if(FVector::Dist2D(Target,Here)>2.)
    {
        if((FVector::Dist2D(PlannedToolGoal,Target)>10.||ToolPath.IsEmpty())&&Time>=NextPlanAt)
        {
            PlannedToolGoal=Target;NextPlanAt=Time+1.;
            if(!FindPath(Here,Target,false,ToolPath))
            {
                BlockedReason=TEXT("장비 통로 차폐 · 정지 후 우회 탐색");
                if(Clamp)for(auto Weak:Obstacles)if(auto* Obstacle=Weak.Get();Obstacle&&Obstacle!=Tool&&Obstacle!=Load)
                    if(Obstacle->Body->Bounds.GetBox().ExpandBy(Load->Body->Bounds.BoxExtent+FVector(12.)).IsInsideOrOn(Here))
                        UE_LOG(LogTemp,Warning,TEXT("RECOVERY_LOAD_CLEARANCE obstacle=%s bounds=%s load_extent=%s"),*Obstacle->PartId,*Obstacle->Body->Bounds.GetBox().ToString(),*Load->Body->Bounds.BoxExtent.ToString());
            }
            else BlockedReason.Empty();
        }
        while(!ToolPath.IsEmpty()&&FVector::Dist2D(Here,ToolPath[0])<1.5)ToolPath.RemoveAt(0);
        if(!ToolPath.IsEmpty())ToolPath[0].Z=Goal.Z;
        if(ToolPath.IsEmpty()||!LaneClear(Here,ToolPath[0],false))
        {ToolPath.Reset();Target=Here;BlockedReason=TEXT("장비 통로 차폐 · 팔/차체 통과 금지");}
        else {Target=ToolPath[0];Target.Z=Goal.Z;}
    }
    else if(!LaneClear(Here,Target,false))
    {Target=Here;BlockedReason=TEXT("장비 수직 접근 차폐 · 진입 금지");}
    const double Mass=Tool->MassKg+(Clamp?Load->MassKg:0.);
    FVector Desired=(Target-Tool->Body->GetComponentLocation())*1.8;
    Desired=Desired.GetClampedToMaxSize(65.);
    FVector Accel=((Desired-Tool->Body->GetPhysicsLinearVelocity())*6.).GetClampedToMaxSize(250.);
    Tool->Body->AddForce((Accel-FVector(0,0,GetWorld()->GetGravityZ()))*Mass);
}

bool AFactoryWheelRecovery::LaneClear(FVector A,FVector B,bool Person) const
{
    const FVector Offset=Person?FVector::ZeroVector:Out*90.;
    FVector From=A+Offset,To=B+Offset;
    From.Z=To.Z=Floor+85.;
    const double Radius=Person?55.:58.; // Include the operator's forward hands, not just the torso.
    for(auto Weak:Obstacles)if(auto* Body=Weak.Get();Body&&Body!=Load&&Body!=Tool)
    {
        const FBox Box=Body->Body->Bounds.GetBox();
        if(Box.Max.Z>=Floor+7.&&Box.Min.Z<=Floor+178.)
        {
            FBox Expanded=Box.ExpandBy(FVector(Radius,Radius,0));Expanded.Min.Z=Floor;Expanded.Max.Z=Floor+180.;
            if(Expanded.IsInsideOrOn(From)||Expanded.IsInsideOrOn(To)||FMath::LineBoxIntersection(Expanded,From,To,To-From))return false;
        }
        if(!Person)
        {
            const FVector Half=Clamp?Load->Body->Bounds.BoxExtent+FVector(12.):FVector(12.);
            const FBox ToolBox=Box.ExpandBy(Half);
            if(ToolBox.IsInsideOrOn(A)||ToolBox.IsInsideOrOn(B)||FMath::LineBoxIntersection(ToolBox,A,B,B-A))return false;
        }
    }
    // The rendered wheel gripper extends beyond the last link collider. Include
    // a conservative TCP tool envelope so forks/hands cannot pass through it.
    for(auto Weak:Arms)if(const auto* Arm=Weak.Get())
    {
        const FVector TCP=Arm->GetTCPWorld().GetLocation();
        const FBox ToolEnvelope(TCP-FVector(45.),TCP+FVector(45.));
        if(ToolEnvelope.Max.Z>=Floor+7.&&ToolEnvelope.Min.Z<=Floor+178.)
        {
            FBox Box=ToolEnvelope.ExpandBy(FVector(Radius,Radius,0));Box.Min.Z=Floor;Box.Max.Z=Floor+180.;
            if(Box.IsInsideOrOn(From)||Box.IsInsideOrOn(To)||FMath::LineBoxIntersection(Box,From,To,To-From))return false;
        }
        if(!Person)
        {
            const FBox Box=ToolEnvelope.ExpandBy(Clamp?Load->Body->Bounds.BoxExtent+FVector(10.):FVector(10.));
            if(Box.IsInsideOrOn(A)||Box.IsInsideOrOn(B)||FMath::LineBoxIntersection(Box,A,B,B-A))return false;
        }
        TInlineComponentArray<UStaticMeshComponent*> Meshes(Arm);
        for(const auto* Mesh:Meshes)if(Mesh&&Mesh->IsVisible()&&Mesh->GetStaticMesh())
        {
            const FBox VisualBox=Mesh->Bounds.GetBox();
            if(VisualBox.Max.Z>=Floor+7.&&VisualBox.Min.Z<=Floor+178.)
            {
                FBox Box=VisualBox.ExpandBy(FVector(Radius,Radius,0));Box.Min.Z=Floor;Box.Max.Z=Floor+180.;
                if(Box.IsInsideOrOn(From)||Box.IsInsideOrOn(To)||FMath::LineBoxIntersection(Box,From,To,To-From))return false;
            }
            if(!Person)
            {
                const FBox Box=VisualBox.ExpandBy(Clamp?Load->Body->Bounds.BoxExtent+FVector(8.):FVector(8.));
                if(Box.IsInsideOrOn(A)||Box.IsInsideOrOn(B)||FMath::LineBoxIntersection(Box,A,B,B-A))return false;
            }
        }
    }
    return true;
}

bool AFactoryWheelRecovery::FindPath(FVector Start,FVector End,bool Person,TArray<FVector>& Path) const
{
    Path.Reset();
    if(!LaneClear(Start,Start,Person)||!LaneClear(End,End,Person))return false;
    if(LaneClear(Start,End,Person)){Path.Add(End);return true;}
    constexpr double Step=35.;constexpr int32 Limit=1600;
    const FVector Minimum=Start.ComponentMin(End)-FVector(280.,280.,0);
    const FVector Maximum=Start.ComponentMax(End)+FVector(280.,280.,0);
    const int32 NX=FMath::Clamp(FMath::CeilToInt((Maximum.X-Minimum.X)/Step)+1,1,70);
    const int32 NY=FMath::Clamp(FMath::CeilToInt((Maximum.Y-Minimum.Y)/Step)+1,1,70);
    auto Point=[&](int32 I){return FVector(Minimum.X+(I%NX)*Step,Minimum.Y+(I/NX)*Step,Start.Z);};
    const int32 SX=FMath::Clamp(FMath::RoundToInt((Start.X-Minimum.X)/Step),0,NX-1);
    const int32 SY=FMath::Clamp(FMath::RoundToInt((Start.Y-Minimum.Y)/Step),0,NY-1);
    const int32 First=SY*NX+SX;
    if(!LaneClear(Start,Point(First),Person))return false;
    TArray<double> Cost;Cost.Init(TNumericLimits<double>::Max(),NX*NY);Cost[First]=0.;
    TArray<int32> Parent;Parent.Init(INDEX_NONE,NX*NY);
    TArray<bool> Closed;Closed.Init(false,NX*NY);TArray<int32> Open;Open.Add(First);
    for(int32 Count=0;Count<Limit&&!Open.IsEmpty();++Count)
    {
        int32 Best=0;double Score=TNumericLimits<double>::Max();
        for(int32 I=0;I<Open.Num();++I)
        {const double S=Cost[Open[I]]+FVector::Dist2D(Point(Open[I]),End);if(S<Score){Score=S;Best=I;}}
        const int32 Current=Open[Best];Open.RemoveAtSwap(Best);if(Closed[Current])continue;Closed[Current]=true;
        const FVector From=Point(Current);
        if(LaneClear(From,End,Person))
        {
            Path.Add(End);int32 Node=Current;
            while(Node!=INDEX_NONE){Path.Insert(Point(Node),0);Node=Parent[Node];}
            return true;
        }
        for(int32 DY=-1;DY<=1;++DY)for(int32 DX=-1;DX<=1;++DX)
        {
            if(!DX&&!DY)continue;
            const int32 X=Current%NX+DX,Y=Current/NX+DY;if(X<0||Y<0||X>=NX||Y>=NY)continue;
            const int32 Next=Y*NX+X;if(Closed[Next])continue;
            const double NextCost=Cost[Current]+Step*FMath::Sqrt(double(DX*DX+DY*DY));
            if(NextCost>=Cost[Next]||!LaneClear(From,Point(Next),Person))continue;
            Cost[Next]=NextCost;Parent[Next]=Current;Open.Add(Next);
        }
    }
    return false;
}

void AFactoryWheelRecovery::UpdateAppearance(double Dt,FVector Position)
{
    const FVector MachinePosition=FVector(Position.X,Position.Y,Floor)+Out*90.;
    MachineFrame->SetWorldLocationAndRotation(MachinePosition,(-Out).Rotation());
    ForkFrame->SetWorldLocationAndRotation(Position+Out*65.-FVector(0,0,9.),(-Out).Rotation());
    const FVector Wanted=FVector(Position.X,Position.Y,Floor)+Out*170.;
    FVector Before=WorkerFrame->GetComponentLocation();
    if((FVector::Dist2D(Wanted,PlannedWorkerGoal)>25.||WorkerPath.IsEmpty())&&Time>=NextWorkerPlanAt)
    {
        NextWorkerPlanAt=Time+.5;
        PlannedWorkerGoal=Wanted;
        FindPath(Before,Wanted,true,WorkerPath);
    }
    while(!WorkerPath.IsEmpty()&&FVector::Dist2D(Before,WorkerPath[0])<1.)WorkerPath.RemoveAt(0);
    FVector Next=Before;
    if(!WorkerPath.IsEmpty())
    {
        const FVector Candidate=FMath::VInterpConstantTo(Before,WorkerPath[0],Dt,80.);
        if(LaneClear(Before,Candidate,true))Next=Candidate;
        else {WorkerPath.Reset();BlockedReason=TEXT("작업자 통로 차폐 · 우회 대기");}
    }
    const bool Walking=FVector::Dist2D(Before,Next)>Dt*5.;
    const FRotator Facing=Walking?(Next-Before).Rotation():(-Out).Rotation();
    Next.Z=Floor;WorkerFrame->SetWorldLocationAndRotation(Next,FMath::RInterpConstantTo(WorkerFrame->GetComponentRotation(),Facing,Dt,120.));
    const double Walk=FVector::Dist2D(Before,Next)>Dt*5.?FMath::Sin(Time*8.)*13.:0.;
    LeftLeg->SetRelativeRotation(FRotator(Walk,0,0));RightLeg->SetRelativeRotation(FRotator(-Walk,0,0));
}
void AFactoryWheelRecovery::Advance(double Dt,bool AllowEntry,bool Enabled)
{
    if(!Tool||!Load)return;
    if(!Enabled){Drive(Tool->Body->GetComponentLocation());return;}
    Time+=Dt;Elapsed+=Dt;
    if(FMath::FloorToInt(Time/5.)!=FMath::FloorToInt((Time-Dt)/5.))
        UE_LOG(LogTemp,Display,TEXT("RECOVERY_ROUTE phase=%d tool=%s goal=%s nodes=%d blocked=%s"),Phase,*Tool->Body->GetComponentLocation().ToString(),*Goal.ToString(),ToolPath.Num(),*BlockedReason);
    if(!Tool->HasFiniteState()||(Clamp&&UFactoryPhysicsConstraint::Broken(Clamp))||Elapsed>60.)
    {if(Phase!=8&&Phase!=9){UE_LOG(LogTemp,Warning,TEXT("WHEEL_RECOVERY_FAIL phase=%d contact=%s impulse=%s load=%s target=%s"),Phase,*Load->LastContact,*Load->LastImpulseNs.ToString(),*Load->Body->GetComponentLocation().ToString(),*Goal.ToString());SetPhase(9);}}
    const FVector Position=Tool->Body->GetComponentLocation();
    auto Arrived=[&](FVector P){return FVector::Distance(Position,P)<2.&&Tool->Body->GetPhysicsLinearVelocity().Size()<5.;};
    auto Settled=[&](bool Value,double Duration=.4){Stable=Value?Stable+Dt:0.;return Stable>=Duration;};
    switch(Phase)
    {
    case 0:
        if(AllowEntry&&Settled(Load->Body->GetPhysicsLinearVelocity().Size()<5.&&Load->Body->GetPhysicsAngularVelocityInRadians().Size()<.2,.8))SetPhase(1);
        break;
    case 1:
        Goal=Load->Body->GetComponentLocation();
        if(Settled(Arrived(Goal))){Goal=Load->Body->GetComponentLocation();SetPhase(2);}break;
    case 2:
        Goal=Load->Body->GetComponentLocation();
        if(Settled(Arrived(Goal)))
        {
            Clamp=AFactoryPhysicsBody::Connect(this,Load->Body,Tool->Body,Load->GetActorTransform(),3000.,1000.);
            if(Clamp){Goal=Position;Goal.Z=TravelHeight;SetPhase(3);}else SetPhase(9);
        }break;
    case 3:
        if(Settled(Arrived(Goal))){Goal=Quarantine;Goal.Z=TravelHeight;SetPhase(4);}break;
    case 4:
        if(Settled(Arrived(Goal))){Goal=Quarantine;SetPhase(5);}break;
    case 5:
        if(Settled(Arrived(Goal)))
        {auto* Joint=Clamp.Get();AFactoryPhysicsBody::Release(Joint);Clamp=nullptr;Goal=Position+FVector(0,0,55.);SetPhase(6);}break;
    case 6:
        if(Settled(Arrived(Goal))){Goal=Home;SetPhase(7);}break;
    case 7:
        if(Settled(Arrived(Home)&&Load->Body->GetPhysicsLinearVelocity().Size()<5.))SetPhase(8);break;
    case 8:Goal=Home;break;
    case 9:Goal=Position;break;
    }
    Drive(Goal);
    // Operator animation follows the machine at walking height. No visual transform
    // is ever written to the fallen wheel; the physical tool/clamp moves that load.
    UpdateAppearance(Dt,Position);
}
FVector AFactoryWheelRecovery::OperatorPosition() const {return WorkerFrame?WorkerFrame->GetComponentLocation()+FVector(0,0,90.):GetActorLocation()+FVector(0,0,90.);}
bool AFactoryWheelRecovery::Cleared() const
{
    return Phase==8&&Load&&FVector::Dist2D(Load->Body->GetComponentLocation(),Quarantine)<30.
        &&Load->Body->GetPhysicsLinearVelocity().Size()<5.
        &&FVector::Dist2D(OperatorPosition(),Home+Out*170.)<15.;
}
FVector AFactoryWheelRecovery::MachinePosition() const {return MachineFrame?MachineFrame->GetComponentLocation():Home;}
FString AFactoryWheelRecovery::Description() const
{
    static const TCHAR* Labels[]={TEXT("낙하 안정화·로봇 정지 확인"),TEXT("작업자·리프터 접근"),TEXT("리프터 클램프 파지"),
        TEXT("낙하 휠 들어 올리기"),TEXT("격리 장소 운반"),TEXT("격리 장소 내려놓기"),TEXT("클램프 해제·장비 후퇴"),
        TEXT("작업자·리프터 퇴장"),TEXT("회수 완료·구역 확인"),TEXT("회수 장비 수동 점검 필요")};
    return FString(Labels[FMath::Clamp(Phase,0,9)])+(BlockedReason.IsEmpty()?FString():TEXT(" · ")+BlockedReason);
}
void AFactoryWheelRecovery::EndPlay(const EEndPlayReason::Type Reason)
{
    for(auto* Joint:{Clamp.Get(),Guide.Get()}){auto* J=Joint;AFactoryPhysicsBody::Release(J);}
    if(Tool)Tool->Destroy();Super::EndPlay(Reason);
}

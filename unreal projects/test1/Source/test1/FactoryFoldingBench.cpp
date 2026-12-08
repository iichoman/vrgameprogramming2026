#include "FactoryFoldingBench.h"
#include "FactoryChaosSimulation.h"
#include "FactoryPhysicsBody.h"
#include "FactoryPhysicsConstraint.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace
{
const FVector Pivot(-20.5,0.,3.8), BackCenter(0.,0.,3.8), BackExtent(20.5,54.5,3.);
constexpr double BackMassKg=9., OpenDeg=102.;
constexpr double RailOffsetY=18.;
const FVector Lugs[]={{-15.,-RailOffsetY,-7.5},{-15.,RailOffsetY,-7.5},{5.,-RailOffsetY,-7.5},{5.,RailOffsetY,-7.5}};

// Fit the donor upholstery into the cassette. The carrier and pivot remain rigid.
bool AddMesh(AActor* Owner,USceneComponent* Parent,UStaticMesh* Asset,FVector Center,FVector Size,bool Flat=false,bool Metal=false)
{
    if(!Asset)return false;
    auto* C=NewObject<UStaticMeshComponent>(Owner,NAME_None,Owner->HasAnyFlags(RF_Transient)?RF_Transient:RF_Transactional);
    Owner->AddInstanceComponent(C);C->SetupAttachment(Parent);C->SetMobility(EComponentMobility::Movable);
    C->SetStaticMesh(Asset);C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    const auto Bounds=Asset->GetBoundingBox();
    const FVector Scale=(Flat?FVector(Size.Z,Size.Y,Size.X):Size)/Bounds.GetSize().ComponentMax(FVector(.001));
    const FQuat Rot(FVector::RightVector,Flat?UE_HALF_PI:0.);
    C->SetRelativeTransform(FTransform(Rot,Center-Rot.RotateVector(Scale*Bounds.GetCenter()),Scale));
    if(Metal)if(auto* M=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/DigitalTwin/Camry/FullVehicleTest/Materials/M_FullVehicle_Dark")))
        C->SetMaterial(0,M);
    C->RegisterComponent();return true;
}
UStaticMesh* Upholstery(const TCHAR* Name)
{
    return LoadObject<UStaticMesh>(nullptr,*(FString(TEXT("/Game/DigitalTwin/Camry/ProcessModules/Meshes/RearSeat/SM_"))+Name+TEXT("_Seat")));
}
}

AFactoryFoldingBench* AFactoryFoldingBench::Build(AActor* Car,FString& Error)
{
    AVehicleProcessModule* Cushion=nullptr;
    for(TActorIterator<AVehicleProcessModule> It(Car->GetWorld());It;++It)
        if(It->VehicleFrame==Car && It->ModuleId==TEXT("Seat_Rear_Cushion")){Cushion=*It;break;}
    if(!Cushion || !Cushion->bHasReferencePose){Error=TEXT("접이식 후석의 차체 기준 누락");return nullptr;}
    FTransform InCar=Cushion->ReferencePoseInVehicle;
    InCar.AddToTranslation(FVector(-2.,0.,13.));
    for(TActorIterator<AFactoryFoldingBench> It(Car->GetWorld());It;++It)
        if(It->ActorHasTag(TEXT("FactoryP2FoldedStock")) && !It->VehicleFrame)
            return BindAt(Car,InCar,*It,Error);
    return BuildAt(Car,InCar,Error);
}

AFactoryFoldingBench* AFactoryFoldingBench::BuildAt(AActor* Car,const FTransform& InCar,FString& Error)
{
    return BindAt(Car,InCar,nullptr,Error);
}
AFactoryFoldingBench* AFactoryFoldingBench::BindAt(AActor* Car,const FTransform& InCar,AFactoryFoldingBench* Stock,FString& Error)
{
    const FTransform Mount=InCar*Car->GetActorTransform();
    FActorSpawnParameters Spawn;Spawn.Owner=Car;Spawn.ObjectFlags|=RF_Transient;
    Spawn.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    auto* Bench=Stock?Stock:Car->GetWorld()->SpawnActor<AFactoryFoldingBench>(StaticClass(),Mount,Spawn);
    if(!Bench){Error=TEXT("접이식 후석 생성 실패");return nullptr;}
    if(Stock)
    {
        Stock->InletPose=Stock->GetActorTransform();
        Stock->SetActorHiddenInGame(false);
        Stock->SetActorTransform(Mount);
    }
    auto* Jig=Car->GetWorld()->SpawnActor<AVehicleProcessModule>(AVehicleProcessModule::StaticClass(),Mount,Spawn);
    Bench->Jig=Jig;
    auto Fail=[&](){Error=TEXT("접이식 후석·안착 지그의 메시 또는 장착 기준 누락");Bench->ReturnSupply(false);return static_cast<AFactoryFoldingBench*>(nullptr);};
    if(!Jig)return Fail();
    auto Bind=[&](AVehicleProcessModule* Module,const TCHAR* Id)
    {
        Module->ModuleId=Id;Module->VehicleFrame=Car;
        Module->AttachToActor(Car,FAttachmentTransformRules::KeepWorldTransform);
        Module->SetActorTickEnabled(false);return Module->CaptureReferencePose();
    };
    if(!Bind(Bench,TEXT("Seat_Folding_Bench"))||!Bind(Jig,JigId))return Fail();
    auto* Cube=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube"));
    for(double Side:{-1.,1.})
        if(!AddMesh(Jig,Jig->GetRootComponent(),Cube,FVector(-5,Side*RailOffsetY,-11.08),FVector(26,4,7),false,true))return Fail();
    if(!Bench->PrepareFoldedStock())return Fail();
    return Bench;
}

bool AFactoryFoldingBench::PrepareFoldedStock()
{
    if(BackVisual)return true;
    auto* Cube=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube"));
    auto* Base=GetRootComponent();
    if(!AddMesh(this,Base,Upholstery(TEXT("Seat_Rear_Cushion")),FVector(0,0,-2.5),FVector(42,110,8)))return false;
    for(double Side:{-1.,1.})
        if(!AddMesh(this,Base,Cube,FVector(0,Side*56.25,0),FVector(44,1.5,15),false,true))return false;
    if(!AddMesh(this,Base,Cube,FVector(0,0,-6.5),FVector(44,112,2),false,true))return false;
    BackVisual=NewObject<USceneComponent>(this,NAME_None,HasAnyFlags(RF_Transient)?RF_Transient:RF_Transactional);
    AddInstanceComponent(BackVisual);BackVisual->SetMobility(EComponentMobility::Movable);
    BackVisual->SetupAttachment(Base);BackVisual->SetRelativeLocation(BackCenter);BackVisual->RegisterComponent();
    return AddMesh(this,BackVisual,Upholstery(TEXT("Seat_Rear_Back_L")),FVector(0,-27.2,0),FVector(41,54,6),true)
        && AddMesh(this,BackVisual,Upholstery(TEXT("Seat_Rear_Back_R")),FVector(0,27.2,0),FVector(41,54,6),true);
}
void AFactoryFoldingBench::ReturnSupply(bool Shipped)
{
    if(!InletPose.IsSet()){Destroy();return;}
    for(auto* Joint:{Hinge.Get(),Latch.Get()})if(IsValid(Joint))AFactoryPhysicsBody::Release(Joint);
    Hinge=Latch=nullptr;
    if(IsValid(BackBody)){BackBody->Visual.Reset();BackBody->Destroy();}
    if(IsValid(Jig))Jig->Destroy();
    BackBody=BaseBody=JigBody=nullptr;Jig=nullptr;JigMount=nullptr;
    BackVisual->AttachToComponent(GetRootComponent(),FAttachmentTransformRules::KeepRelativeTransform);
    BackVisual->SetRelativeTransform(FTransform(BackCenter));
    DetachFromActor(FDetachmentTransformRules::KeepWorldTransform);
    SetActorTransform(InletPose.GetValue());SetActorHiddenInGame(Shipped);
    VehicleFrame=nullptr;Elapsed=Settled=Hold=0.;Pickups=0;bHeld=false;InletPose.Reset();
}
void AFactoryFoldingBench::AppendDatums(TArray<FFactorySeatMountPoint>& Out)
{
    for(int32 I=0;I<UE_ARRAY_COUNT(Lugs);++I)Out.Add({3001+I,Lugs[I]});
}
void AFactoryFoldingBench::SampleGrip(bool Gripped)
{
    if(Gripped&&!bHeld)++Pickups;
    bHeld=Gripped;
}
void AFactoryFoldingBench::BindJig(AFactoryPhysicsBody* Body,UPhysicsConstraintComponent* CarMount)
{
    JigBody=Body;JigMount=CarMount;
}
AFactoryPhysicsBody* AFactoryFoldingBench::DockSupport(const AFactoryPhysicsBody* Car) const
{
    if(!IsValid(Car)||!IsValid(JigBody)||UFactoryPhysicsConstraint::Broken(JigMount))return nullptr;
    UPrimitiveComponent *A=nullptr,*B=nullptr;FName BoneA,BoneB;
    JigMount->GetConstrainedComponents(A,BoneA,B,BoneB);
    return (A==JigBody->Body && B==Car->Body)||(B==JigBody->Body && A==Car->Body)?JigBody.Get():nullptr;
}
bool AFactoryFoldingBench::AlignedToJig(const FFactoryChaosPart& Part) const
{
    if(!IsValid(JigBody)||!Part.Rigid.IsValid()||Part.RowDatums.Num()!=4)return false;
    const FTransform Base=Part.Rigid->VisualPose(),Receiver=JigBody->VisualPose();
    const double LimitCm=.1*FMath::Min(FFactorySeatDatumInspection::LimitMm,Part.Settings.PositionMm);
    for(const auto& Point:Part.RowDatums)
        if(FVector::Dist(Base.TransformPosition(Point.Position),Receiver.TransformPosition(Point.Position))>LimitCm)return false;
    return true;
}
bool AFactoryFoldingBench::StartHinge(FFactoryChaosPart& Part)
{
    if(!Part.bMounted || UFactoryPhysicsConstraint::Broken(Part.Mount) || IsValid(Part.Grip) || Pickups!=1 || !BackVisual)return false;
    BaseBody=Part.Rigid.Get();
    const FTransform Base=BaseBody->VisualPose();
    const FTransform AtRest=FTransform(BackCenter)*Base;
    if(!BackVisual->GetComponentTransform().Equals(AtRest,.2))return false;
    FActorSpawnParameters Spawn;Spawn.Owner=this;Spawn.ObjectFlags|=RF_Transient;
    Spawn.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    BackBody=GetWorld()->SpawnActor<AFactoryPhysicsBody>(AFactoryPhysicsBody::StaticClass(),AtRest,Spawn);
    if(!BackBody)return false;
    // Splitting the locked compound at the hinge preserves the current pose,
    // rigid velocity field and total mass. No assembly motion is replayed.
    BackVisual->DetachFromComponent(FDetachmentTransformRules::KeepWorldTransform);
    BackBody->PartId=TEXT("접이식 후석 등받이");BackBody->Visual=BackVisual;
    BackBody->ConfigureBox(BackVisual->GetComponentTransform(),BackExtent,BackMassKg,true);
    BackBody->Body->SetPhysicsLinearVelocity(BaseBody->Body->GetPhysicsLinearVelocityAtPoint(AtRest.GetLocation()));
    BackBody->Body->SetPhysicsAngularVelocityInRadians(BaseBody->Body->GetPhysicsAngularVelocityInRadians());
    BaseBody->MassKg=TransportMassKg-BackMassKg;BaseBody->Body->SetMassOverrideInKg(NAME_None,BaseBody->MassKg,true);
    const FTransform Anchor(FRotationMatrix::MakeFromX(-Base.GetUnitAxis(EAxis::Y)).ToQuat(),Base.TransformPosition(Pivot));
    Hinge=AFactoryPhysicsBody::Connect(this,BackBody->Body,BaseBody->Body,Anchor,7000.,650.);
    if(!Hinge)return false;
    Hinge->SetAngularTwistLimit(ACM_Limited,110.);
    UE_LOG(LogTemp,Display,TEXT("FOLDING_BENCH_DEPLOY grip_released=1 pickups=%d mass_kg=%.3f"),Pickups,TransportMassKg);
    return true;
}
double AFactoryFoldingBench::AngleDegrees() const
{
    if(!IsValid(BackBody)||!IsValid(BaseBody))return 0.;
    const FVector Axis=BaseBody->VisualPose().InverseTransformVectorNoScale(BackBody->Body->GetForwardVector());
    return FMath::RadiansToDegrees(FMath::Atan2(Axis.Z,Axis.X));
}
bool AFactoryFoldingBench::IsLatched() const
{
    return IsValid(BaseBody)&&IsValid(BackBody)&&IsValid(Latch)&&!UFactoryPhysicsConstraint::Broken(Latch)
        && FMath::Abs(AngleDegrees()-OpenDeg)<=1. && Pickups==1 && Hold>=.5;
}
EFactoryModuleStep AFactoryFoldingBench::Deploy(FFactoryChaosPart& Part,double Dt,FString& Status)
{
    if(!BackBody && !StartHinge(Part)){Status=TEXT("후석 안착·단일 파지·등받이 힌지 인계 확인 실패");return EFactoryModuleStep::Failed;}
    if(!Part.bMounted || UFactoryPhysicsConstraint::Broken(Part.Mount) || IsValid(Part.Grip) ||
        UFactoryPhysicsConstraint::Broken(Latch?Latch.Get():Hinge.Get()))
    {Status=TEXT("후석 지그 또는 등받이 연결 이탈");return EFactoryModuleStep::Failed;}
    Elapsed+=Dt;
    const auto Pose=BaseBody->VisualPose();
    const FVector Axis=-Pose.GetUnitAxis(EAxis::Y);
    const double Deg=AngleDegrees();
    const double Rate=FVector::DotProduct(BackBody->Body->GetPhysicsAngularVelocityInRadians()-BaseBody->Body->GetPhysicsAngularVelocityInRadians(),Axis);
    Status=FString::Printf(TEXT("후석 등받이 %s · %.1f° / %.0f°"),Latch?TEXT("잠금 검사"):TEXT("전개"),Deg,OpenDeg);
    if(Latch)
    {
        Hold=FMath::Abs(Deg-OpenDeg)<=1. && FMath::Abs(Rate)<.05?Hold+Dt:0.;
        if(IsLatched())return EFactoryModuleStep::Complete;
    }
    else
    {
        const FVector Lever=BackBody->Body->GetCenterOfMass()-Pose.TransformPosition(Pivot);
        const double WeightMoment=FVector::DotProduct(FVector::CrossProduct(Lever,FVector(0,0,BackMassKg*GetWorld()->GetGravityZ())),Axis)*.0001;
        const double Target=FMath::Min(OpenDeg,Elapsed*24.);
        const double Nm=FMath::Clamp(155.*FMath::DegreesToRadians(Target-Deg)-35.*Rate-WeightMoment,-75.,75.);
        BackBody->Body->AddTorqueInRadians(Axis*(Nm*10000.));
        BaseBody->Body->AddTorqueInRadians(-Axis*(Nm*10000.));
        Settled=FMath::Abs(Deg-OpenDeg)<.45 && FMath::Abs(Rate)<.025?Settled+Dt:0.;
        if(Settled>=.25)
        {
            auto* Joint=Hinge.Get();AFactoryPhysicsBody::Release(Joint);Hinge=nullptr;
            Latch=AFactoryPhysicsBody::Connect(this,BackBody->Body,BaseBody->Body,FTransform(Pose.TransformPosition(Pivot)),7000.,650.);
            if(!Latch){Status=TEXT("후석 등받이 잠금 연결 생성 실패");return EFactoryModuleStep::Failed;}
        }
    }
    if(Elapsed>16.){Status+=TEXT(" · 제한 시간 내 잠금 실패 · 접촉 ")+BackBody->LastContact;return EFactoryModuleStep::Failed;}
    return EFactoryModuleStep::Running;
}
void AFactoryFoldingBench::Record(FJsonObject& Out) const
{
    Out.SetBoolField(TEXT("used_map_supply"),InletPose.IsSet() && ActorHasTag(TEXT("FactoryP2FoldedStock")));
    Out.SetNumberField(TEXT("observed_pickups"),Pickups);
    Out.SetNumberField(TEXT("folded_transport_mass_kg"),TransportMassKg);
    Out.SetNumberField(TEXT("backrest_mass_kg"),BackMassKg);
    if(IsValid(BaseBody)&&IsValid(JigBody))
    {
        const auto Base=BaseBody->VisualPose(),Receiver=JigBody->VisualPose();
        double Worst=0.;
        for(const FVector& Lug:Lugs)
        {
            Worst=FMath::Max(Worst,10.*FVector::Dist(Base.TransformPosition(Lug),Receiver.TransformPosition(Lug)));
        }
        Out.SetNumberField(TEXT("worst_jig_locator_error_mm"),Worst);
    }
    Out.SetNumberField(TEXT("backrest_angle_deg"),AngleDegrees());Out.SetNumberField(TEXT("backrest_target_deg"),OpenDeg);
    Out.SetNumberField(TEXT("motor_off_lock_hold_s"),Hold);Out.SetBoolField(TEXT("backrest_latched"),IsLatched());
}
void AFactoryFoldingBench::EndPlay(const EEndPlayReason::Type Reason)
{
    for(auto* Joint:{Hinge.Get(),Latch.Get()})if(IsValid(Joint))AFactoryPhysicsBody::Release(Joint);
    if(IsValid(BackBody))BackBody->Destroy();
    if(IsValid(Jig))Jig->Destroy();
    Super::EndPlay(Reason);
}

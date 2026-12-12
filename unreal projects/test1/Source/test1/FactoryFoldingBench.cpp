#include "FactoryFoldingBench.h"
#include "FactoryChaosSimulation.h"
#include "FactoryPhysicsBody.h"
#include "FactoryPhysicsConstraint.h"
#include "FactoryCollisionShape.h"
#include "StaticMeshResources.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "PhysicsEngine/BodySetup.h"
#include "EngineUtils.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace
{
// Centre of the lower upholstery seam in the scaled cushion frame. Both
// split backrests and the cushion were exported in the same donor coordinates.
const FVector Pivot(-18.8,0.,1.35);
constexpr double BackMassKg=9., TransportDeg=24., OpenDeg=102.;
// One physical upholstery size for all three donor meshes.
constexpr double UpholsteryScale=.78;
FTransform TransportHinge()
{
    return FTransform(FQuat(-FVector::RightVector,FMath::DegreesToRadians(TransportDeg)),Pivot);
}
constexpr double RailOffsetY=18.;
const FVector Lugs[]={{-15.,-RailOffsetY,-7.5},{-15.,RailOffsetY,-7.5},{5.,-RailOffsetY,-7.5},{5.,RailOffsetY,-7.5}};

bool AddMesh(AActor* Owner,USceneComponent* Parent,UStaticMesh* Asset,FVector Center,FVector Size,bool Metal=false)
{
    if(!Asset)return false;
    auto* C=NewObject<UStaticMeshComponent>(Owner,NAME_None,Owner->HasAnyFlags(RF_Transient)?RF_Transient:RF_Transactional);
    Owner->AddInstanceComponent(C);C->SetupAttachment(Parent);C->SetMobility(EComponentMobility::Movable);
    C->SetStaticMesh(Asset);C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    const auto Bounds=Asset->GetBoundingBox();
    const FVector Scale=Size/Bounds.GetSize().ComponentMax(FVector(.001));
    C->SetRelativeTransform(FTransform(FQuat::Identity,Center-Scale*Bounds.GetCenter(),Scale));
    if(Metal)if(auto* M=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/DigitalTwin/Camry/FullVehicleTest/Materials/M_FullVehicle_Dark")))
        C->SetMaterial(0,M);
    C->RegisterComponent();return true;
}
UStaticMesh* Upholstery(const TCHAR* Name)
{
    return LoadObject<UStaticMesh>(nullptr,*(FString(TEXT("/Game/DigitalTwin/Camry/ProcessModules/Meshes/RearSeat/SM_"))+Name+TEXT("_Seat")));
}
bool PlaceBacks(USceneComponent* Hinge,const FTransform& CushionPose)
{
    // Both halves share the donor vehicle coordinates. Fit the spine axis in
    // XZ using the actual vertices; the thickness, bolsters and split stay intact.
    TArray<UStaticMeshComponent*> Backs;
    TArray<FVector> Points;
    for(USceneComponent* Child:Hinge->GetAttachChildren())
        if(auto* Mesh=Cast<UStaticMeshComponent>(Child))
        {
            const auto LOD=UFactoryCollisionShape::ReadableLOD0(Mesh->GetStaticMesh());
            if(!LOD)return false;
            const auto& P=LOD->VertexBuffers.PositionVertexBuffer;
            for(uint32 I=0;I<P.GetNumVertices();++I)Points.Add(FVector(P.VertexPosition(I)));
            Backs.Add(Mesh);
        }
    if(Backs.Num()!=2||Points.IsEmpty())return false;
    FVector Mean=FVector::ZeroVector;
    for(const FVector& P:Points)Mean+=P;
    Mean/=Points.Num();
    double XZ=0.,XX=0.,ZZ=0.;
    for(const FVector& P:Points){const FVector D=P-Mean;XZ+=D.X*D.Z;XX+=D.X*D.X;ZZ+=D.Z*D.Z;}
    const FQuat Flat(FVector::RightVector,.5*FMath::Atan2(2.*XZ,XX-ZZ));
    // Choose the principal direction pointing from the hinge to the headrest.
    const FQuat IntoFrame=Flat.RotateVector(FVector::UpVector).X<0. ? FQuat(FVector::RightVector,PI)*Flat : Flat;
    const FVector SeamInDonor=CushionPose.InverseTransformPosition(Pivot);
    const FVector Offset=-IntoFrame.RotateVector(SeamInDonor)*UpholsteryScale;
    for(auto* Mesh:Backs)Mesh->SetRelativeTransform(FTransform(IntoFrame,Offset,FVector(UpholsteryScale)));
    return true;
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
        if(!AddMesh(Jig,Jig->GetRootComponent(),Cube,FVector(-5,Side*RailOffsetY,-11.08),FVector(26,4,7),true))return Fail();
    if(!Bench->PrepareFoldedStock())return Fail();
    return Bench;
}

bool AFactoryFoldingBench::PrepareFoldedStock()
{
    auto* Cube=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube"));
    auto* Base=GetRootComponent();
    auto* Cushion=Upholstery(TEXT("Seat_Rear_Cushion"));
    if(!Cushion)return false;
    if(!BackVisual)
    {
        if(!AddMesh(this,Base,Cushion,FVector::ZeroVector,Cushion->GetBoundingBox().GetSize()*UpholsteryScale))return false;
        for(double Side:{-1.,1.})
            if(!AddMesh(this,Base,Cube,FVector(0,Side*56.25,0),FVector(44,1.5,15),true))return false;
        if(!AddMesh(this,Base,Cube,FVector(0,0,-6.5),FVector(44,112,2),true))return false;
        BackVisual=NewObject<USceneComponent>(this,NAME_None,HasAnyFlags(RF_Transient)?RF_Transient:RF_Transactional);
        AddInstanceComponent(BackVisual);BackVisual->SetMobility(EComponentMobility::Movable);
        BackVisual->SetupAttachment(Base);BackVisual->RegisterComponent();
        for(auto* Name:{TEXT("Seat_Rear_Back_L"),TEXT("Seat_Rear_Back_R")})
        {
            auto* Asset=Upholstery(Name);
            if(!Asset||!AddMesh(this,BackVisual,Asset,FVector::ZeroVector,Asset->GetBoundingBox().GetSize()*UpholsteryScale))return false;
        }
    }
    const auto Bounds=Cushion->GetBoundingBox();
    const FTransform CushionPose(FQuat::Identity,FVector(0,0,-5.5+Bounds.GetExtent().Z*UpholsteryScale)-
        Bounds.GetCenter()*UpholsteryScale,FVector(UpholsteryScale));
    for(USceneComponent* C:Base->GetAttachChildren())if(auto* Mesh=Cast<UStaticMeshComponent>(C);Mesh&&Mesh->GetStaticMesh()==Cushion)
        Mesh->SetRelativeTransform(CushionPose);
    BackVisual->SetRelativeTransform(TransportHinge());
    return PlaceBacks(BackVisual,CushionPose);
}
void AFactoryFoldingBench::PostRegisterAllComponents()
{
    Super::PostRegisterAllComponents();
    if(BackVisual && !BaseBody && !InletPose.IsSet() && ActorHasTag(TEXT("FactoryP2FoldedStock")))PrepareFoldedStock();
}
void AFactoryFoldingBench::ReturnSupply(bool Shipped)
{
    if(!InletPose.IsSet()){Destroy();return;}
    for(auto* Joint:{Hinge.Get(),Latch.Get()})if(IsValid(Joint))AFactoryPhysicsBody::Release(Joint);
    Hinge=Latch=nullptr;
    if(IsValid(BackBody)){BackBody->Visual.Reset();BackBody->Destroy();}
    if(IsValid(Jig))Jig->Destroy();
    BackBody=BaseBody=JigBody=nullptr;Jig=nullptr;JigMount=nullptr;
    if(BackVisual)
    {
        BackVisual->AttachToComponent(GetRootComponent(),FAttachmentTransformRules::KeepRelativeTransform);
        BackVisual->SetRelativeTransform(TransportHinge());
    }
    DetachFromActor(FDetachmentTransformRules::KeepWorldTransform);
    SetActorTransform(InletPose.GetValue());SetActorHiddenInGame(Shipped);
    VehicleFrame=nullptr;Elapsed=Settled=Hold=HingeIntegral=0.;FoldedGeometry.Invalidate();ReplaceUninstalledStock();InletPose.Reset();
}
void AFactoryFoldingBench::AppendDatums(TArray<FFactorySeatMountPoint>& Out)
{
    for(int32 I=0;I<UE_ARRAY_COUNT(Lugs);++I)Out.Add({3001+I,Lugs[I]});
}
void AFactoryFoldingBench::SampleGrip(bool Gripped)
{
    if(Gripped&&!bHeld)++Pickups;
    if(Gripped && BackVisual && !BackBody)
    {
        const FVector Spine=BackVisual->GetRelativeTransform().GetUnitAxis(EAxis::X);
        const double Angle=FMath::RadiansToDegrees(FMath::Atan2(Spine.Z,Spine.X));
        if(!TransportAngles.IsSet())TransportAngles=FVector2D(Angle,Angle);
        else {TransportAngles->X=FMath::Min(TransportAngles->X,Angle);TransportAngles->Y=FMath::Max(TransportAngles->Y,Angle);}
    }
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
bool AFactoryFoldingBench::PrepareDeploymentShapes(const FFactoryChaosPart& Part)
{
    if (!BackVisual || !Part.Rigid.IsValid()) return false;
    FActorSpawnParameters Spawn;
    Spawn.Owner = this;
    Spawn.ObjectFlags |= RF_Transient;
    Spawn.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    auto* Probe = GetWorld()->SpawnActor<AFactoryPhysicsBody>(Spawn);
    if (!Probe) return false;
    auto* Shape = CastChecked<UFactoryCollisionShape>(Probe->Body);
    const FBox Bounds = AFactoryPhysicsBody::VisibleBounds(BackVisual);
    const FVector Origin = Part.Rigid->ShapeInVisual.GetLocation();
    // Only direct mesh children belong to the base. The non-mesh backrest
    // hinge and its children are a separate body when the locking pin opens.
    const bool Ready = Shape->UseComponentHulls(BackVisual, Bounds)
        && Shape->UseComponentHulls(GetRootComponent(), FBox(Origin - FVector(1.), Origin + FVector(1.)));
    Probe->Destroy();
    return Ready;
}
bool AFactoryFoldingBench::StartHinge(FFactoryChaosPart& Part)
{
    if(!Part.bMounted || UFactoryPhysicsConstraint::Broken(Part.Mount) || IsValid(Part.Grip) || Pickups!=1 || !BackVisual)return false;
    BaseBody=Part.Rigid.Get();
    FoldedGeometry=BaseBody->Body->GetBodySetup()->BodySetupGuid;
    const FTransform Base=BaseBody->VisualPose();
    const FTransform AtRest=TransportHinge()*Base;
    if(!BackVisual->GetComponentTransform().Equals(AtRest,.2))return false;
    FActorSpawnParameters Spawn;Spawn.Owner=this;Spawn.ObjectFlags|=RF_Transient;
    Spawn.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    BackBody=GetWorld()->SpawnActor<AFactoryPhysicsBody>(AFactoryPhysicsBody::StaticClass(),AtRest,Spawn);
    if(!BackBody)return false;
    // Splitting the locked compound at the hinge preserves the current pose,
    // rigid velocity field and total mass. No assembly motion is replayed.
    BackVisual->DetachFromComponent(FDetachmentTransformRules::KeepWorldTransform);
    BackBody->PartId=TEXT("접이식 후석 등받이");BackBody->Visual=BackVisual;
    const FBox BackBounds=AFactoryPhysicsBody::VisibleBounds(BackVisual);
    BackBody->ShapeInVisual=FTransform(BackBounds.GetCenter());
    BackBody->ConfigureBox(BackBody->ShapeInVisual*AtRest,BackBounds.GetExtent(),BackMassKg,false);
    if(!CastChecked<UFactoryCollisionShape>(BackBody->Body)->UseComponentHulls(BackVisual,BackBounds))return false;
    BackBody->EnableDynamics(true);
    BackBody->Body->SetPhysicsLinearVelocity(BaseBody->Body->GetPhysicsLinearVelocityAtPoint(BackBody->Body->GetCenterOfMass()));
    BackBody->Body->SetPhysicsAngularVelocityInRadians(BaseBody->Body->GetPhysicsAngularVelocityInRadians());
    // Remove the two deployed hulls from the locked compound. Keep the same
    // carriage origin and rebind the four-lug mount before the next solver step.
    const FVector Origin=BaseBody->ShapeInVisual.GetLocation();
    if(!CastChecked<UFactoryCollisionShape>(BaseBody->Body)->UseComponentHulls(GetRootComponent(),FBox(Origin-FVector(1.),Origin+FVector(1.))))return false;
    BaseBody->MassKg=TransportMassKg-BackMassKg;BaseBody->Body->SetMassOverrideInKg(NAME_None,BaseBody->MassKg,true);
    Part.Mount->SetConstrainedComponents(BaseBody->Body,NAME_None,JigBody->Body,NAME_None);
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
        const double Target=FMath::Min(OpenDeg,TransportDeg+Elapsed*24.);
        const double TargetRate=Target<OpenDeg?FMath::DegreesToRadians(24.):0.;
        const double Error=FMath::DegreesToRadians(Target-Deg);
        const FVector AxisInMass=BackBody->Body->GetBodyInstance()->GetMassSpaceToWorldSpace().InverseTransformVectorNoScale(Axis);
        const double Inertia=FMath::Max(.05,.0001*(FVector::DotProduct(AxisInMass*AxisInMass,BackBody->Body->GetInertiaTensor())+
            BackMassKg*FVector::CrossProduct(Lever,Axis).SizeSquared()));
        // Discrete, critically damped torque control at the measured control
        // interval. Use the inertia of the two actual backrest hulls about the hinge.
        constexpr double Omega=8.;
        const double P=Inertia*Omega*Omega,D=2.*Inertia*Omega;
        const double Den=1.+Dt*(D+P*Dt)/Inertia;
        if(Target==OpenDeg && FMath::Abs(Error)<.12)HingeIntegral=FMath::Clamp(HingeIntegral+Error*Dt,-.20,.20);
        const double Nm=FMath::Clamp((P*(Error-Dt*Rate)+D*(TargetRate-Rate)+P*2.*HingeIntegral)/Den-WeightMoment,-75.,75.);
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
    if(Elapsed>16.){Status+=FString::Printf(TEXT(" · 제한 시간 내 잠금 실패 · 속도 %.2f°/s · 접촉 %s"),FMath::RadiansToDegrees(Rate),*BackBody->LastContact);return EFactoryModuleStep::Failed;}
    return EFactoryModuleStep::Running;
}
void AFactoryFoldingBench::Record(FJsonObject& Out) const
{
    Out.SetBoolField(TEXT("used_map_supply"),InletPose.IsSet() && ActorHasTag(TEXT("FactoryP2FoldedStock")));
    Out.SetNumberField(TEXT("observed_pickups"),Pickups);
    Out.SetNumberField(TEXT("folded_transport_mass_kg"),TransportMassKg);
    Out.SetNumberField(TEXT("backrest_mass_kg"),BackMassKg);
    Out.SetNumberField(TEXT("transport_backrest_deg"),TransportDeg);
    Out.SetNumberField(TEXT("upholstery_uniform_scale"),UpholsteryScale);
    if(TransportAngles.IsSet())
    {
        Out.SetNumberField(TEXT("measured_transport_min_deg"),TransportAngles->X);
        Out.SetNumberField(TEXT("measured_transport_max_deg"),TransportAngles->Y);
    }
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

#include "FactoryPhysicsBody.h"
#include "FactoryWristCamera.h"
#include "FactoryFoldingBench.h"
#include "FactoryPhysicsConstraint.h"
#include "FactoryCollisionShape.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "VehicleProcessTest.h"
#include "EngineUtils.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "PhysicalMaterials/PhysicalMaterial.h"

AFactoryPhysicsBody::AFactoryPhysicsBody()
{
    PrimaryActorTick.bCanEverTick=true;PrimaryActorTick.TickGroup=TG_PostPhysics;
    Body=CreateDefaultSubobject<UFactoryCollisionShape>(TEXT("ChaosBody"));SetRootComponent(Body);
    Body->SetMobility(EComponentMobility::Movable);Body->SetCollisionProfileName(TEXT("PhysicsActor"));
    Body->SetCollisionResponseToChannel(ECC_Visibility,ECR_Ignore);
    Body->SetCollisionResponseToChannel(ECC_Camera,ECR_Ignore);
    Body->SetLinearDamping(.02f);Body->SetAngularDamping(.05f);
    Body->BodyInstance.bUseCCD=true;
    Body->SetNotifyRigidBodyCollision(true);Body->OnComponentHit.AddDynamic(this,&AFactoryPhysicsBody::Contact);
    Body->BodyInstance.SetPositionSolverIterationCount(16);
    Body->BodyInstance.SetVelocitySolverIterationCount(8);
    Tags.Add(TEXT("FactoryPhysicsProxy"));
}
void AFactoryPhysicsBody::Contact(UPrimitiveComponent*,AActor* Other,UPrimitiveComponent* OtherComponent,FVector Impulse,const FHitResult& Hit)
{
    const auto* Rigid=Cast<AFactoryPhysicsBody>(Other);
    LastContact=Rigid?Rigid->PartId:Other?Other->GetName()+TEXT("/")+(OtherComponent?OtherComponent->GetName():FString()):TEXT("world");
    LastImpulseNs=Impulse/100;
    LastContactWorldCm=Hit.ImpactPoint;
    LastContactNormalWorld=Hit.ImpactNormal;
    LastContactTimeSeconds=GetWorld()->GetTimeSeconds();
    BlockingContact.Broadcast(*this,Other,OtherComponent);
}
FBox AFactoryPhysicsBody::VisibleBounds(USceneComponent* Root)
{
    FBox Bounds(ForceInit);if(!Root)return Bounds;
    TArray<USceneComponent*> Descendants;Root->GetChildrenComponents(true,Descendants);Descendants.Add(Root);
    for(auto* C:Descendants)if(auto* M=Cast<UStaticMeshComponent>(C))
        if(M->GetStaticMesh()&&M->IsVisible()&&!M->bHiddenInGame)
            Bounds+=M->GetStaticMesh()->GetBoundingBox().TransformBy(M->GetComponentTransform().ToMatrixWithScale()*Root->GetComponentTransform().ToInverseMatrixWithScale());
    return Bounds;
}
void AFactoryPhysicsBody::ConfigureBox(const FTransform& Pose,FVector Extent,double Mass,bool Simulate)
{
    SurveyedLandmarks.Reset();NextLandmarkRay=0;
    // The station reads blocking contacts via OnComponentHit and explicitly
    // probes each sensor. No logic subscribes to trigger-overlap events on
    // this body. Updating trigger lists per convex hull dominated frame time.
    Body->SetGenerateOverlapEvents(false);
    // UE 5.8 ignores per-body counts unless this override is enabled.
    // Configure at runtime too, so Live Coding does not depend on an old CDO.
    Body->BodyInstance.SetOverrideIterationCounts(true);
    Body->BodyInstance.SetProjectionSolverIterationCount(0);
    Body->SetSimulatePhysics(false);SetActorTransform(Pose,false,nullptr,ETeleportType::TeleportPhysics);
    Body->SetBoxExtent(Extent.ComponentMax(FVector(.5)));MassKg=Mass;
    Material=NewObject<UPhysicalMaterial>(this);Material->Friction=.65f;Material->Restitution=.05f;
    Body->SetPhysMaterialOverride(Material);Body->SetMassOverrideInKg(NAME_None,Mass,true);
    EnableDynamics(Simulate);
}
bool AFactoryPhysicsBody::Configure(USceneComponent* Root,const FString& Id,double Mass,const FBox& Bounds)
{
    if(!Root||!Bounds.IsValid||!FMath::IsFinite(Mass)||Mass<=0)return false;
    Visual=Root;PartId=Id;ShapeInVisual=FTransform(Bounds.GetCenter());
    TArray<USceneComponent*> Descendants;Root->GetChildrenComponents(true,Descendants);Descendants.Add(Root);
    for(auto* C:Descendants)if(auto* P=Cast<UPrimitiveComponent>(C))
    {
        OriginalCollision.Add(P,{P->GetCollisionEnabled(),P->GetCollisionResponseToChannel(FactoryOptics::TraceChannel)});
        P->SetSimulatePhysics(false);P->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
        P->SetCollisionResponseToChannel(FactoryOptics::TraceChannel,ECR_Ignore);
    }
    ConfigureBox(ShapeInVisual*Root->GetComponentTransform(),Bounds.GetExtent(),Mass,false);
    if(Id==AFactoryFoldingBench::PartId)
    {
        // The two hinged backs tilt above the carrier. Preserve the empty
        // space between the upholstery and the clamp rail.
        if(!CastChecked<UFactoryCollisionShape>(Body)->UseComponentHulls(Root,Bounds,true))return false;
        Body->SetMassOverrideInKg(NAME_None,Mass,true);return true;
    }
    const bool Shell=Id.StartsWith(TEXT("vehicle_"));
    const bool Part=Id.StartsWith(TEXT("part_"));
    const bool Module=Id.StartsWith(TEXT("module:"));
    if(Shell||Part||Module)
    {
        // Restrict shell geometry to the Body_* BOM. The vehicle actor owns
        // preview doors, while seats/glass/wheels must remain separate bodies.
        TArray<USceneComponent*> ShellRoots;
        TArray<USceneComponent*> ReferenceRoots;
        if(Shell)
        {
            for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)
                if(It->VehicleFrame==Root->GetOwner())
                {
                    const FString ModuleId=It->ModuleId.ToString();
                    if(ModuleId.StartsWith(TEXT("Body_")))ShellRoots.Add(It->GetRootComponent());
                    else if(ModuleId==TEXT("Windshield")||ModuleId==TEXT("RearGlass")||
                        ModuleId.StartsWith(TEXT("Seat_Rear_Bolster_")))ReferenceRoots.Add(It->GetRootComponent());
                }
        }
        const bool Wheel=Id.StartsWith(TEXT("part_wheel_")),Door=Id.StartsWith(TEXT("part_door_"));
        const bool Glass=Id.Contains(TEXT("Windshield"))||Id.Contains(TEXT("Glass"));
        const bool Seat=Id.StartsWith(TEXT("module:Seat_")),Axle=Id.Contains(TEXT("RunningGear_"));
        const bool SeatFixture=Id==TEXT("module:Seat_Rear_Fixtures");
        const bool Bolster=Id.StartsWith(TEXT("module:Seat_Rear_Bolster_"));
        const bool InteriorTrim=Id.Contains(TEXT("InteriorFixed_Review"));
        EFactorySurfaceProfile Profile=EFactorySurfaceProfile::Uniform;
        double CellCm=20.;
        if(Shell||InteriorTrim) {Profile=EFactorySurfaceProfile::BodyShell;CellCm=18.;}
        else if(SeatFixture||Bolster)
        {
            Profile=EFactorySurfaceProfile::RearSeatPort;CellCm=8.;
            const auto* ModuleActor=Cast<AVehicleProcessModule>(Root->GetOwner());
            if(!ModuleActor||!ModuleActor->VehicleFrame)return false;
            for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)
            {
                if(It->VehicleFrame!=ModuleActor->VehicleFrame)continue;
                const FString Peer=It->ModuleId.ToString();
                if((SeatFixture&&Peer.StartsWith(TEXT("Seat_Rear_Bolster_")))||(Bolster&&Peer==TEXT("Seat_Rear_Fixtures")))
                    ReferenceRoots.Add(It->GetRootComponent());
            }
            if(ReferenceRoots.IsEmpty())return false;
        }
        else if(Wheel) {Profile=EFactorySurfaceProfile::Wheel;CellCm=4.;}
        else if(Axle) {Profile=EFactorySurfaceProfile::Axle;CellCm=14.;}
        else if(Id==TEXT("module:TrunkLid")) {Profile=EFactorySurfaceProfile::TrunkGlazingReturn;CellCm=20.;}
        else if(Door)CellCm=7.;
        // The rear glass CAD clearance to the shelf is only 2.16 mm. Its
        // sampled plane span at 10 cm is 1.53 mm (2.33 mm at 14 cm).
        else if(Glass)CellCm=Id.Contains(TEXT("RearGlass"))?10.:14.;
        else if(Seat||Id.Contains(TEXT("CenterConsole"))||Id.Contains(TEXT("Cockpit")))CellCm=8.;
        else if(Id.Contains(TEXT("ExhaustSystem"))||Id.Contains(TEXT("Bumper_")))CellCm=12.;
        // Installed BOM travels on the slow vehicle carrier. CCD on the moving
        // arms and incoming parts still sweeps against these blocking colliders.
        if(Module&&!Seat&&!Glass)Body->SetUseCCD(false);
        auto* Shape=CastChecked<UFactoryCollisionShape>(Body);
        const double SkinCm=Wheel||Door||Glass||Axle||Id.Contains(TEXT("ExhaustSystem"))?.01:.02;
        FBox CushionInterface(ForceInit);
        if(Id==TEXT("module:Seat_Rear_Cushion"))CushionInterface=Bounds;
        else if(Shell||Bolster||Id==TEXT("module:FuelSystem"))
        {
            const auto* OwnerModule=Cast<AVehicleProcessModule>(Root->GetOwner());
            const AActor* Frame=Shell?Root->GetOwner():(OwnerModule?OwnerModule->VehicleFrame.Get():nullptr);
            const FTransform PeerMount=Frame && OwnerModule && OwnerModule->bHasReferencePose?
                OwnerModule->ReferencePoseInVehicle*Frame->GetActorTransform():Root->GetComponentTransform();
            for(TActorIterator<AVehicleProcessModule> It(GetWorld());Frame&&It;++It)
            {
                if(It->VehicleFrame!=Frame||It->ModuleId!=TEXT("Seat_Rear_Cushion"))continue;
                const FTransform Installed=It->bHasReferencePose?It->ReferencePoseInVehicle*Frame->GetActorTransform():It->GetActorTransform();
                const FBox SeatBounds=VisibleBounds(It->GetRootComponent());
                if(SeatBounds.IsValid)
                    CushionInterface=SeatBounds.TransformBy(Installed.ToMatrixWithScale()*PeerMount.ToInverseMatrixWithScale()).ExpandBy(2.);
                break;
            }
        }
        if(!Shape->UseSurfaceSections(Root,Bounds,CellCm,true,SkinCm,Shell?&ShellRoots:nullptr,Profile,
            ReferenceRoots.IsEmpty()?nullptr:&ReferenceRoots,CushionInterface))
        {
            UE_LOG(LogTemp,Error,TEXT("CHAOS_MESH_PROXY_FAILED part=%s"),*Id);
            return false;
        }
        Body->SetMassOverrideInKg(NAME_None,Mass,true);
    }
    return true;
}
FTransform AFactoryPhysicsBody::VisualPose() const {return ShapeInVisual.Inverse()*Body->GetComponentTransform();}
void AFactoryPhysicsBody::SyncVisual()
{
    if(!Visual.IsValid())return;
    const auto Pose=VisualPose();
    // Compare against the last published pose, never against the last tick.
    // Bound the displacement of every render vertex, including rotation
    // about a remote CAD origin. Physics, contacts and sensors still sample
    // the actual body. Avoid touching the whole hierarchy for solver noise.
    const FTransform& Last=Visual->GetComponentTransform();
    if(Last.Equals(Pose,0.))return;
    constexpr double MaxVisualTravelCm=.0001;
    const double Travel=FVector::Dist(Last.GetLocation(),Pose.GetLocation());
    if(Travel<MaxVisualTravelCm && Last.GetScale3D().Equals(Pose.GetScale3D(),0.))
    {
        const FQuat& A=Last.GetRotation();
        const FQuat& B=Pose.GetRotation();
        const double Radius=ShapeInVisual.GetLocation().Size()+Body->GetScaledBoxExtent().Size();
        const double RotationChord=FMath::Min((A-B).Size(),(A+B).Size());
        if(Travel+2.*Radius*RotationChord<MaxVisualTravelCm)return;
    }
    Visual->SetWorldTransform(Pose,false,nullptr,ETeleportType::TeleportPhysics);
}
void AFactoryPhysicsBody::EnableDynamics(bool Enable)
{Body->SetSimulatePhysics(Enable);if(Enable){Body->WakeAllRigidBodies();Body->SetEnableGravity(true);}}
AFactoryPhysicsBody* AFactoryPhysicsBody::MakeReplacement(const FTransform& Inlet)
{
    auto* Geometry=Body->GetBodySetup();
    if(!Geometry || !Visual.IsValid())return nullptr;
    FActorSpawnParameters Spawn;Spawn.Owner=GetOwner();Spawn.ObjectFlags|=RF_Transient;
    Spawn.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    auto* Next=GetWorld()->SpawnActor<AFactoryPhysicsBody>(Spawn);
    if(!Next)return nullptr;
    Next->PartId=PartId;Next->ShapeInVisual=ShapeInVisual;
    Next->ConfigureBox(ShapeInVisual*Inlet,Body->GetUnscaledBoxExtent(),MassKg,false);
    Next->Material=Material;Next->Body->SetPhysMaterialOverride(Material);
    CastChecked<UFactoryCollisionShape>(Next->Body)->UseCookedProductShape(Geometry);
    Next->Body->SetUseCCD(Body->BodyInstance.bUseCCD);
    Next->Body->SetMassOverrideInKg(NAME_None,MassKg,true);Next->EnableDynamics(true);
    return Next;
}
void AFactoryPhysicsBody::TransferVisualTo(AFactoryPhysicsBody& Replacement)
{
    Replacement.OriginalCollision=MoveTemp(OriginalCollision);
    Replacement.Visual=Visual;Visual.Reset();
    Replacement.SyncVisual();
}

void AFactoryPhysicsBody::ResetPose(const FTransform& Pose)
{
    Body->SetWorldTransform(ShapeInVisual*Pose,false,nullptr,ETeleportType::TeleportPhysics);
    Body->SetPhysicsLinearVelocity(FVector::ZeroVector);Body->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);SyncVisual();
}
bool AFactoryPhysicsBody::HasFiniteState() const
{return Body->GetComponentTransform().IsValid()&&!Body->GetPhysicsLinearVelocity().ContainsNaN()&&!Body->GetPhysicsAngularVelocityInRadians().ContainsNaN();}
bool AFactoryPhysicsBody::InCaptureRegion(const FTransform& ContactInPart,const FTransform& OtherWorld,double PositionCm,double AngleDegrees) const
{
    // Use the solver body's pose, never the supplied measurement or its render follower.
    const auto Actual=ContactInPart*VisualPose();
    return FVector::Distance(Actual.GetLocation(),OtherWorld.GetLocation())<=PositionCm
        &&Actual.GetRotation().AngularDistance(OtherWorld.GetRotation())<=FMath::DegreesToRadians(AngleDegrees);
}
void AFactoryPhysicsBody::Tick(float Dt){Super::Tick(Dt);SyncVisual();}
void AFactoryPhysicsBody::EndPlay(const EEndPlayReason::Type Reason)
{
    for(auto& Pair:OriginalCollision)if(Pair.Key.IsValid())
    {
        Pair.Key->SetCollisionEnabled(Pair.Value.Enabled);
        Pair.Key->SetCollisionResponseToChannel(FactoryOptics::TraceChannel,Pair.Value.Optical);
    }
    Super::EndPlay(Reason);
}
UPhysicsConstraintComponent* AFactoryPhysicsBody::Connect(AActor* Owner,UPrimitiveComponent* A,UPrimitiveComponent* B,const FTransform& Anchor,double Force,double Torque)
{
    if(!Owner||!A)return nullptr;
    auto* J=NewObject<UFactoryPhysicsConstraint>(Owner,NAME_None,RF_Transient);Owner->AddInstanceComponent(J);
    FTransform PhysicalAnchor=Anchor;PhysicalAnchor.RemoveScaling();
    J->SetWorldTransform(PhysicalAnchor);J->RegisterComponent();J->SetDisableCollision(true);J->SetProjectionEnabled(false);
    J->ConstraintInstance.DisableMassConditioning();J->ConstraintInstance.DisableParentDominates();
    J->ConstraintInstance.SetShockPropagationParams(false,0);
    J->SetLinearXLimit(LCM_Locked,0);J->SetLinearYLimit(LCM_Locked,0);J->SetLinearZLimit(LCM_Locked,0);
    J->SetAngularSwing1Limit(ACM_Locked,0);J->SetAngularSwing2Limit(ACM_Locked,0);J->SetAngularTwistLimit(ACM_Locked,0);
    if(Force>0)J->SetLinearBreakable(true,Force*100); // N -> kg cm/s²
    if(Torque>0)J->SetAngularBreakable(true,Torque*10000); // Nm -> kg cm²/s²
    J->SetConstrainedComponents(A,NAME_None,B,NAME_None);return J;
}
void AFactoryPhysicsBody::Release(UPhysicsConstraintComponent*& Joint)
{if(IsValid(Joint)){Joint->BreakConstraint();Joint->DestroyComponent();}Joint=nullptr;}

#include "FactoryAssemblyEquipment.h"
#include "FactoryRuntime.h"
#include "RobotArm.h"
#include "FactoryWristCamera.h"
#include "WheelGripperGeometry.h"
#include "DoorGripperGeometry.h"
#include "Engine/World.h"
#include "EngineUtils.h"

bool AFactoryAssemblyEquipment::IsAssemblyType(const FString& Id)
{return Id==TEXT("assembly_wheel_left")||Id==TEXT("assembly_wheel_right")||Id==TEXT("assembly_door");}

void AFactoryAssemblyEquipment::Configure(const FFactoryLayoutItem& Item,UStaticMesh*)
{
    Super::Configure(Item,nullptr);
    auto* Runtime=Cast<AFactoryRuntime>(GetOwner());
    const auto* Data=Runtime?Runtime->AssemblyCalibration(Item.EffectiveTypeId()):nullptr;
    if(!Data){ReleaseOwnedArm();return;}
    const FName RuntimeTag=Runtime->AssemblyRuntimeTag();
    const FName ItemTag(*(TEXT("FactoryItem.")+Item.Id));
    TArray<ARobotArm*> Matches;
    for(TActorIterator<ARobotArm> It(GetWorld());It;++It)
        if(It->GetOwner()==this||It->GetAttachParentActor()==this||
            (It->ActorHasTag(RuntimeTag)&&It->ActorHasTag(ItemTag)))Matches.Add(*It);
    ARobotArm* Keep=IsValid(Arm)&&Matches.Contains(Arm.Get())?Arm.Get():(Matches.IsEmpty()?nullptr:Matches[0]);
    for(auto* Other:Matches)if(Other!=Keep)Other->Destroy();
    Arm=Keep;
    if(!IsValid(Arm))
    {
        FActorSpawnParameters P;P.Owner=this;P.ObjectFlags|=RF_Transient;
        P.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        Arm=GetWorld()->SpawnActor<ARobotArm>(ARobotArm::StaticClass(),Item.Transform(),P);
    }
    if(!IsValid(Arm))return;
    Arm->SetOwner(this);Arm->Tags.AddUnique(RuntimeTag);Arm->Tags.AddUnique(ItemTag);
    Arm->Halt();Data->Apply(*Arm);
    if(Item.EffectiveTypeId()==TEXT("assembly_wheel_left")||Item.EffectiveTypeId()==TEXT("assembly_wheel_right"))WheelGripperGeometry::Configure(*Arm);
    if(Item.EffectiveTypeId()==TEXT("assembly_door"))DoorGripperGeometry::Configure(*Arm);
    // Recess the dome between pads, on the part-facing edge of each 44 cm tool plate.
    Arm->WristCamera->LensInWristCm=Arm->ToolInLastJointCm.TransformPositionNoScale(FVector(0,19.5,4.5));
    Arm->WristCamera->SetRelativeLocation(Arm->WristCamera->LensInWristCm);
    Arm->AttachToActor(this,FAttachmentTransformRules::KeepWorldTransform);
    Arm->SetActorTransform(Item.Transform());Arm->SetActorHiddenInGame(false);
#if WITH_EDITOR
    Arm->SetIsTemporarilyHiddenInEditor(false);
#endif
    Arm->SetActorTickEnabled(false);Arm->InitializeArm();
}
void AFactoryAssemblyEquipment::ReleaseOwnedArm()
{
    if(!GetWorld())return;
    TArray<ARobotArm*> Owned;
    for(TActorIterator<ARobotArm> It(GetWorld());It;++It)
        if(It->GetOwner()==this||It->GetAttachParentActor()==this)Owned.Add(*It);
    Arm=nullptr;
    for(auto* A:Owned){A->Halt();A->Destroy();}
}
void AFactoryAssemblyEquipment::Destroyed()
{
    if(!HasAnyFlags(RF_NewerVersionExists))ReleaseOwnedArm();
    Super::Destroyed();
}
void AFactoryAssemblyEquipment::EndPlay(const EEndPlayReason::Type Reason)
{
    if(!HasAnyFlags(RF_NewerVersionExists))ReleaseOwnedArm();
    Super::EndPlay(Reason);
}

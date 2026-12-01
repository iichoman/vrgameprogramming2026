#include "FactoryFrontSeatAttachments.h"
#include "VehicleProcessTest.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"

namespace
{
UStaticMesh* LoadPatchAsset(const TCHAR* Name)
{
    const FString Path=FString::Printf(TEXT("/Game/DigitalTwin/Camry/ProcessModules/Meshes/FrontSeatAttachments/%s.%s"),Name,Name);
    return LoadObject<UStaticMesh>(nullptr,*Path);
}
}

bool FFactoryFrontSeatAttachments::Build(AActor* VehicleFrame,FString& Error)
{
    Reset();
    if(!IsValid(VehicleFrame)){Error=TEXT("앞시트 고정 패치의 차체 기준 누락");return false;}
    AVehicleProcessModule* Seats[2]={nullptr,nullptr};
    UStaticMeshComponent* Original=nullptr;
    for(TActorIterator<AVehicleProcessModule> It(VehicleFrame->GetWorld());It;++It)
    {
        if(It->VehicleFrame!=VehicleFrame)continue;
        if(It->ModuleId==TEXT("Seat_Front_L"))Seats[0]=*It;
        else if(It->ModuleId==TEXT("Seat_Front_R"))Seats[1]=*It;
        else if(It->ModuleId==TEXT("Body_InterfaceReview"))
        {
            TInlineComponentArray<UStaticMeshComponent*> Meshes(*It);
            for(auto* Mesh:Meshes)
                if(Mesh->GetStaticMesh()&&Mesh->GetStaticMesh()->GetName()==TEXT("SM_CamryFull_Body_InterfaceReview_MetalDark_01"))
                    Original=Mesh;
        }
    }
    // Resolve the complete replacement before altering a single component.
    auto* Remainder=LoadPatchAsset(TEXT("SM_Body_InterfaceReview_Remainder_Dark"));
    UStaticMesh* Patches[2]={LoadPatchAsset(TEXT("SM_Seat_Front_Attachment_L_Dark")),LoadPatchAsset(TEXT("SM_Seat_Front_Attachment_R_Dark"))};
    if(!Original||!Seats[0]||!Seats[1]||!Remainder||!Patches[0]||!Patches[1])
    {Error=TEXT("앞시트 레일 결합 형상 또는 원본 모듈 누락");return false;}
    auto* BodyModule=CastChecked<AVehicleProcessModule>(Original->GetOwner());
    auto FileFrame=[VehicleFrame](const AVehicleProcessModule& Module)
    {
        // Legacy process maps may store only the assembled actor transforms.
        const FTransform Mounted=Module.bHasReferencePose?Module.ReferencePoseInVehicle:
            Module.GetActorTransform().GetRelativeTransform(VehicleFrame->GetActorTransform());
        return FTransform(Module.MeshOffsetCm)*Mounted;
    };
    const FTransform BodyFileFrame=FileFrame(*BodyModule);
    for(const auto* Seat:Seats)
    {
        const FTransform SeatFileFrame=FileFrame(*Seat);
        const bool Aligned=FVector::Distance(BodyFileFrame.GetTranslation(),SeatFileFrame.GetTranslation())<=.05
            && BodyFileFrame.GetRotation().AngularDistance(SeatFileFrame.GetRotation())<=FMath::DegreesToRadians(.05)
            && BodyFileFrame.GetScale3D().Equals(SeatFileFrame.GetScale3D(),.0001);
        if(!Aligned)
        {Error=TEXT("앞시트 패치와 차체 원본 CAD 기준 불일치 · ")+Seat->ModuleId.ToString();return false;}
    }
    BodyVisual=Original;
    // MeshParts on the original module still owns its original persistent
    // asset. Only this run's displayed and colliding component is changed.
    OriginalMesh=Original->GetStaticMesh();
    if(!Original->SetStaticMesh(Remainder)){Error=TEXT("앞시트 결합 패치의 차체 형상 교체 실패");Reset();return false;}
    for(int32 Side=0;Side<2;++Side)
    {
        auto* Seat=Seats[Side];
        auto* Patch=NewObject<UStaticMeshComponent>(Seat,NAME_None,RF_Transient);
        Seat->AddInstanceComponent(Patch);
        Patch->SetupAttachment(Seat->GetRootComponent());
        Patch->SetMobility(EComponentMobility::Movable);
        Patch->SetStaticMesh(Patches[Side]);
        Patch->SetRelativeLocation(Seat->MeshOffsetCm);
        Patch->SetCollisionEnabled(ECollisionEnabled::NoCollision); // The seat's mesh-derived rigid body owns the contact.
        Patch->SetCastShadow(false);
        Patch->SetVisibleInRayTracing(false);
        Patch->SetAffectDistanceFieldLighting(false);
        Patch->RegisterComponent();
        SeatPatches.Add(Patch);
    }
    return true;
}

void FFactoryFrontSeatAttachments::Reset()
{
    for(auto Component:SeatPatches)
        if(Component.IsValid())
        {
            Component->GetOwner()->RemoveInstanceComponent(Component.Get());
            Component->DestroyComponent();
        }
    SeatPatches.Reset();
    if(BodyVisual.IsValid()&&OriginalMesh.IsValid())BodyVisual->SetStaticMesh(OriginalMesh.Get());
    BodyVisual.Reset();
    OriginalMesh.Reset();
}

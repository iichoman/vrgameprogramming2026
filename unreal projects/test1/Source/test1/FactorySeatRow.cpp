#include "FactorySeatRow.h"
#include "FactoryPhysicsBody.h"
#include "FactoryRearSeatParts.h"
#include "FactoryFrontSeatAttachments.h"
#include "VehicleProcessTest.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"

bool FFactorySeatRow::Build(AActor* Car, bool Front, FString& Error)
{
    Reset();
    TArray<FString> Names;
    if (Front) Names = {TEXT("module:Seat_Front_L"), TEXT("module:Seat_Front_R")};
    else FFactoryRearSeatParts::Jobs(Names);
    FBox BoundsInCar(ForceInit);
    for (const FString& Name : Names)
    {
        AVehicleProcessModule* Source = nullptr;
        for (TActorIterator<AVehicleProcessModule> It(Car->GetWorld()); It; ++It)
            if (It->VehicleFrame == Car && It->ModuleId.ToString() == Name.RightChop(7)) { Source = *It; break; }
        if (!Source || !Source->bHasReferencePose)
        {
            Error = TEXT("시트 세트 구성 또는 장착 기준 누락 · ") + Name;
            return false;
        }
        const FBox Local = AFactoryPhysicsBody::VisibleBounds(Source->GetRootComponent());
        if (!Local.IsValid) { Error = TEXT("시트 형상 누락 · ") + Name; return false; }
        BoundsInCar += Local.TransformBy(Source->ReferencePoseInVehicle.ToMatrixWithScale());
        FMember Member;
        Member.Module = Source;
        Member.Parent = Source->GetRootComponent()->GetAttachParent();
        Member.Socket = Source->GetRootComponent()->GetAttachSocketName();
        Member.OriginalLocal = Source->GetRootComponent()->GetRelativeTransform();
        Members.Add(Member);
        MassKg += Front ? (Name.EndsWith(TEXT("_L")) ? 17.4552 + FFactoryFrontSeatAttachments::LeftPatchKg :
                          17.4549 + FFactoryFrontSeatAttachments::RightPatchKg) : FFactoryRearSeatParts::MassKg(Name.RightChop(7));
    }
    const FTransform InCar(BoundsInCar.GetCenter());
    FActorSpawnParameters Params;
    Params.Owner = Car;
    Params.ObjectFlags |= RF_Transient;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    Frame = Car->GetWorld()->SpawnActor<AVehicleProcessModule>(AVehicleProcessModule::StaticClass(), InCar * Car->GetActorTransform(), Params);
    if (!Frame.IsValid()) { Error = TEXT("시트 세트 생성 실패"); return false; }
    Frame->ModuleId = Front ? TEXT("Seat_Front_Row") : TEXT("Seat_Rear_Row");
    Frame->VehicleFrame = Car;
    Frame->AttachToActor(Car, FAttachmentTransformRules::KeepWorldTransform);
    if (!Frame->CaptureReferencePose()) { Error = TEXT("시트 세트 장착 기준 오류"); return false; }
    Frame->SetActorTickEnabled(false);
    for (FMember& Member : Members)
    {
        auto* Source = Member.Module.Get();
        Member.InRow = Source->ReferencePoseInVehicle.GetRelativeTransform(InCar);
        Source->SetActorTickEnabled(false);
        if (!Source->AttachToActor(Frame.Get(), FAttachmentTransformRules::KeepWorldTransform))
        { Error = TEXT("시트 세트 결합 실패 · ") + Source->ModuleId.ToString(); return false; }
        Source->GetRootComponent()->SetRelativeTransform(Member.InRow);
        TInlineComponentArray<UStaticMeshComponent*> Meshes(Source);
        for (auto* Mesh:Meshes)
            if (Mesh->GetStaticMesh() && Mesh->IsVisible() && !Mesh->bHiddenInGame)
            {
                auto& Surface=Member.Surfaces.AddDefaulted_GetRef();
                Surface.Mesh=Mesh;
                Surface.InRow=Mesh->GetComponentTransform().GetRelativeTransform(Frame->GetActorTransform());
                Surface.LocalCenter=Mesh->GetStaticMesh()->GetBoundingBox().GetCenter();
            }
        if (Member.Surfaces.IsEmpty()) {Error=TEXT("운반할 좌석 표시 메시 누락 · ")+Source->ModuleId.ToString();return false;}
    }
    return true;
}

void FFactorySeatRow::Reset()
{
    for (const FMember& Member : Members)
    {
        if (!Member.Module.IsValid() || !Frame.IsValid() || Member.Module->GetAttachParentActor() != Frame.Get()) continue;
        auto* Root = Member.Module->GetRootComponent();
        if (Member.Parent.IsValid()) Root->AttachToComponent(Member.Parent.Get(), FAttachmentTransformRules::KeepWorldTransform, Member.Socket);
        else Root->DetachFromComponent(FDetachmentTransformRules::KeepWorldTransform);
        Root->SetRelativeTransform(Member.OriginalLocal);
    }
    Members.Reset();
    if (Frame.IsValid()) Frame->Destroy();
    Frame.Reset();
    MassKg = 0.;
    PickupCount = 0;
    bHeld = false;
}

void FFactorySeatRow::SampleGrip(bool Held)
{
    if (Held && !bHeld) ++PickupCount;
    if (Held)
        for (FMember& M : Members)
        {
            // The minimum certifies every visible mesh in the subassembly,
            // including each front seat's rail-foot patches.
            M.TravelCm = TNumericLimits<double>::Max();
            for (auto& Surface:M.Surfaces)
            {
                if (!Surface.Mesh.IsValid()) { M.TravelCm=0.;continue; }
                const FVector Position=Surface.Mesh->GetComponentTransform().TransformPosition(Surface.LocalCenter);
                if (!bHeld) Surface.PickupWorld=Position;
                Surface.TravelCm=FMath::Max(Surface.TravelCm,FVector::Distance(Position,Surface.PickupWorld));
                M.TravelCm=FMath::Min(M.TravelCm,Surface.TravelCm);
            }
        }
    bHeld = Held;
}

bool FFactorySeatRow::Contains(const AVehicleProcessModule* Module) const
{
    return Members.ContainsByPredicate([Module](const FMember& M){ return M.Module.Get() == Module; });
}

bool FFactorySeatRow::CheckVisuals(const FTransform& PhysicalRow, FString& Error) const
{
    if (!Frame.IsValid() || Members.IsEmpty()) { Error = TEXT("시트 세트 기준 소실"); return false; }
    for (const FMember& M : Members)
    {
        const auto* Module = M.Module.Get();
        const auto Expected = M.InRow * PhysicalRow;
        if (PickupCount != 1 || M.TravelCm <= 25. || !Module || Module->IsHidden() || Module->GetAttachParentActor() != Frame.Get()
            || !AFactoryPhysicsBody::VisibleBounds(Module->GetRootComponent()).IsValid
            || FVector::Distance(Module->GetActorLocation(), Expected.GetLocation()) > .1
            || Module->GetActorQuat().AngularDistance(Expected.GetRotation()) > FMath::DegreesToRadians(.15))
        { Error = TEXT("함께 운반한 시트 메시 자세 불일치 · ") + GetNameSafe(Module); return false; }
        for (const auto& Surface:M.Surfaces)
        {
            auto* Mesh=Surface.Mesh.Get();
            if (!Mesh || !Mesh->IsVisible() || Mesh->bHiddenInGame || !Mesh->GetStaticMesh()) {Error=TEXT("시트 표시 메시 소실");return false;}
            const auto MeshGoal=Surface.InRow*PhysicalRow;
            const auto Actual=Mesh->GetComponentTransform();
            if (FVector::Distance(Actual.TransformPosition(Surface.LocalCenter),MeshGoal.TransformPosition(Surface.LocalCenter))>.1
                || Actual.GetRotation().AngularDistance(MeshGoal.GetRotation())>FMath::DegreesToRadians(.15))
            {Error=TEXT("시트 원본 메시의 장착 자세 불일치 · ")+Mesh->GetStaticMesh()->GetName();return false;}
        }
    }
    return true;
}

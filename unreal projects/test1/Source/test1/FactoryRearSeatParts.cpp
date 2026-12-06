#include "FactoryRearSeatParts.h"
#include "VehicleProcessTest.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"

namespace
{
// Camry v5a shell area × section thickness × density and solid boundary
// volume × density. Audit: Scripts/audit_rear_seat_mass.py, units kg.
// Crash-model element masses exclude non-geometric point masses and beams.
struct FRearGroup { const TCHAR* Id; double Mass; const TCHAR* Slots[3]; };
constexpr FRearGroup RearGroups[] = {
    {TEXT("Seat_Rear_Bolster_L"),7.9790,{TEXT("Seat"),TEXT("Dark"),TEXT("Body")}},
    {TEXT("Seat_Rear_Bolster_R"),7.9748,{TEXT("Seat"),TEXT("Dark"),TEXT("Body")}},
    {TEXT("Seat_Rear_Back_L"),3.0507,   {TEXT("Seat"),TEXT("Dark"),nullptr}},
    {TEXT("Seat_Rear_Back_R"),3.9373,   {TEXT("Seat"),TEXT("Dark"),nullptr}},
    {TEXT("Seat_Rear_Cushion"),6.5832,  {TEXT("Seat"),TEXT("Dark"),nullptr}},
    {TEXT("Seat_Rear_Fixtures"),4.3533, {TEXT("Dark"),nullptr,nullptr}},
};
}

void FFactoryRearSeatParts::Jobs(TArray<FString>& Out)
{
    // Seat the one-piece bench before the upright backrests and side returns
    // close its two hook approach. Carry every piece through a rear door.
    Out.Append({TEXT("module:Seat_Rear_Cushion"),TEXT("module:Seat_Rear_Back_L"),
        TEXT("module:Seat_Rear_Bolster_R"),TEXT("module:Seat_Rear_Back_R"),TEXT("module:Seat_Rear_Bolster_L")});
}

double FFactoryRearSeatParts::MassKg(const FString& ModuleId)
{
    for (const auto& Group:RearGroups)
        if (ModuleId==Group.Id) return Group.Mass;
    return 0.;
}

void FFactoryRearSeatParts::Reset()
{
    for (auto Instance:Instances)
        if (Instance.IsValid()) Instance->Destroy();
    Instances.Reset();
    if (Original.IsValid())
    {
        Original->SetActorHiddenInGame(bOriginalHidden);
        Original->SetActorEnableCollision(bOriginalCollision);
    }
    Original.Reset();
}

bool FFactoryRearSeatParts::Build(AVehicleProcessModule* Assembled, FString& Error)
{
    Reset();
    if (!IsValid(Assembled) || !IsValid(Assembled->VehicleFrame))
    {
        Error=TEXT("뒤 시트 원본 또는 차체 기준 좌표 소실");
        return false;
    }
    auto Cancel=[&](FString Why){Error=MoveTemp(Why);Reset();return false;};
    for (const auto& Group:RearGroups)
    {
        FBox Bounds(ForceInit);
        TArray<FVehicleModuleMesh> Meshes;
        for (const TCHAR* Slot:Group.Slots)
        {
            if (!Slot) continue;
            const FString Name=FString::Printf(TEXT("SM_%s_%s"),Group.Id,Slot);
            const FString Path=TEXT("/Game/DigitalTwin/Camry/ProcessModules/Meshes/RearSeat/")+Name+TEXT(".")+Name;
            auto* Mesh=LoadObject<UStaticMesh>(nullptr,*Path);
            if (!IsValid(Mesh)) return Cancel(TEXT("뒤 시트 원본 메시 누락 · ")+Path);
            FVehicleModuleMesh Piece;
            Piece.Mesh=Mesh;
            Meshes.Add(Piece);
            Bounds+=Mesh->GetBoundingBox();
        }
        if (!Bounds.IsValid) return Cancel(FString(Group.Id)+TEXT(" · 형상 범위 없음"));
        const FVector Pivot=Bounds.GetCenter();
        FTransform Frame=Assembled->GetActorTransform();
        Frame.SetTranslation(Frame.TransformPosition(Pivot+Assembled->MeshOffsetCm));
        FActorSpawnParameters Spawn;
        Spawn.Owner=Assembled->VehicleFrame;
        Spawn.ObjectFlags|=RF_Transient;
        Spawn.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        auto* Module=Assembled->GetWorld()->SpawnActor<AVehicleProcessModule>(AVehicleProcessModule::StaticClass(),Frame,Spawn);
        if (!Module) return Cancel(FString(Group.Id)+TEXT(" · 조립 부품 생성 실패"));
        Instances.Add(Module);
        Module->VehicleFrame=Assembled->VehicleFrame;
        Module->ModuleId=FName(Group.Id);
        Module->MeshOffsetCm=-Pivot;
        Module->MeshParts=MoveTemp(Meshes);
        Module->AttachToActor(Assembled->VehicleFrame,FAttachmentTransformRules::KeepWorldTransform);
        Module->RebuildVisuals();
        if (!Module->CaptureReferencePose()) return Cancel(FString(Group.Id)+TEXT(" · 조립 기준 자세 오류"));
        Module->SetActorTickEnabled(false);
    }
    Original=Assembled;
    bOriginalHidden=Original->IsHidden();
    bOriginalCollision=Original->GetActorEnableCollision();
    Original->SetActorHiddenInGame(true);
    Original->SetActorEnableCollision(false);
    return true;
}

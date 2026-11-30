#include "FactoryRuntime.h"
#include "FactoryAssemblyEquipment.h"
#include "AutonomousAssemblyLine.h"
#include "RobotArm.h"
#include "EngineUtils.h"
#include "UObject/UObjectGlobals.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

bool AFactoryRuntime::RunRobotLifecycleChecks()
{
    bool Pass=true;TArray<TSharedPtr<FJsonValue>> Rows;
    auto Check=[&](const TCHAR* Name,bool OK){auto R=MakeShared<FJsonObject>();R->SetStringField(TEXT("check"),Name);R->SetBoolField(TEXT("passed"),OK);Rows.Add(MakeShared<FJsonValueObject>(R));Pass&=OK;};
    auto Count=[&](){int N=0;for(TActorIterator<ARobotArm> It(GetWorld());It;++It)if(It->ActorHasTag(AssemblyRuntimeTag()))++N;return N;};
    auto Expected=[&](){int N=0;for(const auto& I:Layout.Items)if(AFactoryAssemblyEquipment::IsAssemblyType(I.EffectiveTypeId()))++N;return N;};
    auto Bound=[&](){TSet<ARobotArm*> Unique;for(const auto& I:Layout.Items)if(AFactoryAssemblyEquipment::IsAssemblyType(I.EffectiveTypeId()))
        {auto* E=Cast<AFactoryAssemblyEquipment>(Equipment.FindRef(I.Id).Get());if(!E||!IsValid(E->GetArm())||E->GetArm()->GetOwner()!=E||Unique.Contains(E->GetArm()))return false;Unique.Add(E->GetArm());}return Unique.Num()==Count();};
    Check(TEXT("calibration_values_replace_template_actors"),RobotCalibrations.Num()==3&&AssemblyTemplates.IsEmpty());
    Check(TEXT("one_runtime_arm_per_layout_item"),Count()==Expected()&&Bound());
    int Unowned=0;for(TActorIterator<ARobotArm> It(GetWorld());It;++It)if(!It->GetOwner())++Unowned;
    Check(TEXT("legacy_world_arms_removed_not_hidden"),Unowned==0);
    auto* Unrelated=GetWorld()->SpawnActor<ARobotArm>();
    const auto LayoutBefore=Layout.ToJson();
    for(int I=0;I<3;++I)BuildPreview();
    Check(TEXT("repeat_preview_does_not_accumulate_arms"),Count()==Expected()&&Bound()&&Layout.ToJson()==LayoutBefore);
    Check(TEXT("unrelated_robot_is_not_deleted"),IsValid(Unrelated));
    Unrelated->Destroy();
    AFactoryAssemblyEquipment* E=nullptr;FFactoryLayoutItem Item;
    for(const auto& I:Layout.Items)if(AFactoryAssemblyEquipment::IsAssemblyType(I.EffectiveTypeId())){Item=I;E=Cast<AFactoryAssemblyEquipment>(Equipment.FindRef(I.Id).Get());break;}
    if(E)
    {
        auto* First=E->GetArm();E->Configure(Item);E->Configure(Item);
        Check(TEXT("configure_reuses_existing_arm"),E->GetArm()==First&&Count()==Expected());
        FActorSpawnParameters P;P.Owner=E;auto* Duplicate=GetWorld()->SpawnActor<ARobotArm>(P);
        E->Configure(Item);
        Check(TEXT("lost_cache_or_duplicate_owner_is_reconciled"),!IsValid(Duplicate)&&E->GetArm()==First&&Count()==Expected());
        auto* Orphan=GetWorld()->SpawnActor<ARobotArm>();Orphan->Tags.Add(AssemblyRuntimeTag());
        Orphan->Tags.Add(FName(*(TEXT("FactoryItem.")+Item.Id)));
        E->Configure(Item);
        Check(TEXT("tagged_orphan_after_reinstance_is_removed"),!IsValid(Orphan)&&Count()==Expected());
    }
    else Check(TEXT("equipment_exists"),false);
    // Exercise the actual reload delegate, not an unrelated test-only reconciliation path.
    FCoreUObjectDelegates::ReloadCompleteDelegate.Broadcast(EReloadCompleteReason::HotReloadManual);
    Check(TEXT("reload_requests_deferred_recovery"),bAssemblyReloadPending);
    RecoverAssemblyAfterReload();
    Check(TEXT("reload_recovery_preserves_layout_and_unique_arms"),!bAssemblyReloadPending&&Count()==Expected()&&Bound()&&Layout.ToJson()==LayoutBefore);
    const auto Original=Layout;
    Layout.Items.RemoveAll([&](const auto& I){return I.Id==Item.Id;});Rebuild();
    Check(TEXT("deleted_equipment_leaves_no_arm"),Count()==Expected()&&Bound());
    Layout=Original;Rebuild();Check(TEXT("restored_equipment_has_one_arm"),Count()==Expected()&&Bound());
    auto R=MakeShared<FJsonObject>();R->SetBoolField(TEXT("success"),Pass);R->SetArrayField(TEXT("checks"),Rows);
    R->SetStringField(TEXT("scope"),TEXT("Actual map migration, repeated initialization, ownership/orphan cleanup and reload delegate recovery. Not a live binary patch test."));
    FString Json;FJsonSerializer::Serialize(R,TJsonWriterFactory<>::Create(&Json));
    FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/TEXT("FactoryRobotLifecycleReport.json")));
    return Pass;
}

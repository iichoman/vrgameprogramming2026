#include "FactoryChaosSimulation.h"
#include "FactoryExperimentSettings.h"
#include "FactoryRuntime.h"
#include "FactoryPhysicsBody.h"
#include "Components/BoxComponent.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "RobotArm.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

void ApplyFactoryContactMaterial(AFactoryPhysicsBody& Body,double Friction,double Restitution)
{
    if(Body.Material && Body.Material->Friction==float(Friction) && Body.Material->Restitution==float(Restitution))return;
    // A new material also updates the solver handle of an already staged rigid body.
    auto* Material=NewObject<UPhysicalMaterial>(&Body);
    Material->Friction=float(Friction);Material->Restitution=float(Restitution);
    Body.Material=Material;Body.Body->SetPhysMaterialOverride(Material);
}

void UFactoryChaosSimulation::PinExperimentBaseline()
{
    if(!Runtime()||!Runtime()->CanEdit())return;
    ExperimentBaseline.Reset();
    for(const auto& P:FactoryExperimentParameters())ExperimentBaseline.Add(P.Key,this->*P.Member);
    ExperimentSettingsStatus=TEXT("현재 공통 물리 조건을 비교 기준으로 지정했습니다.");
}

bool UFactoryChaosSimulation::RestoreExperimentBaseline()
{
    if(!Runtime()||!Runtime()->CanEdit()||ExperimentBaseline.Num()!=FactoryExperimentParameters().Num())return false;
    for(const auto& P:FactoryExperimentParameters())
    {
        const double* V=ExperimentBaseline.Find(P.Key);
        if(!V||!FMath::IsFinite(*V)||*V<P.Min||*V>P.Max)return false;
    }
    if(ExperimentBaseline.FindRef(TEXT("sensor_max_age_s"))<ExperimentBaseline.FindRef(TEXT("sensor_period_s")))return false;
    for(const auto& P:FactoryExperimentParameters())this->*P.Member=ExperimentBaseline.FindChecked(P.Key);
    ExperimentSettingsStatus=TEXT("비교 기준으로 복원 · 다음 실행에 적용");return true;
}

FString UFactoryChaosSimulation::ExperimentDifferenceText() const
{
    if(ExperimentBaseline.IsEmpty())return TEXT("비교 기준을 지정하세요.");
    FString Result;int32 Count=0;
    for(const auto& P:FactoryExperimentParameters())
        if(const double* Before=ExperimentBaseline.Find(P.Key);Before&&!FMath::IsNearlyEqual(*Before,this->*P.Member,1.e-6))
        {
            ++Count;
            Result+=FString::Printf(TEXT("%s\n  %g → %g  (%+g)\n"),P.Label,*Before,this->*P.Member,this->*P.Member-*Before);
        }
    return Count?FString::Printf(TEXT("기준에서 %d개 변경\n\n"),Count)+Result:TEXT("공통 물리 조건이 비교 기준과 같습니다.");
}

void UFactoryChaosSimulation::BeginExperimentRun()
{
    if(ExperimentRuns.Num()>=12)ExperimentRuns.RemoveAt(0);
    FFactoryExperimentRun Run;
    Run.Name=ExperimentName.IsEmpty()?TEXT("이름 없는 실험"):ExperimentName;
    Run.Outcome=TEXT("실행 중");Run.Required=OperationCount();
    for(const auto& P:FactoryExperimentParameters())Run.Conditions.Add(P.Key,this->*P.Member);
    if(const auto* R=Runtime())for(const auto& Item:R->Layout.Items)
        if(Item.Kind==EFactoryItemKind::ArticulatedRobot)Run.RobotConditions.Add(Item.Id,Item.Robot);
    ActiveExperimentRun=ExperimentRuns.Add(MoveTemp(Run));
}

void UFactoryChaosSimulation::FinishExperimentRun(const FString& Outcome,const FString& Reason)
{
    if(!ExperimentRuns.IsValidIndex(ActiveExperimentRun))return;
    auto& Run=ExperimentRuns[ActiveExperimentRun];
    Run.Outcome=Outcome;Run.Reason=Reason;Run.Process=ActiveProcessName();
    Run.Seconds=Clock;Run.Completed=CompletedTasks;Run.Required=OperationCount();
    for(auto Arm:Robots)if(Arm.IsValid())
    {
        Run.PeakCommand=FMath::Max(Run.PeakCommand,Arm->PeakCommandedJointSpeedDegPerSec);
        Run.PeakObserved=FMath::Max(Run.PeakObserved,Arm->PeakMeasuredJointSpeedDegPerSec);
    }
}

FString UFactoryChaosSimulation::ExperimentHistoryText() const
{
    if(ExperimentRuns.IsEmpty())return TEXT("아직 실행 기록이 없습니다.\n조건을 정한 뒤 상단 실행 버튼으로 공정을 시작하세요.");
    FString Result;
    for(int32 I=ExperimentRuns.Num()-1;I>=0;--I)
    {
        const auto& Run=ExperimentRuns[I];
        const bool Live=I==ActiveExperimentRun&&bRunning;
        Result+=FString::Printf(TEXT("%s  ·  %s\n%.2f초  |  작업 %d / %d\n"),*Run.Name,*Run.Outcome,Live?Clock:Run.Seconds,Live?CompletedTasks:Run.Completed,Run.Required);
        if(!Live)Result+=FString::Printf(TEXT("최대 관절 속도  명령 %.1f / 측정 %.1f °/s\n"),Run.PeakCommand,Run.PeakObserved);
        if(!Run.Process.IsEmpty())Result+=Run.Process+TEXT("\n");
        if(!Run.Reason.IsEmpty())Result+=Run.Reason+TEXT("\n");
        if(I>0)
        {
            int32 Changed=0;
            for(const auto& P:FactoryExperimentParameters())
                if(!FMath::IsNearlyEqual(Run.Conditions.FindRef(P.Key),ExperimentRuns[I-1].Conditions.FindRef(P.Key),1.e-6))++Changed;
            Result+=FString::Printf(TEXT("직전 실행 대비 공통 조건 %d개 변경\n"),Changed);
            if(!Live&&Run.Outcome==TEXT("완료")&&ExperimentRuns[I-1].Outcome==TEXT("완료")&&Run.Required==ExperimentRuns[I-1].Required)
                Result+=FString::Printf(TEXT("완료 시간 차이 %+.2f초\n"),Run.Seconds-ExperimentRuns[I-1].Seconds);
        }
        Result+=TEXT("────────────────────\n");
    }
    return Result;
}

bool UFactoryChaosSimulation::ExportExperimentRuns(const FString& Filename)
{
    if(bRunning){ExperimentSettingsStatus=TEXT("실행 종료 후 기록을 내보내세요.");return false;}
    auto Root=MakeShared<FJsonObject>();
    Root->SetStringField(TEXT("scope"),TEXT("Current Play session, last 12 runs. Conditions include common physics and robot settings. Different outcomes are not equivalent cycle-time benchmarks."));
    TArray<TSharedPtr<FJsonValue>> Rows;
    for(const auto& Run:ExperimentRuns)
    {
        auto Row=MakeShared<FJsonObject>();
        Row->SetStringField(TEXT("name"),Run.Name);Row->SetStringField(TEXT("outcome"),Run.Outcome);
        Row->SetStringField(TEXT("process"),Run.Process);Row->SetStringField(TEXT("reason"),Run.Reason);
        Row->SetNumberField(TEXT("seconds"),Run.Seconds);Row->SetNumberField(TEXT("completed"),Run.Completed);
        Row->SetNumberField(TEXT("required"),Run.Required);Row->SetNumberField(TEXT("peak_command_deg_s"),Run.PeakCommand);
        Row->SetNumberField(TEXT("peak_observed_deg_s"),Run.PeakObserved);
        auto Conditions=MakeShared<FJsonObject>();
        for(const auto& Value:Run.Conditions)Conditions->SetNumberField(Value.Key,Value.Value);
        Row->SetObjectField(TEXT("conditions"),Conditions);
        auto RobotSettings=MakeShared<FJsonObject>();
        for(const auto& Pair:Run.RobotConditions)
        {
            auto Values=MakeShared<FJsonObject>();const auto& S=Pair.Value;
            Values->SetNumberField(TEXT("travel"),S.Travel);Values->SetNumberField(TEXT("approach"),S.Approach);
            Values->SetNumberField(TEXT("return"),S.Return);Values->SetNumberField(TEXT("friction"),S.Friction);
            Values->SetNumberField(TEXT("grip_n"),S.GripN);Values->SetNumberField(TEXT("vacuum_pa"),S.VacuumPa);
            Values->SetNumberField(TEXT("position_mm"),S.PositionMm);Values->SetNumberField(TEXT("angle_deg"),S.AngleDeg);
            Values->SetBoolField(TEXT("sensors_connected"),S.SensorsConnected);
            RobotSettings->SetObjectField(Pair.Key,Values);
        }
        Row->SetObjectField(TEXT("robots"),RobotSettings);Rows.Add(MakeShared<FJsonValueObject>(Row));
    }
    Root->SetArrayField(TEXT("runs"),Rows);
    FString Json;const bool OK=FJsonSerializer::Serialize(Root,TJsonWriterFactory<>::Create(&Json))&&
        FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/Filename));
    ExperimentSettingsStatus=OK?TEXT("실험 기록 내보내기 완료 · Saved/")+Filename:TEXT("실험 기록 저장 실패");
    return OK;
}

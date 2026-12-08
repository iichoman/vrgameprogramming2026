#include "FactoryChaosSimulation.h"
#include "FactoryRuntime.h"
#include "FactoryExperimentSettings.h"
#include "FactoryInspection.h"
#include "RobotArm.h"
#include "FactoryPhysicsConstraint.h"
#include "FactoryPhysicsBody.h"
#include "VehicleProcessTest.h"
#include "RobotMotionTrajectory.h"
#include "Engine/World.h"
#include "Dom/JsonObject.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Serialization/JsonSerializer.h"
#include "HAL/IConsoleManager.h"
#include "Misc/App.h"
#include "PhysicsEngine/PhysicsSettings.h"

void UFactoryChaosSimulation::RecordExperimentSettings(FJsonObject& Report) const
{
    auto Values=MakeShared<FJsonObject>();
    for(const auto& P:FactoryExperimentParameters())Values->SetNumberField(P.Key,this->*P.Member);
    Report.SetObjectField(TEXT("experiment_settings"),Values);
}
bool UFactoryChaosSimulation::SaveExperimentSettings(const FString& Filename)
{
    if(!Runtime()||!Runtime()->CanEdit())return false;
    for(const auto& P:FactoryExperimentParameters())
        if(!FMath::IsFinite(this->*P.Member)||this->*P.Member<P.Min||this->*P.Member>P.Max)
        {ExperimentSettingsStatus=TEXT("저장 불가 · ")+FString(P.Label);return false;}
    if(MaxSampleAge<SamplePeriod)
    {ExperimentSettingsStatus=TEXT("저장 불가 · 센서 유효시간은 표본 간격 이상이어야 합니다.");return false;}
    auto Root=MakeShared<FJsonObject>();RecordExperimentSettings(*Root);
    FString Json;FJsonSerializer::Serialize(Root,TJsonWriterFactory<>::Create(&Json));
    const bool OK=FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/Filename));
    ExperimentSettingsStatus=OK?TEXT("물리 조건 저장 완료"):TEXT("물리 조건 저장 실패");return OK;
}
bool UFactoryChaosSimulation::LoadExperimentSettings(const FString& Filename)
{
    if(!Runtime()||!Runtime()->CanEdit())return false;
    FString Json;TSharedPtr<FJsonObject> Root;
    if(!FFileHelper::LoadFileToString(Json,*(FPaths::ProjectSavedDir()/Filename))
        ||!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json),Root)||!Root.IsValid())
    {ExperimentSettingsStatus=TEXT("저장된 물리 조건 파일을 읽을 수 없습니다.");return false;}
    const TSharedPtr<FJsonObject>* Values=nullptr;
    if(!Root->TryGetObjectField(TEXT("experiment_settings"),Values))
    {ExperimentSettingsStatus=TEXT("물리 조건 파일 형식 오류");return false;}
    TArray<double> Candidate;
    for(const auto& P:FactoryExperimentParameters())
    {
        double V=0;
        if(!(*Values)->TryGetNumberField(P.Key,V)||!FMath::IsFinite(V)||V<P.Min||V>P.Max)
        {ExperimentSettingsStatus=TEXT("물리 조건 범위 오류 · ")+FString(P.Label);return false;}
        Candidate.Add(V);
    }
    if((*Values)->GetNumberField(TEXT("sensor_max_age_s"))<(*Values)->GetNumberField(TEXT("sensor_period_s")))
    {ExperimentSettingsStatus=TEXT("불러오기 불가 · 센서 유효시간이 표본 간격보다 짧습니다.");return false;}
    int32 Index=0;for(const auto& P:FactoryExperimentParameters())this->*P.Member=Candidate[Index++];
    ExperimentSettingsStatus=TEXT("불러오기 완료 · 다음 실행에 적용");return true;
}

void UFactoryChaosSimulation::RecordPhysicsSettings(FJsonObject& Report)
{
    auto Settings=MakeShared<FJsonObject>();
    const auto* Project=UPhysicsSettings::Get();
    Settings->SetBoolField(TEXT("substepping"),Project->bSubstepping);
    Settings->SetNumberField(TEXT("max_substep_s"),Project->MaxSubstepDeltaTime);
    Settings->SetNumberField(TEXT("max_substeps"),Project->MaxSubsteps);
    if(FApp::UseFixedTimeStep())
        Settings->SetNumberField(TEXT("fixed_control_step_s"),FApp::GetFixedDeltaTime());
    Settings->SetStringField(TEXT("planner_scheduling"),FRobotMotionRequest::UsesFixedWorkSlices()
        ?TEXT("fixed_work_per_control_tick"):TEXT("interactive_frame_budget"));
    Settings->SetNumberField(TEXT("planner_max_operations_per_tick"),FRobotMotionRequest::MaxSliceOperations);
    Settings->SetNumberField(TEXT("planner_max_operations_per_request"),FRobotMotionRequest::MaxRequestOperations);
    Settings->SetNumberField(TEXT("project_cull_cm"),Project->SolverOptions.CollisionCullDistance);
    auto& CVars=IConsoleManager::Get();
    if(const auto* Override=CVars.FindConsoleVariable(TEXT("p.Chaos.Solver.Collision.CullDistance")))
        Settings->SetNumberField(TEXT("cull_override_cm"),Override->GetFloat());
    if(const auto* Factor=CVars.FindConsoleVariable(TEXT("p.Chaos.Collision.CullDistanceReferenceSize")))
        Settings->SetNumberField(TEXT("cull_size_factor_per_cm"),Factor->GetFloat());
    Report.SetObjectField(TEXT("physics_settings"),Settings);
}

void UFactoryChaosSimulation::WriteProductResult(bool Passed)
{
    FinishExperimentRun(Passed?TEXT("완료"):TEXT("공정 이상"),Failure);
    if(Runtime()&&Runtime()->bDoorOnlyPreview)return;
    if(!ProductId.IsValid())return;
    // Isolated station and fault-injection runs write their own test reports.
    for(const TCHAR* Flag:{TEXT("FactoryChaosTest"),TEXT("FactoryModuleStationTest"),TEXT("FactoryDoorStationTest"),
        TEXT("FactoryChaosWheelsOnly"),TEXT("FactoryChaosBreakGripTest"),TEXT("FactoryChaosRecoveryTest"),TEXT("FactoryNoGripTest")})
        if(FParse::Param(FCommandLine::Get(),Flag))return;
    auto Report=MakeShared<FJsonObject>();
    RecordPhysicsSettings(*Report);
    RecordExperimentSettings(*Report);
    const FString Id=ProductId.ToString(EGuidFormats::Digits);
    Report->SetStringField(TEXT("product_id"),Id);
    Report->SetStringField(TEXT("recipe"),TEXT("Camry_fixed_line_front_first_v3"));
    Report->SetBoolField(TEXT("passed"),Passed);
    Report->SetStringField(TEXT("failure"),Failure);
    Report->SetNumberField(TEXT("duration_s"),Clock);
    Report->SetNumberField(TEXT("prepare_wall_s"),PreparationWallSeconds);
    Report->SetNumberField(TEXT("transport_s"),TransferSeconds);
    Report->SetNumberField(TEXT("assembly_and_inspection_s"),AssemblySeconds);
    if(Passed&&Runtime()->CompletionInterval>=0.)Report->SetNumberField(TEXT("exit_interval_s"),Runtime()->CompletionInterval);
    int32 Reused=0,Planned=0;double Wait=0;
    for(const auto& J:Jobs)Wait+=J.PlannerWaitSeconds;
    for(auto Arm:Robots)if(Arm.IsValid()){Reused+=Arm->TaughtRouteHits;Planned+=Arm->PlannedRouteCount;}
    Report->SetNumberField(TEXT("robot_planner_wait_sum_s"),Wait);
    double ContactWall=0.;
    for(const auto& Pair:Parts)ContactWall+=Pair.Value.ContactPlanWallSeconds;
    Report->SetNumberField(TEXT("contact_planning_wall_s"),ContactWall);
    Report->SetNumberField(TEXT("taught_route_hits"),Reused);
    Report->SetNumberField(TEXT("online_plans"),Planned);
    Report->SetNumberField(TEXT("operations_required"),OperationCount());
    Report->SetNumberField(TEXT("operations_completed"),CompletedTasks);
    const TCHAR* Stages[]={TEXT("dock_wheel_station"),TEXT("wheels"),TEXT("dock_cabin_station"),TEXT("cabin"),
        TEXT("dock_door_station"),TEXT("doors"),TEXT("final_inspection"),TEXT("outfeed")};
    Report->SetStringField(TEXT("line_stage"),Stages[static_cast<uint8>(LineStage)]);
    if(LineStage==ELineStage::Cabin && ModuleSequence.IsValidIndex(ModuleIndex))
    {
        Report->SetStringField(TEXT("current_module"),ModuleSequence[ModuleIndex]);
        Report->SetStringField(TEXT("module_status"),Handler(ModuleSequence[ModuleIndex]).Status);
    }
    TArray<TSharedPtr<FJsonValue>> Groups;
    for(const FString Name:{FString(TEXT("후석 조립")),FString(TEXT("전석 조립")),FString(TEXT("고정 유리 장착"))})
    {
        auto Row=MakeShared<FJsonObject>();
        Row->SetStringField(TEXT("process"),Name);
        Row->SetBoolField(TEXT("complete"),GroupEnd.Contains(Name));
        if(const double* Started=GroupStart.Find(Name))Row->SetNumberField(TEXT("start_s"),*Started);
        if(const double* Ended=GroupEnd.Find(Name))Row->SetNumberField(TEXT("end_s"),*Ended);
        Groups.Add(MakeShared<FJsonValueObject>(Row));
    }
    Report->SetArrayField(TEXT("module_processes"),Groups);
    TArray<TSharedPtr<FJsonValue>> Rows;
    auto Record=[&](const FString& Task,const FString& Source,const FString& Equipment,const FFactoryChaosJob* Job=nullptr)
    {
        const auto* Part=Parts.Find(Source);
        if(!Part)return;
        auto Row=MakeShared<FJsonObject>();
        Row->SetStringField(TEXT("task"),Task);
        Row->SetStringField(TEXT("part"),Source);
        Row->SetStringField(TEXT("equipment"),Equipment);
        auto Speed=MakeShared<FJsonObject>();
        Speed->SetNumberField(TEXT("travel_fraction"),Part->Settings.Travel);
        Speed->SetNumberField(TEXT("approach_fraction"),Part->Settings.Approach);
        Speed->SetNumberField(TEXT("return_fraction"),Part->Settings.Return);
        Row->SetObjectField(TEXT("robot_speed_settings"),Speed);
        if(Job&&Job->Robot.IsValid())
        {
            Row->SetNumberField(TEXT("peak_commanded_joint_speed_deg_s"),Job->Robot->PeakCommandedJointSpeedDegPerSec);
            Row->SetNumberField(TEXT("peak_observed_joint_speed_deg_s"),Job->Robot->PeakMeasuredJointSpeedDegPerSec);
        }
        Row->SetNumberField(TEXT("contact_planning_wall_s"),Part->ContactPlanWallSeconds);
        if(const auto* SeatSet=SeatRow(Source))
        {
            Row->SetNumberField(TEXT("observed_pickups"),SeatSet->PickupCount);
            TArray<TSharedPtr<FJsonValue>> Members;
            for(const auto& M:SeatSet->Members)
            {
                auto Entry=MakeShared<FJsonObject>();
                Entry->SetStringField(TEXT("part"),M.Module.IsValid()?M.Module->ModuleId.ToString():TEXT("missing"));
                Entry->SetNumberField(TEXT("mesh_travel_while_held_cm"),M.TravelCm);
                Members.Add(MakeShared<FJsonValueObject>(Entry));
            }
            Row->SetArrayField(TEXT("seat_members"),Members);
        }
        if(Part->Rigid.IsValid())Row->SetNumberField(TEXT("model_mass_kg"),Part->Rigid->MassKg);
        if(Job)Row->SetNumberField(TEXT("planner_wait_s"),Job->PlannerWaitSeconds);
        if(Part->StationToolId)
        {
            Row->SetNumberField(TEXT("wrist_instance"),Part->StationToolId);
            Row->SetNumberField(TEXT("empty_travel_to_rack_cm"),Part->EmptyToolTravelCm);
        }
        Row->SetNumberField(TEXT("grip_observed_at_s"),Part->GripObservedAt);
        Row->SetNumberField(TEXT("max_displacement_while_held_cm"),Part->CarriedDistanceCm);
        Row->SetNumberField(TEXT("mounted_observed_at_s"),Part->MountedObservedAt);
        Row->SetBoolField(TEXT("mount_retained"),Part->IsRetainedOn(Vehicle.Get()));
        if(Part->bMounted||Part->MountedObservedAt>=0||LineStage==ELineStage::Inspection)
        {
            const auto Datums=FFactorySeatDatumInspection::Measure(*Part,Vehicle.Get(),Clock,MaxSampleAge);
            if(Datums.Count>0)
            {
                auto Fit=MakeShared<FJsonObject>();
                Fit->SetNumberField(TEXT("expected_points"),Datums.Count);
                Fit->SetNumberField(TEXT("limit_mm"),FFactorySeatDatumInspection::LimitMm);
                Fit->SetBoolField(TEXT("valid"),Datums.bValid);
                Fit->SetBoolField(TEXT("passed"),Datums.Passed());
                if(Datums.bValid)
                {
                    TArray<TSharedPtr<FJsonValue>> Points;
                    for(int32 I=0;I<Datums.Count;++I)
                    {
                        const auto& Reading=Datums.Points[I];
                        auto Point=MakeShared<FJsonObject>();
                        Point->SetNumberField(TEXT("fe_rigid_set"),Reading.RigidSet);
                        Point->SetNumberField(TEXT("sensed_error_mm"),Reading.SensedMm);
                        Point->SetNumberField(TEXT("physical_error_mm"),Reading.PhysicalMm);
                        Points.Add(MakeShared<FJsonValueObject>(Point));
                    }
                    Fit->SetArrayField(TEXT("points"),Points);
                    Fit->SetNumberField(TEXT("worst_fe_rigid_set"),Datums.Points[Datums.Worst].RigidSet);
                    Fit->SetNumberField(TEXT("worst_error_mm"),Datums.Points[Datums.Worst].ErrorMm());
                }
                Row->SetObjectField(TEXT("mount_datum_inspection"),Fit);
            }
        }
        if(Part->SampleTime>=0)
        {
            Row->SetNumberField(TEXT("sample_time_s"),Part->SampleTime);
            Row->SetNumberField(TEXT("error_mm"),Part->ErrorMm);
            Row->SetNumberField(TEXT("angle_error_deg"),FMath::RadiansToDegrees(
                Part->Measured.GetRotation().AngularDistance(Part->MeasuredTarget.GetRotation())));
            Row->SetNumberField(TEXT("speed_m_s"),Part->SpeedMps);
        }
        if(const auto* Body=Part->Rigid.Get();Body && Body->LastContactTimeSeconds>=0)
        {
            auto Contact=MakeShared<FJsonObject>();
            Contact->SetStringField(TEXT("other"),Body->LastContact);
            Contact->SetNumberField(TEXT("age_s"),GetWorld()->GetTimeSeconds()-Body->LastContactTimeSeconds);
            Contact->SetNumberField(TEXT("impulse_Ns"),Body->LastImpulseNs.Size());
            Row->SetObjectField(TEXT("last_contact"),Contact);
        }
        Rows.Add(MakeShared<FJsonValueObject>(Row));
    };
    for(const auto& Job:Jobs)if(Job.Task.PartType==TEXT("wheel"))Record(Job.Task.Id,Job.Task.PartId,Job.Task.RobotId,&Job);
    for(const auto& Source:ModuleSequence)Record(Source,Source,FFactoryModuleStation::UsesGlassArm(Source)?TEXT("glazing_robot"):TEXT("seat_robot"));
    for(const auto& Job:Jobs)if(Job.Task.PartType!=TEXT("wheel"))Record(Job.Task.Id,Job.Task.PartId,Job.Task.RobotId,&Job);
    Report->SetArrayField(TEXT("operations"),Rows);
    TArray<TSharedPtr<FJsonValue>> Channels;
    for(const auto& Pair:Runtime()->Inspection().Sensors)
    {
        const auto& Sensor=Pair.Value.Latest;
        if(Sensor.ObjectId.IsEmpty() || (!Parts.Contains(Sensor.ObjectId) && !Runtime()->Layout.Find(Sensor.ObjectId) && Sensor.ObjectId!=TEXT("vehicle_1")))continue;
        auto Channel=MakeShared<FJsonObject>();
        Channel->SetStringField(TEXT("id"),Pair.Key);
        Channel->SetStringField(TEXT("object"),Sensor.ObjectId);
        Channel->SetStringField(TEXT("unit"),Sensor.Unit);
        TArray<TSharedPtr<FJsonValue>> Samples;
        for(const auto& Point:Pair.Value.History)
        {
            auto Sample=MakeShared<FJsonObject>();
            Sample->SetNumberField(TEXT("simulation_s"),Point.Time);
            if(Point.Valid)Sample->SetNumberField(TEXT("value"),Point.Value);
            Sample->SetBoolField(TEXT("valid"),Point.Valid);
            Samples.Add(MakeShared<FJsonValueObject>(Sample));
        }
        Channel->SetArrayField(TEXT("recent_samples"),Samples);
        Channels.Add(MakeShared<FJsonValueObject>(Channel));
    }
    Report->SetArrayField(TEXT("sensors"),Channels);
    const FString Directory=FPaths::ProjectSavedDir()/TEXT("FactoryProducts");
    const FString File=Directory/(Id+TEXT(".json"));
    FString Json;
    if(!IFileManager::Get().MakeDirectory(*Directory,true)||
        !FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json))||
        !FFileHelper::SaveStringToFile(Json,*File,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
        UE_LOG(LogTemp,Warning,TEXT("PRODUCT_REPORT_WRITE_FAILED %s"),*File);
}

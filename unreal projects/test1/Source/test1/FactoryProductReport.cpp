#include "FactoryChaosSimulation.h"
#include "FactoryRuntime.h"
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

void UFactoryChaosSimulation::RecordRetainedPose(FJsonObject& Row,const FFactoryChaosPart& Part) const
{
    if(!Vehicle.IsValid() || !Part.IsRetainedOn(Vehicle.Get()))return;
    const FTransform InCar=Part.Rigid->VisualPose().GetRelativeTransform(Vehicle->VisualPose());
    const FVector OffsetMm=10.*(InCar.GetLocation()-Part.MountInVehicle.GetLocation());
    const FRotator Tilt=(InCar.GetRotation()*Part.MountInVehicle.GetRotation().Inverse()).Rotator();
    auto Pose=MakeShared<FJsonObject>();
    Pose->SetNumberField(TEXT("x_mm"),OffsetMm.X);
    Pose->SetNumberField(TEXT("y_mm"),OffsetMm.Y);
    Pose->SetNumberField(TEXT("z_mm"),OffsetMm.Z);
    Pose->SetNumberField(TEXT("roll_deg"),Tilt.Roll);
    Pose->SetNumberField(TEXT("pitch_deg"),Tilt.Pitch);
    Pose->SetNumberField(TEXT("yaw_deg"),Tilt.Yaw);
    Row.SetObjectField(TEXT("retained_deviation_vehicle_frame"),Pose);
}

void UFactoryChaosSimulation::WriteProductResult(bool Passed) const
{
    if(!ProductId.IsValid())return;
    // Isolated station and fault-injection runs write their own test reports.
    for(const TCHAR* Flag:{TEXT("FactoryChaosTest"),TEXT("FactoryModuleStationTest"),TEXT("FactoryDoorStationTest"),
        TEXT("FactoryChaosWheelsOnly"),TEXT("FactoryChaosBreakGripTest"),TEXT("FactoryChaosRecoveryTest"),TEXT("FactoryNoGripTest")})
        if(FParse::Param(FCommandLine::Get(),Flag))return;
    auto Report=MakeShared<FJsonObject>();
    RecordPhysicsSettings(*Report);
    const FString Id=ProductId.ToString(EGuidFormats::Digits);
    Report->SetStringField(TEXT("product_id"),Id);
    Report->SetStringField(TEXT("recipe"),TEXT("Camry_fixed_line_front_first_v4"));
    Report->SetBoolField(TEXT("passed"),Passed);
    Report->SetStringField(TEXT("failure"),Failure);
    Report->SetNumberField(TEXT("duration_s"),Clock);
    Report->SetNumberField(TEXT("prepare_wall_s"),PreparationWallSeconds);
    Report->SetNumberField(TEXT("transport_s"),TransferSeconds);
    Report->SetNumberField(TEXT("assembly_and_inspection_s"),AssemblySeconds);
    Report->SetBoolField(TEXT("final_inspection_passed"),FinalInspectionAt>=0.);
    if(FinalInspectionAt>=0.)Report->SetNumberField(TEXT("final_inspection_at_s"),FinalInspectionAt);
    if(LineStage==ELineStage::Outfeed && Vehicle.IsValid())
    {
        const FVector Exit=DoorStation.GetLocation()+RailAxis*300.;
        Report->SetNumberField(TEXT("outfeed_position_error_mm"),10.*FVector::Dist(MeasuredVehicle.GetLocation(),Exit));
        Report->SetNumberField(TEXT("outfeed_carriage_speed_cm_s"),MeasuredCarriageVelocity.Size());
        Report->SetNumberField(TEXT("outfeed_stable_s"),StableTime);
    }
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
    for(const FString Name:{FString(TEXT("전석 조립")),FString(TEXT("후석 조립")),FString(TEXT("고정 유리 장착"))})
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
        const auto& Config=Part->Settings;
        auto Settings=MakeShared<FJsonObject>();
        Settings->SetNumberField(TEXT("travel_speed_ratio"),Config.Travel);
        Settings->SetNumberField(TEXT("approach_speed_ratio"),Config.Approach);
        Settings->SetNumberField(TEXT("return_speed_ratio"),Config.Return);
        Settings->SetNumberField(TEXT("position_tolerance_mm"),Config.PositionMm);
        Settings->SetNumberField(TEXT("angle_tolerance_deg"),Config.AngleDeg);
        Settings->SetNumberField(TEXT("friction_coefficient"),Config.Friction);
        Settings->SetNumberField(TEXT("normal_grip_force_N"),Config.GripN);
        Settings->SetNumberField(TEXT("vacuum_pressure_difference_Pa"),Config.VacuumPa);
        Settings->SetBoolField(TEXT("sensors_connected"),Config.SensorsConnected);
        Row->SetObjectField(TEXT("robot_settings"),Settings);
        Row->SetNumberField(TEXT("contact_planning_wall_s"),Part->ContactPlanWallSeconds);
        if(Source.StartsWith(TEXT("module:Seat_")))Row->SetBoolField(TEXT("used_deployed_seat_route"),Part->bUsedSeatRoute);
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
        RecordRetainedPose(*Row,*Part);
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

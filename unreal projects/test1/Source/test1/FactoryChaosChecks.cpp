#include "FactoryChaosSimulation.h"
#include "FactoryBakedCollision.h"
#include "FactoryCollisionShape.h"
#include "FactoryCabinArm.h"
#include "FactoryPipeline.h"
#include "FactoryPhysicsBody.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "FactoryPhysicsConstraint.h"
#include "FactoryRuntime.h"
#include "FactoryFastCycle.h"
#include "AutonomousAssemblyLine.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Engine/World.h"
#include "Engine/GameViewportClient.h"
#include "EngineUtils.h"

namespace
{
TSharedPtr<FJsonObject> StockPose(const FTransform& T)
{
    auto Out=MakeShared<FJsonObject>();
    const FVector P=T.GetLocation(),S=T.GetScale3D();
    const FQuat Q=T.GetRotation();
    auto Write=[&](const TCHAR* Name,std::initializer_list<double> Numbers)
    {
        TArray<TSharedPtr<FJsonValue>> Values;
        for(double N:Numbers)Values.Add(MakeShared<FJsonValueNumber>(N));
        Out->SetArrayField(Name,Values);
    };
    Write(TEXT("position_cm"),{P.X,P.Y,P.Z});
    Write(TEXT("rotation_xyzw"),{Q.X,Q.Y,Q.Z,Q.W});
    Write(TEXT("scale"),{S.X,S.Y,S.Z});
    return Out;
}

TSharedPtr<FJsonObject> StockVisual(const AFactoryPhysicsBody& Body)
{
    const auto* Root=Body.Visual.Get();
    auto Out=StockPose(Root->GetComponentTransform());
    Out->SetStringField(TEXT("owner"),Root->GetOwner()->GetName());
    Out->SetStringField(TEXT("component"),Root->GetName());
    if(Body.PartId==TEXT("module:Seat_Folding_Bench"))
    {
        TArray<TSharedPtr<FJsonValue>> Surfaces;
        TInlineComponentArray<UStaticMeshComponent*> Meshes(Root->GetOwner());
        for(const auto* M:Meshes)if(M->IsVisible() && M->GetStaticMesh())
        {
            auto Surface=StockPose(M->GetComponentTransform());
            Surface->SetStringField(TEXT("mesh"),M->GetStaticMesh()->GetPathName());
            Surfaces.Add(MakeShared<FJsonValueObject>(Surface));
        }
        Out->SetArrayField(TEXT("surfaces"),Surfaces);
    }
    return Out;
}
class FUnavailableChaosObservationProvider final : public IFactoryChaosObservationProvider
{
public:
    FFactoryChaosObservation Observe(const FString&,double) const override{return {};}
};
}

bool UFactoryChaosSimulation::TickCycleCheck()
{
    auto* R=Runtime();if(!R)return true;
    auto MeasureTrack=[&](bool Initial,double& FixedMotion,double& PalletTravel,double& LateralMotion)
    {
        int32 Count=0;
        if(!Carriage.IsValid() || !Carriage->Visual.IsValid())return false;
        auto Displacement=[&](const FString& Key,const FVector& Point)
        {
            FVector Delta;
            for(int32 Axis=0;Axis<3;++Axis)
            {
                const auto Name=Key+FString::FromInt(Axis);
                if(Initial)TestValues.Add(Name,Point[Axis]);
                Delta[Axis]=Point[Axis]-TestValues.FindRef(Name);
            }
            return Delta;
        };
        TInlineComponentArray<UStaticMeshComponent*> Fixed(R);
        for(const auto* Mesh:Fixed)if(Mesh->ComponentHasTag(TEXT("FactorySkidTrack")))
        {
            ++Count;FixedMotion=FMath::Max(FixedMotion,Displacement(Mesh->GetName(),Mesh->GetComponentLocation()).Size());
        }
        TInlineComponentArray<UStaticMeshComponent*> Pallet(Carriage->Visual->GetOwner());
        for(const auto* Mesh:Pallet)if(Mesh->ComponentHasTag(TEXT("VehiclePallet")) && Mesh->IsVisible())
        {
            const auto D=Displacement(TEXT("pallet"),Mesh->GetComponentLocation());
            PalletTravel=FVector::DotProduct(D,RailAxis);LateralMotion=(D-PalletTravel*RailAxis).Size();
            return Count>2;
        }
        return false;
    };
    if(TestPhase==0)
    {
        TestPhase=1;R->TestAssemblyLine->ConfigureIncidentDemo(0);
        // A fresh ordinary batch uses the stock that the editor/player already staged.
        // Dedicated shifted-supply and recovery experiments retain their full reset.
        const bool ReadyBatch=bStockStaged && R->CanEdit() && !Pipeline &&
            FParse::Param(FCommandLine::Get(),TEXT("FactoryTwoProducts")) && !bRunning;
        if(!ReadyBatch)R->ResetCycle();
        FParse::Value(FCommandLine::Get(),TEXT("FactoryWheelCase="),SingleWheelCase);
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryAutoWheelCycle")))R->SetAutoPathPlanningEnabled(true);
        if(!SingleWheelCase.IsEmpty())
        {
            bStockWheelFixture=FParse::Param(FCommandLine::Get(),TEXT("FactoryStockWheelSupply"));
            R->SetAutoPathPlanningEnabled(!FParse::Param(FCommandLine::Get(),TEXT("FactoryPresetWheelPaths")));
        }
        double Rate=1.;
        if(FParse::Value(FCommandLine::Get(),TEXT("FactoryWheelSpeed="),Rate))
        {
            for(const auto& Task:R->Layout.Tasks)
                if(Task.PartType==TEXT("wheel"))
                    if(auto* Robot=R->Layout.Find(Task.RobotId))
                        Robot->Robot.Travel=Robot->Robot.Approach=Robot->Robot.Return=FMath::Clamp(Rate,.1,1.);
        }
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryNoGripTest")))
        {
            const auto* Task=R->Layout.Tasks.FindByPredicate([](const FFactoryTask& T){return T.Id==TEXT("wheel_fr");});
            if(auto* Robot=Task?R->Layout.Find(Task->RobotId):nullptr)Robot->Robot.GripN=0.;
        }
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryWeakGripRecovery")))
        {
            R->SetAutoPathPlanningEnabled(false);
            const auto* Task=R->Layout.Tasks.FindByPredicate([](const FFactoryTask& T){return T.Id==TEXT("wheel_fl");});
            if(auto* Robot=Task?R->Layout.Find(Task->RobotId):nullptr){Robot->Robot.GripN=80.;Robot->Robot.Friction=.15;}
        }
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryBatchFast")))
        {
            const auto Selection=FactoryFastCycle::Assigned(*R,true);
            UE_LOG(LogTemp,Display,TEXT("P2_FAST_SELECTION enabled=%d assigned=%d"),Selection.Enabled,Selection.Total);
        }
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryTwoProducts")))
        {
            if(FParse::Param(FCommandLine::Get(),TEXT("FactoryBatchPreset")))R->SetAutoPathPlanningEnabled(false);
            if(FParse::Param(FCommandLine::Get(),TEXT("FactoryBatchRobotEdit")))
            {
                const auto* Task=R->Layout.Tasks.FindByPredicate([](const FFactoryTask& T){return T.Id==TEXT("wheel_fl");});
                if(Task && R->SetExperimentRobotValue(Task->RobotId,&FFactoryRobotSettings::Travel,.85,.1,1.))
                    TestValues.Add(TEXT("edit_applied"),.85);
            }
            int32 BatchCount=2;
            FParse::Value(FCommandLine::Get(),TEXT("FactoryBatchCount="),BatchCount);
            BatchCount=FMath::Clamp(BatchCount,2,3);
            TestValues.Add(TEXT("batch_count"),BatchCount);
            int32 BatchRate=1;
            FParse::Value(FCommandLine::Get(),TEXT("FactoryBatchPlayback="),BatchRate);
            if(BatchRate==2 || BatchRate==4)TestValues.Add(TEXT("batch_playback"),BatchRate);
            R->StartTwoVehicleBatch();
            if(BatchCount>2)R->RequestVehicle(BatchCount-2);
        }
        else if(!Start()){Failure=R->Status;R->RunState=EFactoryRunState::Fault;}
        else if(!SingleWheelCase.IsEmpty())
        {
            Jobs.RemoveAll([&](const FFactoryChaosJob& J){return J.Task.Id!=SingleWheelCase;});
            ModuleSequence.Reset();
            if(Jobs.Num()!=1||Jobs[0].Task.PartType!=TEXT("wheel"))Fault(TEXT("단일 휠 작업 ID 불일치"));
        }
        if(R->bAssembleRearSeatAsRow){double Fixed=0.,Travel=0.,Across=0.;MeasureTrack(true,Fixed,Travel,Across);}
        return true;
    }
    if(TestPhase==99)return true;
    const bool SwitchAfterGrip=!SingleWheelCase.IsEmpty()&&FParse::Param(FCommandLine::Get(),TEXT("FactorySwitchWheelModeAfterGrip"));
    if(SwitchAfterGrip&&Jobs.Num()==1&&Jobs[0].Stage==2&&!TestValues.Contains(TEXT("mode_switched")))
    {
        R->SetAutoPathPlanningEnabled(!R->IsAutoPathPlanningEnabled());
        TestValues.Add(TEXT("mode_switched"),1.);
    }
    const bool WheelsOnly=FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosWheelsOnly"));
    const bool WorkerCheck=FParse::Param(FCommandLine::Get(),TEXT("FactorySafetyWorkerCheck"));
    const auto SafetyGroup=[&](const FFactoryChaosPart& Part)->FString
    {
        if(Part.Type==TEXT("wheel") || Part.Type==TEXT("door"))return Part.Type;
        return FFactoryModuleStation::UsesGlassArm(Part.Id)?TEXT("glass"):TEXT("seat");
    };
    if(WorkerCheck && bRunning)
    {
        const UFactoryChaosSimulation* Target=nullptr;
        if(const AActor* Arm=FindSafetyVisitArm(Target))
        {
            const FFactoryChaosPart* Work=nullptr;
            if(Target && Target->LineStage==ELineStage::Cabin && Target->ModuleSequence.IsValidIndex(Target->ModuleIndex))Work=Target->Parts.Find(Target->ModuleSequence[Target->ModuleIndex]);
            else if(Target)for(const auto& Job:Target->Jobs)if(Job.Robot.Get()==Arm && Job.bCommanded && !Job.bComplete){Work=Target->Parts.Find(Job.Task.PartId);break;}
            if(Work && Work->Grip && !Work->Supply)
            {
                const FString Key=TEXT("worker_called_")+SafetyGroup(*Work);
                if(!TestValues.Contains(Key) && CallSafetyWorker())TestValues.Add(Key,Clock);
            }
        }
    }
    if(Pipeline && FParse::Param(FCommandLine::Get(),TEXT("FactoryTwoProducts")))
    {
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryPauseLoadedFollower")) &&
            !TestValues.Contains(TEXT("loaded_follower_resumed")) && R->RunState!=EFactoryRunState::Fault)
        {
            if(const double* At=TestValues.Find(TEXT("loaded_follower_paused")))
            {
                if(GetWorld()->GetTimeSeconds()-*At>=.5)
                {
                    if(ResumeProduction(false))TestValues.Add(TEXT("loaded_follower_resumed"),1.);
                    else Fault(TEXT("후속 차량 파지 중 재개 검증 실패 · ")+R->Status);
                }
            }
            else for(UFactoryChaosSimulation* Product:Following)
            {
                const bool Loaded=Product && Product->Jobs.ContainsByPredicate([Product](const FFactoryChaosJob& J)
                {
                    const auto* P=Product->Parts.Find(J.Task.PartId);
                    return J.Task.PartType==TEXT("wheel") && (J.Stage==3 || J.Stage==4) && J.bCommanded &&
                        P && P->Grip && !P->Supply && !P->bSafetyHeld && !UFactoryPhysicsConstraint::Broken(P->Grip);
                });
                if(Loaded)
                {
                    Stop();
                    TestValues.Add(TEXT("loaded_follower_paused"),GetWorld()->GetTimeSeconds());
                    break;
                }
            }
        }
        return CheckPipelineBatch();
    }
    const bool RecoveryTest=FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosRecoveryTest"));
    const bool BreakTest=FParse::Param(FCommandLine::Get(),TEXT("FactoryChaosBreakGripTest"));
    for(auto& J:Jobs)if(J.Task.Id==TEXT("wheel_fr")&&bRunning)
    {
        auto* P=Parts.Find(J.Task.PartId);
        if(P&&P->Grip&&J.Stage==5&&J.bCommanded&&J.Elapsed>.5&&!J.Robot->IsMotionPlanning()&&!TestValues.Contains(TEXT("injected")))
        {
            if(RecoveryTest)
            {
                // A real external impulse, never a position/velocity overwrite.
                P->Rigid->Body->AddImpulse(FVector(0,0,800)); // 8 N.s
                TestValues.Add(TEXT("injected"),1);
                TestValues.Add(TEXT("injection_time"),Clock);
                TestValues.Add(TEXT("recoveries_before_injection"),J.RecoveryAttempts);
            }
            else if(BreakTest)
            {P->Grip->BreakConstraint();TestValues.Add(TEXT("injected"),1);}
        }
    }
    int WheelCount=0,WheelDone=0,RecoveryCount=0,RightFrontRecoveryCount=0;
    for(const auto& J:Jobs){if(J.Task.PartType==TEXT("wheel")){++WheelCount;WheelDone+=J.bComplete?1:0;}RecoveryCount+=J.RecoveryAttempts;if(J.Task.Id==TEXT("wheel_fr"))RightFrontRecoveryCount=J.RecoveryAttempts;}
    // A later, unrelated retry must not make the impulse test pass.
    if(RecoveryTest&&TestValues.Contains(TEXT("injected"))&&Clock-TestValues[TEXT("injection_time")]<=2
        &&RightFrontRecoveryCount>TestValues[TEXT("recoveries_before_injection")])TestValues.Add(TEXT("impulse_triggered_recovery"),1);
    const bool Single=!SingleWheelCase.IsEmpty();
    const bool WheelsFinished=(WheelsOnly&&WheelCount==4&&WheelDone==4)||(Single&&WheelCount==1&&WheelDone==1);
    const bool LocalBreakObserved=BreakTest&&TestValues.Contains(TEXT("injected"))&&bRunning
        &&Jobs.ContainsByPredicate([](const auto& J){return J.Task.Id==TEXT("wheel_fr")&&J.WheelRecoveryPhase>0;});
    const bool RecoveryStopped=FParse::Param(FCommandLine::Get(),TEXT("FactoryWeakGripRecovery")) &&
        Jobs.ContainsByPredicate([](const auto& J){return J.WheelRecoveryPhase==4;});
    if(R->RunState==EFactoryRunState::Complete||R->RunState==EFactoryRunState::Fault||WheelsFinished||LocalBreakObserved||RecoveryStopped||Clock>(WheelsOnly||Single?400.:3600.))
    {
        bool OK=(R->RunState==EFactoryRunState::Complete&&CompletedTasks==OperationCount()
            &&Jobs.Num()==8&&ModuleSequence.Num()==(R->bAssembleRearSeatAsRow?5:9)
            &&ModuleSequence[0]==TEXT("module:Seat_Front_L") && ModuleSequence[1]==TEXT("module:Seat_Front_R")
            &&(!R->bAssembleRearSeatAsRow || ModuleSequence[2]==AFactoryFoldingBench::PartId)
            &&ModuleIndex==ModuleSequence.Num()&&LineStage==ELineStage::Outfeed)
            ||(WheelsFinished&&R->RunState!=EFactoryRunState::Fault);
        if(RecoveryTest)OK&=TestValues.Contains(TEXT("injected"))&&TestValues.Contains(TEXT("impulse_triggered_recovery"));
        if(BreakTest)OK=LocalBreakObserved&&Failure.IsEmpty()&&R->RunState!=EFactoryRunState::Fault;
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryNoGripTest")))
            OK=R->RunState==EFactoryRunState::Fault && Failure.Contains(TEXT("파지 유지력 없음"))
                && Parts.Contains(TEXT("part_wheel_fr")) && Parts[TEXT("part_wheel_fr")].GripObservedAt<0;
        const bool TwoProducts=FParse::Param(FCommandLine::Get(),TEXT("FactoryTwoProducts"));
        if(OK&&!WheelsOnly&&TwoProducts)
        {
            const FString Key=TEXT("outfeed/")+ProductId.ToString(EGuidFormats::Digits);
            if(R->ExitedVehicles==1)return true;
            bool DifferentFirstVehicle=false;
            for(const auto& Event:TestValues)
                if(Event.Key.StartsWith(TEXT("outfeed/")) && Event.Key!=Key && Event.Value==1.){DifferentFirstVehicle=true;break;}
            OK=R->ExitedVehicles==2 && TestValues.Contains(TEXT("first_exit")) && R->CompletionInterval>0. &&
                DifferentFirstVehicle && ProductId.IsValid() && TestValues.FindRef(Key)==2.;
        }
        const bool FullP2=R->bAssembleRearSeatAsRow&&!WheelsOnly&&!TwoProducts&&SingleWheelCase.IsEmpty();
        int32 Monitored=0;
        bool Dual=false,Track=false;double Fixed=0.,Travel=0.,Across=0.;
        if(FullP2)
        {
            for(const auto& Job:Jobs)if(const auto* P=Parts.Find(Job.Task.PartId);P && P->TravelScans>0 && P->TravelReturns>0)++Monitored;
            for(const auto& Id:ModuleSequence)if(const auto* P=Parts.Find(Id);P && P->TravelScans>0 && P->TravelReturns>0)++Monitored;
            const auto* L=Parts.Find(TEXT("module:Seat_Front_L"));const auto* Right=Parts.Find(TEXT("module:Seat_Front_R"));
            const auto* Bench=Parts.Find(TEXT("module:Seat_Folding_Bench"));
            Dual=L&&Right&&Bench&&L->StationToolId!=0&&Right->StationToolId!=0&&Right->StationToolId!=L->StationToolId &&
                L->StationToolId==Bench->StationToolId && L->SensorRobotId!=Right->SensorRobotId;
            Track=MeasureTrack(false,Fixed,Travel,Across) && Fixed<.01 && Travel>300. && Across<1.;
            OK &= Monitored==OperationCount() && Dual && Track;
        }
        auto Report=MakeShared<FJsonObject>();
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryWeakGripRecovery")))
        {
            const auto* J=Jobs.FindByPredicate([](const FFactoryChaosJob& Job){return Job.Task.Id==TEXT("wheel_fl");});
            const auto* P=J?Parts.Find(J->Task.PartId):nullptr;
            const bool Replaced=J && P && J->WheelReplacementCount==1 && J->bComplete && P->Rigid.IsValid() &&
                P->Rigid->PartId.EndsWith(TEXT(".replacement.1")) && P->IsRetainedOn(Vehicle.Get()) && P->bHomeConfirmed;
            Report->SetBoolField(TEXT("replacement_wheel_installed_and_arm_returned"),Replaced);OK&=Replaced;
            Report->SetStringField(TEXT("wheel_recovery"),WheelRecoverySummary());
        }
        if(WorkerCheck)
        {
            auto Visits=MakeShared<FJsonObject>();
            for(const FString Group:{FString(TEXT("wheel")),FString(TEXT("seat")),FString(TEXT("glass")),FString(TEXT("door"))})
            {
                if(WheelsOnly && Group!=TEXT("wheel"))continue;
                bool Resumed=false;
                for(const auto& It:Parts)if(SafetyGroup(It.Value)==Group && It.Value.SafetyStops>0 &&
                    It.Value.SafetyResumes==It.Value.SafetyStops && It.Value.SafetyHoldSeconds>0. && It.Value.bMounted)Resumed=true;
                const bool Verified=TestValues.Contains(TEXT("worker_called_")+Group) && Resumed;
                Visits->SetBoolField(Group,Verified);OK&=Verified;
            }
            Report->SetObjectField(TEXT("worker_hold_resume_and_mount"),Visits);
        }
        Report->SetBoolField(TEXT("success"),OK);Report->SetStringField(TEXT("status"),R->Status);
        if(FullP2)
        {
            Report->SetNumberField(TEXT("maximum_fixed_rail_displacement_cm"),Fixed);
            Report->SetNumberField(TEXT("pallet_travel_cm"),Travel);
            Report->SetNumberField(TEXT("pallet_off_axis_cm"),Across);
            Report->SetBoolField(TEXT("vehicle_track_pass"),Track);
            Report->SetNumberField(TEXT("operations_with_depth_returns"),Monitored);
            Report->SetBoolField(TEXT("distinct_seat_wrists_and_correct_rear_owner"),Dual);
        }
        if(TwoProducts)
        {
            TArray<TSharedPtr<FJsonValue>> Exited;
            for(int32 Index=1;Index<=2;++Index)
                for(const auto& Entry:TestValues)
                    if(Entry.Key.StartsWith(TEXT("outfeed/")) && Entry.Value==Index)
                        Exited.Add(MakeShared<FJsonValueString>(Entry.Key.RightChop(8)));
            Report->SetArrayField(TEXT("exited_product_ids"),Exited);
        }
        RecordPhysicsSettings(*Report);
        RecordExperimentSettings(*Report);
        Report->SetStringField(TEXT("test_case"),FParse::Param(FCommandLine::Get(),TEXT("FactoryNoGripTest"))?TEXT("zero_grip_setting"):BreakTest?TEXT("broken_grip_local_recovery"):RecoveryTest?TEXT("physical_impulse_recovery"):WheelsOnly?TEXT("four_wheels"):TEXT("full_cycle"));
        Report->SetNumberField(TEXT("wheel_tasks_completed"),WheelDone);Report->SetNumberField(TEXT("recovery_attempts"),RecoveryCount);
        Report->SetBoolField(TEXT("fault_injected"),TestValues.Contains(TEXT("injected")));
        Report->SetBoolField(TEXT("impulse_triggered_recovery"),TestValues.Contains(TEXT("impulse_triggered_recovery")));
        Report->SetStringField(TEXT("summary"),Summary());Report->SetNumberField(TEXT("seconds"),Clock);
        TArray<TSharedPtr<FJsonValue>> RobotRows;
        for(auto Robot:Robots)if(Robot.IsValid())
        {
            if(Single&&(Jobs.Num()!=1||Robot!=Jobs[0].Robot))continue;
            auto O=MakeShared<FJsonObject>();TArray<double> Q,V;Robot->ChaosPhysics->ReadState(Q,V);
            FTransform FK;FRobotKinematics::ForwardKinematics(Robot->GetDefinitions(),Q,Robot->ToolInLastJointCm,FK);FK*=Robot->GetActorTransform();
            O->SetStringField(TEXT("robot"),Robot->GetName());O->SetStringField(TEXT("actual_tcp"),Robot->GetTCPWorld().ToString());
            O->SetNumberField(TEXT("speed_fraction"),Robot->FactorySpeedFraction);
            O->SetNumberField(TEXT("peak_commanded_joint_speed_deg_s"),Robot->PeakCommandedJointSpeedDegPerSec);
            O->SetNumberField(TEXT("peak_observed_joint_speed_deg_s"),Robot->PeakMeasuredJointSpeedDegPerSec);
            O->SetNumberField(TEXT("constraint_tcp_residual_cm"),FVector::Distance(FK.GetLocation(),Robot->GetTCPWorld().GetLocation()));
            O->SetNumberField(TEXT("constraint_tcp_residual_deg"),FMath::RadiansToDegrees(FK.GetRotation().AngularDistance(Robot->GetTCPWorld().GetRotation())));
            O->SetStringField(TEXT("last_status"),Robot->LastStatus);RobotRows.Add(MakeShared<FJsonValueObject>(O));
            O->SetStringField(TEXT("tool_contact"),Robot->ChaosPhysics->Links.Last()->LastContact);
            O->SetStringField(TEXT("tool_impulse_Ns"),Robot->ChaosPhysics->Links.Last()->LastImpulseNs.ToString());
        }
        Report->SetArrayField(TEXT("robots"),RobotRows);
        TArray<TSharedPtr<FJsonValue>> JobRows;
        for(const auto& J:Jobs)
        {
            auto O=MakeShared<FJsonObject>();O->SetStringField(TEXT("task"),J.Task.Id);
            O->SetNumberField(TEXT("stage"),J.Stage);O->SetNumberField(TEXT("elapsed"),J.Elapsed);
            O->SetBoolField(TEXT("complete"),J.bComplete);O->SetNumberField(TEXT("recovery_attempts"),J.RecoveryAttempts);
            JobRows.Add(MakeShared<FJsonValueObject>(O));
        }
        Report->SetStringField(TEXT("product_id"),ProductId.ToString());
        Report->SetNumberField(TEXT("requested_operations"),OperationCount());
        Report->SetNumberField(TEXT("completed_operations"),CompletedTasks);
        int32 Reused=0,Online=0;for(auto Robot:Robots)if(Robot.IsValid()){Reused+=Robot->TaughtRouteHits;Online+=Robot->PlannedRouteCount;}
        Report->SetNumberField(TEXT("taught_route_hits"),Reused);
        Report->SetNumberField(TEXT("online_plans"),Online);
        Report->SetNumberField(TEXT("exited_vehicles"),R->ExitedVehicles);
        Report->SetNumberField(TEXT("cycle_interval_s"),R->CompletionInterval);
        Report->SetStringField(TEXT("active_module"),ModuleSequence.IsValidIndex(ModuleIndex)?ModuleSequence[ModuleIndex]:FString());
        Report->SetStringField(TEXT("station_status"),ModuleSequence.IsValidIndex(ModuleIndex)?Handler(ModuleSequence[ModuleIndex]).Status:FString());
        Report->SetNumberField(TEXT("line_stage"),static_cast<int>(LineStage));
        Report->SetArrayField(TEXT("jobs"),JobRows);
        TArray<TSharedPtr<FJsonValue>> Rows;
        for(const auto& P:Parts)
        {
            if(Single&&(Jobs.Num()!=1||P.Key!=Jobs[0].Task.PartId))continue;
            auto O=MakeShared<FJsonObject>();O->SetStringField(TEXT("id"),P.Key);O->SetNumberField(TEXT("error_mm"),P.Value.ErrorMm);O->SetNumberField(TEXT("speed_mps"),P.Value.SpeedMps);
            RecordPartMeasurements(*O,P.Value);
            O->SetNumberField(TEXT("grip_observed_at_s"),P.Value.GripObservedAt);
            O->SetNumberField(TEXT("mounted_observed_at_s"),P.Value.MountedObservedAt);
            O->SetNumberField(TEXT("max_displacement_while_held_cm"),P.Value.CarriedDistanceCm);
            if(P.Value.Rigid.IsValid())
            {O->SetStringField(TEXT("contact"),P.Value.Rigid->LastContact);O->SetStringField(TEXT("contact_impulse_Ns"),P.Value.Rigid->LastImpulseNs.ToString());O->SetStringField(TEXT("body_position"),P.Value.Rigid->GetActorLocation().ToString());}
            if(auto* Grip=Cast<UFactoryPhysicsConstraint>(P.Value.Grip))
            {O->SetBoolField(TEXT("solver_break_event"),Grip->bSolverBroken);O->SetNumberField(TEXT("grip_anchor_separation_cm"),Grip->AnchorSeparationCm);}
            Rows.Add(MakeShared<FJsonValueObject>(O));
        }
        Report->SetArrayField(TEXT("parts"),Rows);
        if(Single)
        {
            auto Evidence=MakeShared<FJsonObject>();const bool Verified=RecordWheelCase(*Evidence);
            const bool ExpectedAuto=!FParse::Param(FCommandLine::Get(),TEXT("FactoryPresetWheelPaths"));
            const bool Switched=TestValues.Contains(TEXT("mode_switched"));
            Evidence->SetBoolField(TEXT("switched_after_grip"),Switched);
            OK=OK&&Verified&&Jobs.Num()==1&&Parts.FindChecked(Jobs[0].Task.PartId).AutomaticPath.IsSet()&&Parts.FindChecked(Jobs[0].Task.PartId).AutomaticPath.GetValue()==ExpectedAuto
                &&(!SwitchAfterGrip||(Switched&&R->IsAutoPathPlanningEnabled()!=ExpectedAuto));
            Report->SetObjectField(TEXT("assembly"),Evidence);
            Report->SetBoolField(TEXT("success"),OK);Report->SetStringField(TEXT("test_case"),SingleWheelCase);
        }
        FString Json;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json));
        double TestedRate=1.;
        const bool SpeedCase=FParse::Value(FCommandLine::Get(),TEXT("FactoryWheelSpeed="),TestedRate);
        const auto Name=SpeedCase?TEXT("FactoryWheelSpeedReport.json"):FParse::Param(FCommandLine::Get(),TEXT("FactoryNoGripTest"))
            ?TEXT("FactoryZeroGripReport.json"):R->bAssembleRearSeatAsRow?TEXT("FactoryP2ChaosCycleReport.json"):TEXT("FactoryChaosCycleReport.json");
        FString ReportName=Name;
        if(Single)
        {
            ReportName=TEXT("FactoryWheelCase_")+SingleWheelCase;
            if(FParse::Param(FCommandLine::Get(),TEXT("FactoryPresetWheelPaths")))ReportName+=TEXT("_Preset");
            if(bStockWheelFixture)ReportName+=TEXT("_Stock");
            ReportName+=TEXT(".json");
        }
        const bool EditorWheelCheck=FParse::Param(FCommandLine::Get(),TEXT("FactoryWheelPIE"));
        if(WorkerCheck)ReportName=WheelsOnly?TEXT("FactorySafetyWorkerWheels.json"):TEXT("FactorySafetyWorkerCycle.json");
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryWeakGripRecovery")))ReportName=TEXT("FactoryWeakGripReplacement.json");
        if(EditorWheelCheck)ReportName=R->bAssembleRearSeatAsRow?TEXT("FactoryP2WheelsPIE.json"):TEXT("FactoryWheelsPIE.json");
        FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/ReportName));
        TestPhase=99;
        if(!EditorWheelCheck)FPlatformMisc::RequestExitWithStatus(false,OK?0:1);
        return true;
    }
    return false;
}

bool UFactoryChaosSimulation::CheckPipelineBatch()
{
    auto* R=Runtime();
    const int32 Expected=FMath::RoundToInt(TestValues.FindChecked(TEXT("batch_count")));
    const auto& Exits=Pipeline->Shipments;
    if(const double* BatchRate=TestValues.Find(TEXT("batch_playback")))
    {
        // Reproduce the reported follower seat at the ordinary playback rate
        // while allowing the other production stages to use the normal UI speed control.
        const bool FollowerSeat=Following.ContainsByPredicate([](const UFactoryChaosSimulation* Product)
        {
            return Product && Product->bRunning && Product->LineNumber==2 && Product->LineStage==ELineStage::Cabin &&
                Product->ModuleSequence.IsValidIndex(Product->ModuleIndex) &&
                Product->ModuleSequence[Product->ModuleIndex]==TEXT("module:Seat_Front_L");
        });
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryRenderFollowerSeat")))
        {
            if(auto* Viewport=GetWorld()->GetGameViewport())
            {
                Viewport->bDisableWorldRendering=!FollowerSeat;
                if(FollowerSeat && !Viewport->bDisableWorldRendering)TestValues.Add(TEXT("follower_seat_rendered"),1.);
            }
        }
        const int32 Rate=FollowerSeat?1:FMath::RoundToInt(*BatchRate);
        if(R->PlaybackRate!=Rate)R->ApplyPlaybackRate(Rate);
        if(FollowerSeat)TestValues.Add(TEXT("follower_seat_at_1x"),1.);
    }
    const double Dt=GetWorld()->GetDeltaSeconds();
    if(Dt>0.)
    {
        double& Min=TestValues.FindOrAdd(TEXT("batch_min_step_s"));
        Min=Min>0.?FMath::Min(Min,Dt):Dt;
        double& Max=TestValues.FindOrAdd(TEXT("batch_max_step_s"));
        Max=FMath::Max(Max,Dt);
    }
    if(R->RunState!=EFactoryRunState::Fault && R->ExitedVehicles<Expected)return false;
    TSet<FGuid> Unique;
    bool InOrder=true;
    for(int32 I=0;I<Exits.Num();++I)
    {
        Unique.Add(Exits[I].Id);
        if(I>0)InOrder &= Exits[I].Entry<Exits[I-1].Exit && Exits[I-1].Exit<Exits[I].Exit;
    }
    const bool OK=R->RunState!=EFactoryRunState::Fault && Exits.Num()==Expected && Unique.Num()==Expected && InOrder &&
        Pipeline->PeakInLine>=Expected && Pipeline->WorkOverlap>0. && Pipeline->MinPitch>=Pipeline->RequiredPitch-2. &&
        R->ExitedVehicles==Expected;
    auto Report=MakeShared<FJsonObject>();RecordPhysicsSettings(*Report);
    Report->SetBoolField(TEXT("success"),OK);
    Report->SetStringField(TEXT("test_case"),Expected==2?TEXT("p2_shared_stations_two_products"):TEXT("p2_shared_stations_three_products"));
    Report->SetNumberField(TEXT("requested_vehicles"),Expected);
    Report->SetBoolField(TEXT("follower_seat_rendered"),TestValues.Contains(TEXT("follower_seat_rendered")));
    Report->SetBoolField(TEXT("follower_seat_at_1x"),TestValues.Contains(TEXT("follower_seat_at_1x")));
    Report->SetNumberField(TEXT("min_world_step_s"),TestValues.FindRef(TEXT("batch_min_step_s")));
    Report->SetNumberField(TEXT("max_world_step_s"),TestValues.FindRef(TEXT("batch_max_step_s")));
    Report->SetStringField(TEXT("status"),R->Status);Report->SetNumberField(TEXT("exited_vehicles"),R->ExitedVehicles);
    Report->SetNumberField(TEXT("cycle_interval_s"),R->CompletionInterval);
    Report->SetNumberField(TEXT("peak_vehicles_on_line"),Pipeline->PeakInLine);
    Report->SetNumberField(TEXT("simultaneous_grip_s"),Pipeline->WorkOverlap);
    Report->SetNumberField(TEXT("reserved_pitch_cm"),Pipeline->RequiredPitch);
    if(Pipeline->PeakInLine>1)Report->SetNumberField(TEXT("min_measured_pitch_cm"),Pipeline->MinPitch);
    TArray<TSharedPtr<FJsonValue>> Ids,Times;
    for(const auto& S:Exits)
    {
        const auto Id=S.Id.ToString(EGuidFormats::Digits);
        Ids.Add(MakeShared<FJsonValueString>(Id));
        auto T=MakeShared<FJsonObject>();T->SetStringField(TEXT("product_id"),Id);
        T->SetNumberField(TEXT("infeed_line_s"),S.Entry);T->SetNumberField(TEXT("outfeed_line_s"),S.Exit);
        Times.Add(MakeShared<FJsonValueObject>(T));
    }
    Report->SetBoolField(TEXT("automatic_requested"),R->IsAutoPathPlanningEnabled());
    Report->SetBoolField(TEXT("fast_requested"),FParse::Param(FCommandLine::Get(),TEXT("FactoryBatchFast")));
    Report->SetNumberField(TEXT("edited_travel"),TestValues.FindRef(TEXT("edit_applied")));
    Report->SetBoolField(TEXT("loaded_follower_resumed"),TestValues.Contains(TEXT("loaded_follower_resumed")));
    Report->SetArrayField(TEXT("exited_product_ids"),Ids);Report->SetArrayField(TEXT("products_on_line"),Times);
    FString Json;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json));
    FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/TEXT("FactoryP2PipelineReport.json")));
    TestPhase=99;FPlatformMisc::RequestExitWithStatus(false,OK?0:1);return true;
}

void UFactoryChaosSimulation::TickChecks(double Dt)
{
    auto Check=[&](const TCHAR* Name,bool Pass){TestResults.Add({Name,Pass});UE_LOG(LogTemp,Display,TEXT("CHAOS_CHECK %s %s"),Name,Pass?TEXT("PASS"):TEXT("FAIL"));};
    auto Finish=[&]()
    {
        bool OK=true;TArray<TSharedPtr<FJsonValue>> Rows;
        for(auto& C:TestResults){auto O=MakeShared<FJsonObject>();O->SetStringField(TEXT("check"),C.Key);O->SetBoolField(TEXT("passed"),C.Value);Rows.Add(MakeShared<FJsonValueObject>(O));OK&=C.Value;}
        auto Report=MakeShared<FJsonObject>();Report->SetBoolField(TEXT("success"),OK);Report->SetArrayField(TEXT("checks"),Rows);
        RecordPhysicsSettings(*Report);
        auto Values=MakeShared<FJsonObject>();for(auto& V:TestValues)Values->SetNumberField(V.Key,V.Value);Report->SetObjectField(TEXT("measurements"),Values);
        Report->SetStringField(TEXT("scope"),TEXT("Real world-stepped Chaos integration; proxy geometry and assumed parameters. Not OEM accuracy or full assembly acceptance."));
        FString Json;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json));
        const TCHAR* ReportFile=Runtime()->bAssembleRearSeatAsRow?TEXT("FactoryP2StockPhysicsReport.json"):TEXT("FactoryChaosReport.json");
        FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/ReportFile));
        for(auto B:TestBodies)if(B.IsValid())B->Destroy();AFactoryPhysicsBody::Release(TestHold);AFactoryPhysicsBody::Release(TestBreak);
        TestPhase=99;FPlatformMisc::RequestExitWithStatus(false,OK?0:1);
    };
    if(TestPhase==99)return;
    if(TestPhase==0)
    {
        auto* R=Runtime();if(!R||!R->TestAssemblyLine)return;
        R->TestAssemblyLine->ConfigureIncidentDemo(0);
        TMap<FString,TWeakObjectPtr<AFactoryPhysicsBody>> Staged;
        if(R->bAssembleRearSeatAsRow)
        {
            // Leave the normal map idle across actual physics frames before issuing the first order.
            TestTime+=Dt;
            if(TestTime<.5)return;
            const bool Ready=IsStockStaged() && Vehicle.IsValid() && !ProductId.IsValid() && !bRunning && Clock==0.;
            Check(TEXT("first_stock_waits_for_order"),Ready);
            if(!Ready){UE_LOG(LogTemp,Error,TEXT("STOCK_SETUP %s"),*R->Status);Finish();return;}
            const auto Chassis=Vehicle->VisualPose();
            bool InNests=true;
            auto Stock=MakeShared<FJsonObject>();
            Stock->SetObjectField(TEXT("vehicle_1"),StockVisual(*Vehicle.Get()));
            Stock->SetObjectField(TEXT("carriage"),StockVisual(*Carriage.Get()));
            for(const auto& Pair:Parts)
            {
                const auto& P=Pair.Value;
                if(!P.Supply)continue;
                Staged.Add(P.Id,P.Rigid);
                FTransform Inlet=P.SupplyDatum;
                Inlet.AddToTranslation(-P.FeedAxis*35.);
                const auto* B=P.Rigid.Get();
                InNests &= B && !B->Body->IsSimulatingPhysics() && B->Visual.IsValid()
                    && B->Visual->GetComponentTransform().Equals(Inlet,.01) && !B->Visual->GetOwner()->IsHidden()
                    && FVector::Dist(Inlet.GetLocation(),(P.MountInVehicle*Chassis).GetLocation())>80.;
                if(B && B->Visual.IsValid())Stock->SetObjectField(P.Id,StockVisual(*B));
            }
            Check(TEXT("all_13_physical_loads_already_in_separate_nests"),InNests && Staged.Num()==13);
            Check(TEXT("empty_chassis_waits_at_infeed"),!Vehicle->Body->IsSimulatingPhysics() &&
                FVector::Dist(Chassis.GetLocation(),WheelStation.GetLocation())>100.);
            TestValues.Add(TEXT("staged_supply_count"),Staged.Num());
            TestValues.Add(TEXT("stock_preparation_before_order_wall_s"),PreparationWallSeconds);
            FString Json;FJsonSerializer::Serialize(Stock,TJsonWriterFactory<>::Create(&Json));
            FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/TEXT("FactoryP2InitialStock.json")));
            if (FParse::Param(FCommandLine::Get(), TEXT("FactoryStockOnly")))
            {
                // Only survey the surfaces used by the production cameras. A live
                // exposure still measures current visibility, occlusion and pose.
                if(FactoryBakedCollision::IsBaking() || FParse::Param(FCommandLine::Get(),TEXT("FactoryRequireBaked")))
                {
                    TSet<AFactoryCabinArm*> Arms;
                    for (const auto& Entry : Staged)
                        if (auto* Arm = R->CabinArmFor(Entry.Key)) Arms.Add(Arm);
                    bool ToolsReady = !Arms.IsEmpty();
                    for (auto* Arm : Arms)
                    {
                        auto* Tool = FFactoryModuleStation::CreateParkedTool(R, *Arm, Arm->Home());
                        ToolsReady &= IsValid(Tool);
                        if (Tool) Tool->Destroy();
                    }
                    Check(TEXT("cabin_tool_geometry"), ToolsReady);
                    const auto* Rear = Parts.Find(AFactoryFoldingBench::PartId);
                    Check(TEXT("rear_bench_hinge_geometry"), Rear && FoldingBench.IsValid() && FoldingBench->PrepareDeploymentShapes(*Rear));
                    Vehicle->OpticalLandmarks();
                    for(const auto& Entry:Staged)if(Entry.Value.IsValid())Entry.Value->OpticalLandmarks();
                }
                TestValues.Add(TEXT("collision_native_loads"), FactoryBakedCollision::LoadedCount());
                TestValues.Add(TEXT("collision_runtime_cooks"), FactoryBakedCollision::CookCount());
                if (FParse::Param(FCommandLine::Get(), TEXT("FactoryRequireBaked")))
                    Check(TEXT("packaged_stock_uses_only_baked_collision"), FactoryBakedCollision::LoadedCount()>0 && FactoryBakedCollision::CookCount()==0);
                if(FParse::Param(FCommandLine::Get(),TEXT("FactoryExportMeshRevisions")))
                    Check(TEXT("exported_authoring_geometry_revisions"),UFactoryCollisionShape::ExportMeshRevisions());
                Finish();
                return;
            }
            TestTime=0.;
        }
        else R->ResetCycle();
        const FString SettingsTest=TEXT("FactoryExperimentSettings_test.json");
        TArray<FString> RobotIds;for(const auto& Item:R->Layout.Items)if(Item.Kind==EFactoryItemKind::ArticulatedRobot)RobotIds.Add(Item.Id);
        R->PinRobotBaseline();
        if(RobotIds.Num()>=2)
        {
            const double Other=R->Layout.Find(RobotIds[1])->Robot.Travel;
            const double Original=R->Layout.Find(RobotIds[0])->Robot.Travel;
            Check(TEXT("robot_speed_edit_isolated_to_selected_robot"),R->SetExperimentRobotValue(RobotIds[0],&FFactoryRobotSettings::Travel,.65,.1,1.)&&
                FMath::IsNearlyEqual(R->Layout.Find(RobotIds[0])->Robot.Travel,.65)&&FMath::IsNearlyEqual(R->Layout.Find(RobotIds[1])->Robot.Travel,Other));
            Check(TEXT("robot_speed_rejects_out_of_range"),!R->SetExperimentRobotValue(RobotIds[0],&FFactoryRobotSettings::Travel,2.,.1,1.)&&FMath::IsNearlyEqual(R->Layout.Find(RobotIds[0])->Robot.Travel,.65));
            Check(TEXT("robot_speed_baseline_restore_isolated"),R->RestoreRobotBaseline(RobotIds[0])&&FMath::IsNearlyEqual(R->Layout.Find(RobotIds[0])->Robot.Travel,Original)&&FMath::IsNearlyEqual(R->Layout.Find(RobotIds[1])->Robot.Travel,Other));
        }
        else Check(TEXT("robot_speed_test_has_two_robots"),false);
        ContactFriction=.4;ContactRestitution=.1;
        Check(TEXT("experiment_settings_save"),SaveExperimentSettings(SettingsTest));
        ContactFriction=.9;ContactRestitution=.2;
        Check(TEXT("experiment_settings_roundtrip"),LoadExperimentSettings(SettingsTest)&&
            FMath::IsNearlyEqual(ContactFriction,.4)&&FMath::IsNearlyEqual(ContactRestitution,.1));
        auto Invalid=MakeShared<FJsonObject>();RecordExperimentSettings(*Invalid);
        auto InvalidValues=Invalid->GetObjectField(TEXT("experiment_settings"));
        InvalidValues->SetNumberField(TEXT("contact_friction"),.8);
        InvalidValues->SetNumberField(TEXT("sensor_max_age_s"),.005);
        FString InvalidJson;FJsonSerializer::Serialize(Invalid,TJsonWriterFactory<>::Create(&InvalidJson));
        FFileHelper::SaveStringToFile(InvalidJson,*(FPaths::ProjectSavedDir()/SettingsTest));
        Check(TEXT("experiment_invalid_load_is_atomic"),!LoadExperimentSettings(SettingsTest)&&FMath::IsNearlyEqual(ContactFriction,.4));
        const double ValidAge=MaxSampleAge;MaxSampleAge=.005;
        Check(TEXT("experiment_invalid_save_rejected"),!SaveExperimentSettings(SettingsTest));MaxSampleAge=ValidAge;
        SaveExperimentSettings(SettingsTest);
        PinExperimentBaseline();ContactFriction=.8;
        Check(TEXT("experiment_baseline_detects_changes"),ExperimentDifferenceText().Contains(TEXT("0.8")));
        Check(TEXT("experiment_baseline_restores_conditions"),RestoreExperimentBaseline()&&FMath::IsNearlyEqual(ContactFriction,.4));
        if(R->bAssembleRearSeatAsRow){ChassisMassKg+=20.;CarriageMassKg+=15.;VacuumPressurePa=54000.;}
        const bool Prepared=Start();Check(TEXT("factory_physical_scene_created"),Prepared);
        if(R->bAssembleRearSeatAsRow&&Prepared)
            Check(TEXT("staged_stock_applies_order_mass_and_vacuum"),
                FMath::IsNearlyEqual(double(Vehicle->Body->GetMass()),ChassisMassKg-FFactoryFrontSeatAttachments::LeftPatchKg-FFactoryFrontSeatAttachments::RightPatchKg,.03)
                &&FMath::IsNearlyEqual(double(Carriage->Body->GetMass()),CarriageMassKg,.01) && ActualVacuumPressurePa==VacuumPressurePa);
        Check(TEXT("experiment_running_edits_rejected"),!SaveExperimentSettings(SettingsTest)&&!LoadExperimentSettings(SettingsTest));
        if(!RobotIds.IsEmpty())Check(TEXT("robot_speed_edit_and_restore_locked_during_run"),!R->SetExperimentRobotValue(RobotIds[0],&FFactoryRobotSettings::Travel,.5,.1,1.)&&!R->RestoreRobotBaseline(RobotIds[0]));
        if(!Prepared){UE_LOG(LogTemp,Error,TEXT("CHAOS_SETUP %s"),*R->Status);Finish();return;}
        if(R->bAssembleRearSeatAsRow)
        {
            bool Same=ProductId.IsValid() && !IsStockStaged();
            for(const auto& Pair:Staged)
            {
                const auto* P=Parts.Find(Pair.Key);
                Same &= Pair.Value.IsValid() && P && P->Rigid==Pair.Value && P->Rigid->Body->IsSimulatingPhysics();
            }
            Check(TEXT("first_order_activates_the_same_13_bodies"),Same);
        }
        TestPhase=R->bAssembleRearSeatAsRow?5:6;
        TestTime=0.;
        if(TestPhase==5)TestValues.Add(TEXT("chassis_at_order_x_cm"),Vehicle->VisualPose().GetLocation().X);
    }
    if(TestPhase==5)
    {
        // Eleven nests feed immediately. Two front door carriers must stay upstream of the occupied aisle.
        StepProduct(Dt);
        TestTime+=Dt;
        int32 Arrived=0;
        for(const auto& Pair:Parts)if(Pair.Value.bFeedArrived)++Arrived;
        if(bRunning && Arrived<11 && TestTime<32.)return;
        int32 WaitingFront=0;
        for(const auto& J:Jobs)if(RearDoorPending(J.Task.Id))
        {
            const auto* P=Parts.Find(J.Task.PartId);
            if(P && !P->bFeedArrived && P->Supply && P->Rigid.IsValid() &&
                FVector::Dist(P->Rigid->Body->GetComponentLocation(),P->FeedGoal-P->FeedAxis*35.)<.1)++WaitingFront;
        }
        const double Travel=FMath::Abs(Vehicle->VisualPose().GetLocation().X-TestValues[TEXT("chassis_at_order_x_cm")]);
        const bool Moved=bRunning && Arrived==11 && WaitingFront==2 && Travel>1.;
        Check(TEXT("available_feeds_arrive_and_front_doors_hold_upstream"),Moved);
        TestValues.Add(TEXT("pickup_sensors_confirmed"),Arrived);
        TestValues.Add(TEXT("pickup_sensors_confirmed_sim_s"),Clock);
        TestValues.Add(TEXT("chassis_travel_by_last_arrival_cm"),Travel);
        if(!Moved){UE_LOG(LogTemp,Error,TEXT("STOCK_FEEDS %s"),*Failure);Finish();return;}
        TestPhase=6;
    }
    if(TestPhase==6)
    {
        Check(TEXT("experiment_run_captures_inputs"),ExperimentRuns.Num()==1&&FMath::IsNearlyEqual(ExperimentRuns.Last().Conditions.FindRef(TEXT("contact_friction")),.4));
        Check(TEXT("experiment_baseline_locked_during_run"),!RestoreExperimentBaseline());
        const double SnapshotFriction=ContactFriction;ContactFriction=.9;
        Check(TEXT("experiment_history_inputs_are_immutable"),FMath::IsNearlyEqual(ExperimentRuns.Last().Conditions.FindRef(TEXT("contact_friction")),.4));
        ContactFriction=SnapshotFriction;
        Check(TEXT("experiment_export_rejects_running_snapshot"),!ExportExperimentRuns(TEXT("FactoryExperimentRuns_test.json")));
        FinishExperimentRun(TEXT("사용자 정지"));FinishExperimentRun(TEXT("공정 이상"),TEXT("test reason"));
        Check(TEXT("experiment_result_updates_without_duplicates"),ExperimentRuns.Num()==1&&ExperimentRuns.Last().Outcome==TEXT("공정 이상")&&ExperimentRuns.Last().Reason==TEXT("test reason"));
        bRunning=false;
        Check(TEXT("experiment_export_saved"),ExportExperimentRuns(TEXT("FactoryExperimentRuns_test.json")));
        FString Exported;TSharedPtr<FJsonObject> ExportRoot;
        const bool ReadExport=FFileHelper::LoadFileToString(Exported,*(FPaths::ProjectSavedDir()/TEXT("FactoryExperimentRuns_test.json")))&&
            FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Exported),ExportRoot)&&ExportRoot.IsValid();
        Check(TEXT("experiment_export_preserves_conditions_and_result"),ReadExport&&ExportRoot->GetArrayField(TEXT("runs")).Num()==1&&
            ExportRoot->GetArrayField(TEXT("runs"))[0]->AsObject()->GetStringField(TEXT("reason"))==TEXT("test reason")&&
            FMath::IsNearlyEqual(ExportRoot->GetArrayField(TEXT("runs"))[0]->AsObject()->GetObjectField(TEXT("conditions"))->GetNumberField(TEXT("contact_friction")),.4));
        bool Materials=true;
        for(auto B:Bodies)Materials&=B.IsValid()&&B->Material&&
            FMath::IsNearlyEqual(double(B->Material->Friction),ContactFriction,1.e-6)&&
            FMath::IsNearlyEqual(double(B->Material->Restitution),ContactRestitution,1.e-6);
        Check(TEXT("experiment_material_settings_applied_to_product_bodies"),Materials);
        Check(TEXT("all_registered_parts_have_chaos_bodies"),Parts.Num()>=8&&BodyCount>=34);
        bool CheckedProductMount=false;
        for(const auto& Entry:Parts)
        {
            const auto& Installed=Entry.Value;
            if(!Installed.bMounted)continue;
            CheckedProductMount=Installed.IsRetainedOn(Vehicle.Get())&&!Installed.IsRetainedOn(Carriage.Get());
            break;
        }
        Check(TEXT("joint_must_join_part_to_its_own_vehicle"),CheckedProductMount);
        bool Dynamic=true;for(auto B:Bodies)Dynamic&=B.IsValid()&&B->Body->IsSimulatingPhysics();
        for(auto Robot:Robots)Dynamic&=Robot.IsValid()&&Robot->ChaosPhysics->Active();
        Check(TEXT("vehicle_parts_and_robot_links_simulate"),Dynamic);
        bool Iterations=true;
        for(auto B:Bodies)Iterations&=B.IsValid()&&B->Body->BodyInstance.GetPositionSolverIterationCount()>=16&&B->Body->BodyInstance.GetVelocitySolverIterationCount()>=8;
        for(auto Robot:Robots)for(auto B:Robot->ChaosPhysics->Links)Iterations&=B->Body->BodyInstance.GetPositionSolverIterationCount()==32&&B->Body->BodyInstance.GetProjectionSolverIterationCount()==0;
        Check(TEXT("per_body_solver_iteration_overrides_are_enabled"),Iterations);
        const auto& Part=Parts[TEXT("part_wheel_fl")];
        FTransform Distant=Part.Rigid->VisualPose();Distant.AddToTranslation(FVector(0,0,100));
        Check(TEXT("distant_contact_cannot_create_grip"),!Part.Rigid->InCaptureRegion(FTransform::Identity,Distant,1,3));
        TestValues.Add(TEXT("body_count"),BodyCount);TestValues.Add(TEXT("module_count"),Parts.Num());
        TestValues.Add(TEXT("carriage_start_x"),Carriage->Body->GetComponentLocation().X);
        UE_LOG(LogTemp,Display,TEXT("CHAOS_GEOMETRY carriage=%s extent=%s visual=%s"),*Carriage->GetActorTransform().ToString(),*Carriage->Body->GetScaledBoxExtent().ToString(),*AFactoryPhysicsBody::VisibleBounds(Carriage->Visual.Get()).ToString());
        for(auto& Pair:Parts)if(Pair.Key.StartsWith(TEXT("part_")))UE_LOG(LogTemp,Display,TEXT("CHAOS_GEOMETRY %s pos=%s extent=%s"),*Pair.Key,*Pair.Value.Rigid->GetActorLocation().ToString(),*Pair.Value.Rigid->Body->GetScaledBoxExtent().ToString());
        CarriageTarget=Carriage->Body->GetComponentLocation()+FVector(50,0,0);
        for(int I=0;I<6;++I)
        {
            FActorSpawnParameters P;P.Owner=GetOwner();P.ObjectFlags|=RF_Transient;P.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
            auto* B=GetWorld()->SpawnActor<AFactoryPhysicsBody>(P);
            const FVector Position=I<4?FVector(40000,40000+I*300,1000):FVector(40600,40000,I==4?50:0);
            B->ConfigureBox(FTransform(Position),I==5?FVector(50,50,5):FVector(5),I==0?1:10,I!=5);
            B->Body->SetLinearDamping(0);B->Body->SetAngularDamping(0);TestBodies.Add(B);
        }
        TestHold=AFactoryPhysicsBody::Connect(GetOwner(),TestBodies[2]->Body,nullptr,TestBodies[2]->GetActorTransform(),1000,1000);
        TestBreak=AFactoryPhysicsBody::Connect(GetOwner(),TestBodies[3]->Body,nullptr,TestBodies[3]->GetActorTransform(),10,1000);
        RegisterInstalledBody(TestBodies[5].Get());
        RegisterInstalledBody(TestBodies[4].Get());
        TestPhase=1;TestTime=0;return;
    }
    TestTime+=Dt;Clock+=Dt;DriveCarriage(Dt);Sample();
    if(TestPhase==1)
    {
        if(TestTime>=.05 && InstalledBodies.Contains(TestBodies[4]))
        {
            const bool WasExcluded=TestBodies[4]->Body->GetCollisionResponseToChannel(ECC_GameTraceChannel2)==ECR_Ignore;
            UnregisterInstalledBody(TestBodies[4].Get());
            Check(TEXT("detached_part_restores_contact_with_installed_product"),WasExcluded&&
                TestBodies[4]->Body->GetCollisionResponseToChannel(ECC_GameTraceChannel2)==ECR_Block);
        }
        for(int I=0;I<2;++I)TestBodies[I]->Body->AddForce(FVector(1000,0,0)); // 10 N
        if(TestTime>=.5)
        {
            const double Drop=1000-TestBodies[0]->GetActorLocation().Z;
            const double Other=1000-TestBodies[1]->GetActorLocation().Z;
            TestValues.Add(TEXT("freefall_drop_cm"),Drop);TestValues.Add(TEXT("elapsed_s"),TestTime);
            const double Expected=-GetWorld()->GetGravityZ()*.5*FMath::Square(TestTime);
            Check(TEXT("freefall_matches_gravity"),FMath::Abs(Drop-Expected)<8);
            Check(TEXT("freefall_independent_of_mass"),FMath::Abs(Drop-Other)<.5);
            const double Ratio=TestBodies[0]->Body->GetPhysicsLinearVelocity().X/TestBodies[1]->Body->GetPhysicsLinearVelocity().X;
            TestValues.Add(TEXT("mass_1kg_actual"),TestBodies[0]->Body->GetMass());TestValues.Add(TEXT("mass_10kg_actual"),TestBodies[1]->Body->GetMass());
            FVector Impulse,AngularImpulse;TestBreak->GetConstraintForce(Impulse,AngularImpulse);
            // UE 5.8 JointConstraintProxy returns impulses despite this API's name.
            TestValues.Add(TEXT("last_constraint_linear_impulse_Ns"),Impulse.Size()/100);
            TestValues.Add(TEXT("break_body_z"),TestBodies[3]->GetActorLocation().Z);
            TestValues.Add(TEXT("force_velocity_mass_ratio"),Ratio);Check(TEXT("equal_force_inverse_mass_response"),FMath::Abs(Ratio-10)<.1);
            Check(TEXT("support_holds_under_gravity"),FMath::Abs(TestBodies[2]->GetActorLocation().Z-1000)<1);
            Check(TEXT("overload_releases_body_and_detects_integrity_loss"),TestBreak&&UFactoryPhysicsConstraint::Broken(TestBreak)&&TestBodies[3]->GetActorLocation().Z<990);
            // The suspended test mass represents a glazing payload during a stopped cycle.
            auto& VacuumLoad=Parts.Add(TEXT("test_vacuum_load"));
            VacuumLoad.Type=TEXT("Windshield");
            VacuumLoad.Rigid=TestBodies[2];
            VacuumLoad.Grip=TestHold;
            const double PreviousLeak=VacuumLeakPerSecond, PreviousPressure=ActualVacuumPressurePa;
            ActualVacuumPressurePa=100.;
            VacuumLeakPerSecond=1000.;
            UpdateVacuumGrips(.1);
            TestHold=VacuumLoad.Grip;
            Check(TEXT("stopped_vacuum_loss_releases_glazing_load"),!bRunning && ActualVacuumPressurePa==0. && !TestHold);
            ActualVacuumPressurePa=PreviousPressure;
            VacuumLeakPerSecond=PreviousLeak;
            Parts.Remove(TEXT("test_vacuum_load"));
            AFactoryPhysicsBody::Release(TestHold);
            TestPhase=2;TestTime=0;
        }
    }
    else if(TestPhase==2&&TestTime>=1)
    {
        Check(TEXT("release_falls_without_pose_commands"),TestBodies[2]->GetActorLocation().Z<900);
        bool Finite=true;double Worst=0;
        for(auto B:Bodies)Finite&=B->HasFiniteState();
        for(auto Robot:Robots)
        {TArray<double> Q,V;Robot->ChaosPhysics->ReadState(Q,V);for(int I=0;I<Q.Num();++I)Worst=FMath::Max(Worst,FMath::Abs(Q[I]-Robot->GetAnglesRadians()[I]));}
        TestValues.Add(TEXT("robot_hold_max_error_deg"),FMath::RadiansToDegrees(Worst));
        Check(TEXT("articulations_hold_with_bounded_torque"),Worst<FMath::DegreesToRadians(1.));
        Check(TEXT("finite_factory_state_after_solver_steps"),Finite);
        Check(TEXT("collision_support_stops_falling_body"),FMath::Abs(TestBodies[4]->GetActorLocation().Z-10)<1&&TestBodies[4]->Body->GetPhysicsLinearVelocity().Size()<2);
        bool VisualsMatch=true;for(auto B:Bodies)if(B->Visual.IsValid())VisualsMatch&=B->Visual->GetComponentTransform().Equals(B->VisualPose(),.01);
        Check(TEXT("visible_meshes_follow_actual_bodies"),VisualsMatch);
        // A visual adapter must not manufacture a completed mount before the
        // production controller has physically transferred and retained the part.
        bool FinalRetentionGuard=false;
        for(const auto& Existing:Jobs)if(Existing.Task.Id==TEXT("wheel_fl"))
        {
            FFactoryChaosJob Probe=Existing;
            const auto* Wheel=Parts.Find(Probe.Task.PartId);
            if(Wheel&&Wheel->Rigid.IsValid())
            {
                const bool WasRunning=bRunning;
                const bool NonBlocking=AdvanceWheelLaser(Probe,2,.25);
                FinalRetentionGuard=NonBlocking&&!Probe.Laser[2].bValid&&bRunning==WasRunning;
            }
            break;
        }
        Check(TEXT("post_mount_display_requires_actual_retention"),FinalRetentionGuard);
        int32 CameraWheel=INDEX_NONE;FVector CameraPart,CameraHub;FQuat CameraBody;FString CameraStage;
        const bool CameraTarget=WheelCloseupTarget(0,CameraWheel,CameraPart,CameraHub,CameraBody,CameraStage);
        const auto* WheelPart=Parts.Find(TEXT("part_wheel_fl"));
        Check(TEXT("wheel_closeup_reads_chaos_body_and_mount"),CameraTarget&&CameraWheel==0&&WheelPart
            &&WheelPart->Rigid.IsValid()
            &&FVector::Distance(CameraPart,WheelPart->Rigid->VisualPose().GetLocation())<.01
            &&FVector::Distance(CameraHub,(WheelPart->MountInVehicle*Vehicle->VisualPose()).GetLocation())<.01);
        Check(TEXT("carriage_moves_from_motor_force"),Carriage->Body->GetComponentLocation().X-TestValues[TEXT("carriage_start_x")]>5);
        TestValues.Add(TEXT("carriage_end_x"),Carriage->GetActorLocation().X);TestValues.Add(TEXT("carriage_yaw"),Carriage->GetActorRotation().Yaw);
        UE_LOG(LogTemp,Display,TEXT("CHAOS_CARRIAGE %s impulse=%s"),*Carriage->LastContact,*Carriage->LastImpulseNs.ToString());
        for(auto Robot:Robots){TArray<double> Q,V;Robot->ChaosPhysics->ReadState(Q,V);for(int I=0;I<6;++I){TestValues.Add(Robot->GetName()+FString::Printf(TEXT("_axis%d_error_deg"),I),FMath::RadiansToDegrees(Q[I]-Robot->GetAnglesRadians()[I]));
            auto* B=Robot->ChaosPhysics->Links[I].Get();
            TestValues.Add(Robot->GetName()+FString::Printf(TEXT("_axis%d_mass_kg"),I),B->Body->GetMass());
            UE_LOG(LogTemp,Display,TEXT("CHAOS_JOINT %s %d q=%.3f ref=%.3f vel=%.3f torque=%.3f contact=%s"),*Robot->GetName(),I,FMath::RadiansToDegrees(Q[I]),FMath::RadiansToDegrees(Robot->GetAnglesRadians()[I]),V[I],Robot->ChaosPhysics->TorqueNm[I],*B->LastContact);
        }}
        // Sensor dropout retains its acquisition timestamp, never silently substitutes truth.
        const double SampleBefore=LastSample;bPublishMeasurements=false;Sample();
        Check(TEXT("sensor_dropout_does_not_refresh_timestamp"),LastSample==SampleBefore);
        bPublishMeasurements=true;
        const double VehicleBefore=VehicleSampleTime;
        const double PartBefore=Parts[TEXT("part_wheel_fl")].SampleTime;
        const FTransform PoseBefore=Parts[TEXT("part_wheel_fl")].Measured;
        SetObservationProvider(MakeShared<FUnavailableChaosObservationProvider>());
        Clock+=SamplePeriod+.001;Sample();
        Check(TEXT("external_sensor_dropout_does_not_substitute_chaos_truth"),
            VehicleSampleTime==VehicleBefore&&Parts[TEXT("part_wheel_fl")].SampleTime==PartBefore
            &&Parts[TEXT("part_wheel_fl")].Measured.Equals(PoseBefore));
        SetObservationProvider(nullptr);
        TestPhase=3;TestTime=0;Stop();
        TestValues.Add(TEXT("motor_scale_before_power_loss"),Robots[0]->TorqueLimitScale);
        Robots[0]->TorqueLimitScale=0;
    }
    else if(TestPhase==3&&TestTime>=1)
    {
        Check(TEXT("stop_keeps_gravity_and_bodies_active"),Vehicle->Body->IsSimulatingPhysics()&&TestBodies[2]->Body->GetPhysicsLinearVelocity().Z<0);
        bool NoMotorTorque=true;for(double Torque:Robots[0]->ChaosPhysics->TorqueNm)NoMotorTorque&=FMath::IsNearlyZero(Torque);
        Check(TEXT("zero_motor_capacity_disables_drive_not_unlimited_force"),NoMotorTorque&&Robots[0]->ChaosPhysics->ToolBody()->IsSimulatingPhysics());
        Robots[0]->TorqueLimitScale=TestValues[TEXT("motor_scale_before_power_loss")];
        {
            // Exercise the UI routing boundary without admitting/teleporting a second physical car.
            auto* Probe=NewObject<UFactoryChaosSimulation>(GetOwner(),NAME_None,RF_Transient);
            const auto SavedStage=LineStage;const bool SavedRunning=bRunning;
            Probe->LineOwner=this;Probe->Vehicle=Vehicle;Probe->ProductId=FGuid::NewGuid();Probe->LineNumber=2;
            Probe->LineStage=ELineStage::Wheels;Probe->bRunning=true;Following.Add(Probe);
            LineStage=ELineStage::Doors;bRunning=true;
            Check(TEXT("product_observers_select_active_station"),ObservationProduct(false)==Probe&&ObservationProduct(true)==this);
            SetSensorDemo(1);
            Check(TEXT("sensor_demo_reaches_following_products_with_distinct_ids"),Probe->SensorDemoMode==1&&Probe->SensorPrefix()!=SensorPrefix());
            Following.Remove(Probe);Probe->Vehicle.Reset();Probe->LineOwner.Reset();Probe->DestroyComponent();
            LineStage=SavedStage;bRunning=SavedRunning;SetSensorDemo(0);
            auto* Wheel=Jobs.FindByPredicate([](const auto& J){return J.Task.Id==TEXT("wheel_fl");});
            bool NonBlocking=false;
            if(Wheel)if(auto* Part=Parts.Find(Wheel->Task.PartId))
            {
                const auto SavedVision=Part->Vision;Part->Vision=FFactoryWristSurvey();
                NonBlocking=AdvanceWheelLaser(*Wheel,0,.02)&&!Wheel->Laser[0].bValid;
                Part->Vision=SavedVision;
            }
            Check(TEXT("display_adapter_does_not_gate_without_wrist_observation"),NonBlocking);
        }
        SetSensorDemo(2);ObserveSensor(TEXT("vehicle_1"));
        FailureTask=TEXT("door_rr");FailureStage=4;FailureEvidence=TEXT("reset probe");
        const int Before=Bodies.Num();Clear();
        Check(TEXT("reset_releases_all_managed_bodies"),Before>0&&Bodies.IsEmpty()&&Parts.IsEmpty()&&Robots.IsEmpty());
        bPublishMeasurements=true;Runtime()->ResetCycle();
        Check(TEXT("reset_clears_sensor_demo_and_delayed_packets"),SensorDemoMode==0&&PendingObservations.IsEmpty()&&SensorDemoStarted<0&&SensorReceivedSample<0);
        Check(TEXT("reset_clears_failure_target_and_evidence"),FailureTask.IsEmpty()&&FailureEvidence.IsEmpty()&&FailureStage==INDEX_NONE);
        const bool Restarted=Start();Check(TEXT("physics_can_restart_after_reset"),Restarted);bRunning=false;
        if(!Restarted){Finish();return;}
        TestPhase=4;TestTime=0;
    }
    else if(TestPhase==4&&TestTime>.1)
    {
        int Count=0;for(TActorIterator<AFactoryPhysicsBody> It(GetWorld());It;++It)++Count;
        Check(TEXT("restart_does_not_duplicate_physics_actors"),Count==BodyCount+Robots.Num()+TestBodies.Num());
        bPublishMeasurements=false;bRunning=true;Clock+=MaxSampleAge+.01;DriveCarriage(.01);
        Check(TEXT("expired_transport_measurement_stops_process"),!bRunning&&Runtime()->RunState==EFactoryRunState::Fault&&CompletedTasks==0);
        bPublishMeasurements=true;
        Clear();
        Finish();
    }
}

#include "FactoryModuleStationChecks.inl"

#include "FactoryDoorChecks.inl"

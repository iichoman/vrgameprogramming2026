// Invoke before the normal factory tick, without returning until TestPhase==99.
// Test startup selects the door dock; production code owns every docking,
// servo, pickup, alignment, release, retention and withdrawal step.
#include "Dom/JsonObject.h"
#include "FactoryDoorHinge.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

bool UFactoryChaosSimulation::InstallStationTestFixture(const TArray<FString>& Modules)
{
    // This is the initial condition of the isolated downstream station test.
    // Use the existing physical parts. Do not credit upstream production jobs.
    TArray<FString> Incoming=Modules;
    for(const auto& Job:Jobs)if(Job.Task.PartType==TEXT("wheel"))Incoming.AddUnique(Job.Task.PartId);
    TMap<FString,FTransform> MeasuredOffsets;
    FString File;
    if(FParse::Value(FCommandLine::Get(),TEXT("FactoryUpstreamReport="),File))
    {
        FString Json;
        TSharedPtr<FJsonObject> Report;
        FGuid Product;
        const bool FromLine=FGuid::ParseExact(File,EGuidFormats::Digits,Product);
        const FString Directory=FromLine?FPaths::ProjectSavedDir()/TEXT("FactoryProducts"):FPaths::ProjectSavedDir();
        if(File!=FPaths::GetCleanFilename(File)||(!FromLine && !File.StartsWith(TEXT("FactoryModuleStationReport_")))||
            !FFileHelper::LoadFileToString(Json,*(Directory/(File+TEXT(".json"))))||
            !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json),Report)||!Report.IsValid())
        {Fault(TEXT("선행 장착 실측 기록 읽기 실패"));return false;}
        const TArray<TSharedPtr<FJsonValue>>* Rows=nullptr;
        if(!Report->TryGetArrayField(FromLine?TEXT("operations"):TEXT("cases"),Rows)){Fault(TEXT("선행 장착 측정 목록 누락"));return false;}
        for(const auto& Value:*Rows)
        {
            const auto Row=Value->AsObject();
            FString Id;bool Completed=false;
            if(!Row || !Row->TryGetStringField(FromLine?TEXT("part"):TEXT("module"),Id)||!Incoming.Contains(Id) ||
                !Row->TryGetBoolField(FromLine?TEXT("mount_retained"):TEXT("passed"),Completed)||!Completed)continue;
            const TSharedPtr<FJsonObject>* Pose=nullptr;
            double X,Y,Z,Roll,Pitch,Yaw;
            bool Retained=false;
            if(!Row->TryGetBoolField(FromLine?TEXT("mount_retained"):TEXT("mount_intact_at_end"),Retained)||!Retained||MeasuredOffsets.Contains(Id)||
                !Row->TryGetObjectField(TEXT("retained_deviation_vehicle_frame"),Pose)||!Pose||!Pose->IsValid()||
                !(*Pose)->TryGetNumberField(TEXT("x_mm"),X)||!(*Pose)->TryGetNumberField(TEXT("y_mm"),Y)||
                !(*Pose)->TryGetNumberField(TEXT("z_mm"),Z)||!(*Pose)->TryGetNumberField(TEXT("roll_deg"),Roll)||
                !(*Pose)->TryGetNumberField(TEXT("pitch_deg"),Pitch)||!(*Pose)->TryGetNumberField(TEXT("yaw_deg"),Yaw))
            {Fault(TEXT("선행 장착 측정값 누락 · ")+Id);return false;}
            MeasuredOffsets.Add(Id,FTransform(FRotator(Pitch,Yaw,Roll),.1*FVector(X,Y,Z)));
        }
        if(MeasuredOffsets.IsEmpty()){Fault(TEXT("재현할 선행 장착 측정값이 없습니다"));return false;}
    }
    for(const FString& Id:Incoming)
    {
        auto* Part=Parts.Find(Id);
        if(!Part||!Part->Rigid.IsValid()||!IsValid(Part->Supply)||Part->bMounted)
        {Fault(TEXT("공정 시험 투입 부품 상태 오류 · ")+Id);return false;}
        FTransform InCar=Part->MountInVehicle;
        if(const auto* Delta=MeasuredOffsets.Find(Id))
        {
            if(!Delta->IsValid() || Delta->GetLocation().Size()>.1*Part->Settings.PositionMm ||
                Delta->GetRotation().AngularDistance(FQuat::Identity)>FMath::DegreesToRadians(Part->Settings.AngleDeg))
            {Fault(TEXT("선행 장착 측정값이 작업 허용오차를 벗어났습니다 · ")+Id);return false;}
            InCar.AddToTranslation(Delta->GetLocation());
            InCar.SetRotation((Delta->GetRotation()*InCar.GetRotation()).GetNormalized());
            UE_LOG(LogTemp,Display,TEXT("FACTORY_FIXTURE_REPLAY %s source=%s"),*Id,*File);
        }
        const FTransform Pose=InCar*Vehicle->VisualPose();
        AFactoryPhysicsBody::Release(Part->Supply);
        Part->Rigid->ResetPose(Pose);
        Part->Mount=Part->CreateAssemblyMount(GetOwner(),*Vehicle.Get(),Pose);
        Part->bMounted=IsValid(Part->Mount);
        Part->bFeedArrived=true;Part->FeedIntegral=0.;
        if(!Part->IsRetainedOn(Vehicle.Get())||
            !Part->Rigid->InCaptureRegion(FTransform::Identity,Pose,.05,.1))
        {Fault(TEXT("공정 시험 투입 부품 장착 위치·연결 오류 · ")+Id);return false;}
        RegisterInstalledBody(Part->Rigid.Get());
        TestValues.Add(TEXT("fixture_input.")+Id,1.);
    }
    LastSample=-1.;
    return true;
}

void UFactoryChaosSimulation::TickDoorCheck(double)
{
    if(TestPhase==99)return;
    auto* Factory=Runtime();
    if(!Factory||!Factory->TestAssemblyLine)return;
    if(TestPhase==0)
    {
        Factory->TestAssemblyLine->ConfigureIncidentDemo(0);
        Factory->ResetCycle();
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryAutoWheelCycle")))Factory->SetAutoPathPlanningEnabled(true);
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryBatchFast")))
            for(const auto& Task:Factory->Layout.Tasks)
                if(Task.PartType==TEXT("door"))
                    if(auto* Item=Factory->Layout.Find(Task.RobotId))Item->Robot.FastParts.Add(Task.PartId);
        TestPhase=1;
        if(Start()&&InstallStationTestFixture(ModuleSequence))
        {
            Sample();
            TransferTo(DoorStation,ELineStage::DockDoors);
            for(const auto& Job:Jobs)if(Job.Task.PartType==TEXT("door"))
            {
                if(auto* Part=Parts.Find(Job.Task.PartId);Part&&Part->Rigid.IsValid())
                {
                    const FVector Rack=Part->Rigid->VisualPose().GetLocation();
                    TestValues.Add(Part->Id+TEXT(".rack_x"),Rack.X);
                    TestValues.Add(Part->Id+TEXT(".rack_y"),Rack.Y);
                    TestValues.Add(Part->Id+TEXT(".rack_z"),Rack.Z);
                }
            }
            return;
        }
        if(Failure.IsEmpty())Failure=Factory->Status;
    }
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryDoorPreviewStartupTest"))&&(Clock>=.5||!Failure.IsEmpty()))
    {
        const bool OnlyDoors=Jobs.Num()==4&&!Jobs.ContainsByPredicate([](const auto& J){return J.Task.PartType!=TEXT("door");});
        const bool CorrectStage=LineStage==ELineStage::DockDoors||LineStage==ELineStage::Doors;
        const bool OK=Factory->bDoorOnlyPreview&&OnlyDoors&&ModuleSequence.IsEmpty()&&CorrectStage&&Failure.IsEmpty();
        auto Report=MakeShared<FJsonObject>();Report->SetBoolField(TEXT("success"),OK);
        Report->SetBoolField(TEXT("only_door_jobs"),OnlyDoors);Report->SetBoolField(TEXT("door_stage"),CorrectStage);
        Report->SetNumberField(TEXT("seconds"),Clock);Report->SetStringField(TEXT("failure"),Failure);
        FString Json;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json));
        FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/TEXT("FactoryDoorPreviewStartupReport.json")));
        TestPhase=99;FPlatformMisc::RequestExitWithStatus(false,OK?0:1);return;
    }
    if(FParse::Param(FCommandLine::Get(),TEXT("FactoryDoorLaserTest")))
    {
        if(Clock>=.5&&!TestValues.Contains(TEXT("door_laser_started")))
        {TestValues.Add(TEXT("door_laser_started"),1);StartDoorLaserScan(0);}
        if(DoorLaser.Rows>=40||Clock>8||!Failure.IsEmpty())
        {
            const bool OK=DoorLaser.Rows==40&&DoorLaser.Rays==1000&&DoorLaser.Hits>0&&DoorLaser.Hits<=DoorLaser.Rays
                &&DoorLaser.MinRangeCm>0&&DoorLaser.MaxRangeCm>=DoorLaser.MinRangeCm&&Failure.IsEmpty();
            auto Report=MakeShared<FJsonObject>();Report->SetBoolField(TEXT("success"),OK);
            Report->SetNumberField(TEXT("rows"),DoorLaser.Rows);Report->SetNumberField(TEXT("rays"),DoorLaser.Rays);
            Report->SetNumberField(TEXT("hits"),DoorLaser.Hits);Report->SetNumberField(TEXT("occluded"),DoorLaser.Occluded);
            Report->SetNumberField(TEXT("min_range_mm"),DoorLaser.MinRangeCm*10.);
            Report->SetNumberField(TEXT("max_range_mm"),DoorLaser.MaxRangeCm*10.);
            Report->SetStringField(TEXT("failure"),Failure);Report->SetStringField(TEXT("status"),DoorLaser.Status);
            FString Json;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json));
            FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/TEXT("FactoryDoorLaserReport.json")));
            TestPhase=99;FPlatformMisc::RequestExitWithStatus(false,OK?0:1);
        }
        return;
    }
    int32 DoorCount=0,Passed=0;
    TSet<FString> UniqueParts;
    TArray<TSharedPtr<FJsonValue>> Rows;
    for(const auto& Job:Jobs)
    {
        if(Job.Task.PartType!=TEXT("door"))continue;
        ++DoorCount;
        const auto* Part=Parts.Find(Job.Task.PartId);
        auto Row=MakeShared<FJsonObject>();
        Row->SetStringField(TEXT("task"),Job.Task.Id);
        Row->SetStringField(TEXT("robot"),Job.Task.RobotId);
        Row->SetStringField(TEXT("part"),Job.Task.PartId);
        Row->SetNumberField(TEXT("stage"),Job.Stage);
        Row->SetNumberField(TEXT("planner_wait_s"),Job.PlannerWaitSeconds);
        Row->SetBoolField(TEXT("job_complete"),Job.bComplete);
        if(Part&&Part->Rigid.IsValid()&&Vehicle.IsValid())
        {
            UniqueParts.Add(Part->Id);
            const FString Key=Part->Id;
            const FVector Rack(TestValues.FindRef(Key+TEXT(".rack_x")),TestValues.FindRef(Key+TEXT(".rack_y")),TestValues.FindRef(Key+TEXT(".rack_z")));
            const double Travel=FVector::Distance(Part->Rigid->VisualPose().GetLocation(),Rack);
            const double Peak=FMath::Max(TestValues.FindRef(Key+TEXT(".travel")),Travel);
            TestValues.FindOrAdd(Key+TEXT(".travel"))=Peak;
            const bool Held=IsValid(Part->Grip)&&!UFactoryPhysicsConstraint::Broken(Part->Grip);
            if(Held)TestValues.FindOrAdd(Key+TEXT(".held"))=1;
            if(IsValid(Part->Mount)&&!Held)
            {
                const double Degrees=FMath::RadiansToDegrees(Part->Rigid->VisualPose().GetRotation()
                    .AngularDistance((Job.TargetInVehicle*Vehicle->VisualPose()).GetRotation()));
                if(Job.Stage==7||Job.Stage==8)
                    TestValues.FindOrAdd(Key+TEXT(".open_deg"))=FMath::Max(Degrees,TestValues.FindRef(Key+TEXT(".open_deg")));
                if(Job.Stage==11&&Degrees>3.)TestValues.FindOrAdd(Key+TEXT(".swing"))=1;
                if(Job.Stage==12)TestValues.FindOrAdd(Key+TEXT(".latch"))=1;
            }
            const bool Retained=Part->IsRetainedOn(Vehicle.Get())&&!Part->Grip
                &&Part->SampleTime>=0&&Clock-Part->SampleTime<=MaxSampleAge&&Part->SpeedMps<.02
                &&Part->Rigid->InCaptureRegion(FTransform::Identity,Job.TargetInVehicle*Vehicle->VisualPose(),.5,1);
            const bool SawGrip=TestValues.Contains(Key+TEXT(".held"));
            const double OpenDegrees=TestValues.FindRef(Key+TEXT(".open_deg"));
            const bool Swung=TestValues.Contains(Key+TEXT(".swing"));
            const bool TestedLatch=TestValues.Contains(Key+TEXT(".latch"));
            const bool Rear=Job.Task.Id.EndsWith(TEXT("rl"))||Job.Task.Id.EndsWith(TEXT("rr"));
            const double ExpectedOpening=FMath::RadiansToDegrees(FactoryDoorHinge::OpenRadians(false,Rear));
            const bool ReleasedAtPresentation=FMath::Abs(OpenDegrees-ExpectedOpening)<=1.;
            const bool ToolCleared=FMath::Abs(Job.VerifiedWithdrawalCm-FMath::Sqrt(25.*25.+17.5*17.5))<=.5;
            Passed+=Job.bComplete&&SawGrip&&Peak>25&&ReleasedAtPresentation&&ToolCleared&&Swung&&TestedLatch&&Retained
                &&Part->bHomeConfirmed&&Part->Vision.Pickup.Valid()&&Part->Vision.Chassis.Valid()
                &&Job.DoorPickup.ContactView.Valid()&&Job.DoorPickup.ErrorMm>=0.&&Job.DoorPickup.ErrorMm<=10.&&Job.DoorPickup.AngleDegrees<=3.;
            if(Job.bComplete||!bRunning)RecordPartMeasurements(*Row,*Part);
            Row->SetBoolField(TEXT("observed_grip"),SawGrip);
            Row->SetNumberField(TEXT("capture_error_mm"),Job.DoorPickup.ErrorMm);
            Row->SetNumberField(TEXT("capture_angle_deg"),Job.DoorPickup.AngleDegrees);
            Row->SetNumberField(TEXT("capture_corrections"),Job.DoorPickup.Corrections);
            Row->SetNumberField(TEXT("capture_view_at_s"),Job.DoorPickup.ContactView.ExposedAt);
            Row->SetBoolField(TEXT("retained"),Retained);
            Row->SetNumberField(TEXT("released_open_angle_deg"),OpenDegrees);
            Row->SetNumberField(TEXT("target_open_angle_deg"),ExpectedOpening);
            Row->SetNumberField(TEXT("verified_tool_withdrawal_cm"),Job.VerifiedWithdrawalCm);
            Row->SetBoolField(TEXT("observed_hinge_swing"),Swung);
            Row->SetBoolField(TEXT("observed_unpowered_latch_check"),TestedLatch);
            Row->SetNumberField(TEXT("travel_cm"),Peak);
            Row->SetNumberField(TEXT("end_error_mm"),Part->ErrorMm);
        }
        Rows.Add(MakeShared<FJsonValueObject>(Row));
    }
    // Four doors run on two shared arms. Measure real stage changes, including
    // empty-tool clearance and verified home, rather than aborting a moving arm
    // on an elapsed time inherited from the separate door-only preview.
    for(const auto& Job:Jobs)if(Job.Task.PartType==TEXT("door"))
    {
        const double Stage=Job.bComplete?100.:double(Job.Stage)+(Job.PadClearanceEndInVehicle.IsSet()?.25:0.);
        const FString Key=TEXT("door_fixture_phase.")+Job.Task.Id;
        if(!TestValues.Contains(Key) || TestValues.FindRef(Key)!=Stage)
        {TestValues.Add(Key,Stage);TestValues.Add(TEXT("door_fixture_last_progress"),Clock);}
    }
    const bool Stalled=Clock-TestValues.FindRef(TEXT("door_fixture_last_progress"))>180.;
    const bool End=LineStage==ELineStage::Inspection || !bRunning || Stalled || Clock>1200.;
    if(!End)return;
    TArray<FString> InputIds;
    for(const auto& Pair:Parts)if(TestValues.Contains(TEXT("fixture_input.")+Pair.Key))InputIds.Add(Pair.Key);
    InputIds.Sort();
    TArray<TSharedPtr<FJsonValue>> Input;
    bool InputRetained=InputIds.Num()==OperationCount()-4;
    for(const FString& Id:InputIds)
    {
        const auto& Part=Parts.FindChecked(Id);
        InputRetained &= Part.IsRetainedOn(Vehicle.Get()) &&
            Part.Rigid->InCaptureRegion(FTransform::Identity,Part.MountInVehicle*Vehicle->VisualPose(),.5,1.);
        Input.Add(MakeShared<FJsonValueString>(Id));
    }
    const bool Success=InputRetained&&Failure.IsEmpty()&&LineStage==ELineStage::Inspection&&CompletedTasks==4&&Passed==4&&DoorCount==4&&UniqueParts.Num()==4;
    auto Report=MakeShared<FJsonObject>();
    RecordPhysicsSettings(*Report);
    Report->SetStringField(TEXT("scope"),TEXT("Four-door station on a physical incoming vehicle with upstream seats, glazing and wheels preinstalled. Only door operations are counted."));
    Report->SetArrayField(TEXT("preinstalled_fixture_parts"),Input);
    Report->SetBoolField(TEXT("fixture_mounts_retained"),InputRetained);
    Report->SetNumberField(TEXT("doors_completed"),Passed);
    Report->SetNumberField(TEXT("seconds"),Clock);
    Report->SetBoolField(TEXT("success"),Success);
    Report->SetStringField(TEXT("failure"),Failure.IsEmpty()&&!Success?Factory->Status:Failure);
    Report->SetArrayField(TEXT("doors"),Rows);
    FString Json;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json));
    FString Name=TEXT("FactoryDoorStationReport"),Tag;
    if(FParse::Value(FCommandLine::Get(),TEXT("FactoryReportTag="),Tag))Name+=TEXT("_")+FPaths::MakeValidFileName(Tag.Left(32));
    const bool Saved=FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/(Name+TEXT(".json"))));
    TestPhase=99;FPlatformMisc::RequestExitWithStatus(false,Success&&Saved?0:1);
}

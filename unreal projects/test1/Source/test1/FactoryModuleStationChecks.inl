// Included once by the simulation implementation. Drive one parked product
// with real engine ticks. A failed test workpiece is explicitly reset to its
// rack between cases so a dropped/blocked seat cannot mask the glazing result.
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "WheelAssemblyCell.h"
#include "CamryAssembly.h"
#include "Engine/StaticMesh.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "ProfilingDebugging/TraceAuxiliary.h"

void UFactoryChaosSimulation::TickModuleCheck(double Dt)
{
    if (TestPhase == 99) return;
    static const bool PauseAtTurn=FParse::Param(FCommandLine::Get(),TEXT("FactoryPauseSeatAtTurn"));
    static const int32 PauseWaypoint=[]()
    {
        int32 Value=32;
        FParse::Value(FCommandLine::Get(),TEXT("FactorySeatPauseWaypoint="),Value);
        return Value;
    }();
    if(TestPhase==2)
    {
        auto& MinFrame=TestValues.FindOrAdd(TEXT("min_frame_s"));
        MinFrame=MinFrame>0.?FMath::Min(MinFrame,Dt):Dt;
        auto& MaxFrame=TestValues.FindOrAdd(TEXT("max_frame_s"));
        MaxFrame=FMath::Max(MaxFrame,Dt);
    }
    // Use the same physical clock as StepProduct on slow rendered frames.
    Dt=FMath::Min(Dt,static_cast<double>(UPhysicsSettings::Get()->MaxPhysicsDeltaTime));
    auto Finish = [&](bool Final=true)
    {
        const int32 Expected = FMath::RoundToInt(TestValues.FindRef(TEXT("case_count")));
        bool Passed = Expected > 0 && TestResults.Num()==Expected && Failure.IsEmpty();
        int32 PassCount=0;
        FString FirstFailure=Failure;
        TArray<TSharedPtr<FJsonValue>> Rows;
        for (const auto& Entry : TestResults)
        {
            auto Row = MakeShared<FJsonObject>();
            FString Id, Detail;
            Entry.Key.Split(TEXT("|"),&Id,&Detail);
            Row->SetStringField(TEXT("module"),Id);
            Row->SetStringField(TEXT("detail"),Detail);
            Row->SetBoolField(TEXT("passed"),Entry.Value);
            if(const auto* P=Parts.Find(Id);P && P->FoldingSeat.IsValid())P->FoldingSeat->Record(*Row);
            Row->SetNumberField(TEXT("measured_motion_cm"),TestValues.FindRef(Id+TEXT(".motion")));
            Row->SetNumberField(TEXT("maximum_held_center_displacement_cm"),TestValues.FindRef(Id+TEXT(".held_distance")));
            Row->SetNumberField(TEXT("contact_planning_wall_seconds"),TestValues.FindRef(Id+TEXT(".planning_wall")));
            Row->SetNumberField(TEXT("handling_sim_seconds"),TestValues.FindRef(Id+TEXT(".handling_s")));
            Row->SetNumberField(TEXT("travel_speed_ratio"),TestValues.FindRef(Id+TEXT(".travel_ratio")));
            if(Id!=AFactoryFoldingBench::PartId && TestValues.Contains(Id+TEXT(".foot_error")))
                Row->SetNumberField(TEXT("worst_final_rail_foot_error_mm"),TestValues[Id+TEXT(".foot_error")]);
            Row->SetBoolField(TEXT("observed_grip"),TestValues.Contains(Id+TEXT(".grip")));
            if(const double* Tilt=TestValues.Find(Id+TEXT(".pickup_tilt")))
                Row->SetNumberField(TEXT("measured_rack_tilt_deg"),*Tilt);
            Row->SetNumberField(TEXT("wrist_instance"),TestValues.FindRef(Id+TEXT(".wrist")));
            Row->SetNumberField(TEXT("empty_travel_to_rack_cm"),TestValues.FindRef(Id+TEXT(".empty_travel")));
            Row->SetBoolField(TEXT("mount_intact_at_end"),TestValues.FindRef(Id+TEXT(".mount"))>0.);
            Row->SetBoolField(TEXT("grip_released_at_end"),TestValues.FindRef(Id+TEXT(".released"))>0.);
            Row->SetNumberField(TEXT("post_release_mount_seconds"),TestValues.FindRef(Id+TEXT(".hold")));
            Row->SetNumberField(TEXT("end_speed_m_s"),TestValues.FindRef(Id+TEXT(".speed")));
            if(TestValues.Contains(Id+TEXT(".anchor_L")))
            {
                Row->SetNumberField(TEXT("front_left_anchor_error_mm"),TestValues.FindRef(Id+TEXT(".anchor_L")));
                Row->SetNumberField(TEXT("front_right_anchor_error_mm"),TestValues.FindRef(Id+TEXT(".anchor_R")));
            }
            Row->SetNumberField(TEXT("end_error_mm"),TestValues.FindRef(Id+TEXT(".error")));
            if(const auto* Installed=Parts.Find(Id))RecordPartMeasurements(*Row,*Installed);
            if (const auto* Set=SeatRow(Id))
            {
                Row->SetNumberField(TEXT("observed_pickups"),Set->PickupCount);
                TArray<TSharedPtr<FJsonValue>> Members;
                for(const auto& M:Set->Members)
                {
                    auto Reading=MakeShared<FJsonObject>();
                    Reading->SetStringField(TEXT("part"),M.Module.IsValid()?M.Module->ModuleId.ToString():TEXT("missing"));
                    Reading->SetNumberField(TEXT("mesh_travel_cm"),M.TravelCm);
                    Members.Add(MakeShared<FJsonValueObject>(Reading));
                }
                Row->SetArrayField(TEXT("seat_members"),Members);
            }
            Passed &= Entry.Value;
            if(Entry.Value)++PassCount;
            else if(FirstFailure.IsEmpty())FirstFailure=Id+TEXT(" · ")+Detail;
            Rows.Add(MakeShared<FJsonValueObject>(Row));
        }
        auto Report=MakeShared<FJsonObject>();
        RecordPhysicsSettings(*Report);
        if(FParse::Param(FCommandLine::Get(),TEXT("FactorySeatRepeatStart")))
            Report->SetBoolField(TEXT("started_at_previous_bench_park"),TestValues.Contains(TEXT("repeat_seat_start")));
        Report->SetStringField(TEXT("scope"),TEXT("Handling station on one parked physical product. Previously passed workpieces remain installed; failed workpieces are reset between cases."));
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryUpstreamFixture")))
        {
            TArray<TSharedPtr<FJsonValue>> Fixtures;
            bool Retained=true;
            for(const auto& Pair:Parts)if(TestValues.Contains(TEXT("fixture_input.")+Pair.Key))
            {
                Fixtures.Add(MakeShared<FJsonValueString>(Pair.Key));
                const bool OnVehicle=Vehicle.IsValid() && Pair.Value.IsRetainedOn(Vehicle.Get()) &&
                    Pair.Value.Rigid->InCaptureRegion(FTransform::Identity,Pair.Value.MountInVehicle*Vehicle->VisualPose(),.5,1.);
                if(!OnVehicle && FirstFailure.IsEmpty())FirstFailure=TEXT("선행 장착물 고정 이탈 · ")+Pair.Key;
                Retained &= OnVehicle;
            }
            if(Fixtures.IsEmpty() && FirstFailure.IsEmpty())FirstFailure=TEXT("선행 장착 시험 입력 누락");
            Report->SetArrayField(TEXT("preinstalled_fixture_parts"),Fixtures);
            Report->SetBoolField(TEXT("fixture_mounts_retained"),Retained);
            Passed &= Retained && !Fixtures.IsEmpty();
        }
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryRepeatStationStock")))
            Report->SetBoolField(TEXT("repeat_stock_inertia_verified"),TestValues.Contains(TEXT("repeat_stock_verified")));
        Report->SetNumberField(TEXT("min_frame_s"),TestValues.FindRef(TEXT("min_frame_s")));
        Report->SetNumberField(TEXT("max_frame_s"),TestValues.FindRef(TEXT("max_frame_s")));
        if(PauseAtTurn)
        {
            const bool Resumed=TestValues.Contains(TEXT("turn_resumed"));
            Passed &= Resumed;
            if(!Resumed && FirstFailure.IsEmpty())FirstFailure=TEXT("32번 경유점 정지 후 재개 기록 누락");
            Report->SetBoolField(TEXT("loaded_turn_resumed"),Resumed);
        }
        Report->SetBoolField(TEXT("complete"),Final);
        TArray<TSharedPtr<FJsonValue>> Selection;
        for(const FString& Id:ModuleSequence)Selection.Add(MakeShared<FJsonValueString>(Id));
        Report->SetArrayField(TEXT("selection_order"),Selection);
        Report->SetBoolField(TEXT("front_attachment_reset_verified"),TestValues.Contains(TEXT("front_attachment_reset")));
        Report->SetBoolField(TEXT("success"),Passed);
        Report->SetStringField(TEXT("failure"),FirstFailure);
        Report->SetNumberField(TEXT("passed_count"),PassCount);
        Report->SetNumberField(TEXT("expected_count"),Expected);
        Report->SetNumberField(TEXT("seconds"),Clock);
        Report->SetArrayField(TEXT("cases"),Rows);
        FString Output;
        FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Output));
        FString Name=TEXT("FactoryModuleStationReport");
        FString BatchInput,SingleInput;
        if(FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleCases="),BatchInput,false))Name+=TEXT("_batch");
        else if (TestValues.Contains(TEXT("filtered")) && ModuleSequence.Num()==1)
            Name+=TEXT("_")+ModuleSequence[0].RightChop(7);
        else if(FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleCase="),SingleInput))
        {
            SingleInput.RemoveFromStart(TEXT("module:"));
            Name+=TEXT("_")+FPaths::MakeValidFileName(SingleInput.Left(80));
        }
        double ReportSpeed=1.;
        if(FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleTravelRatio="),ReportSpeed))
            Name+=FString::Printf(TEXT("_travel_%d"),FMath::RoundToInt(ReportSpeed*1000.));
        FString Tag;
        if(FParse::Value(FCommandLine::Get(),TEXT("FactoryReportTag="),Tag))
            Name+=TEXT("_")+FPaths::MakeValidFileName(Tag.Left(32));
        if(!Final)Name+=TEXT("_progress");
        FFileHelper::SaveStringToFile(Output,*(FPaths::ProjectSavedDir()/(Name+TEXT(".json"))));
        if(!Final)return;
        TestPhase=99;
        FPlatformMisc::RequestExitWithStatus(false,Passed?0:1);
    };
    if(PauseAtTurn && TestValues.Contains(TEXT("turn_paused_at")) && !TestValues.Contains(TEXT("turn_resumed")))
    {
        StepProduct(Dt);
        const auto* Held=Parts.Find(TEXT("module:Seat_Front_L"));
        if(!Held || UFactoryPhysicsConstraint::Broken(Held->Grip)){Failure=TEXT("정지 중 좌석 파지 소실");Finish();return;}
        if(Clock-TestValues[TEXT("turn_paused_at")]>=5.)
        {
            if(!ResumeProduction()){Failure=Runtime()->Status;Finish();return;}
            TestValues.Add(TEXT("turn_resumed"),1.);
        }
        return;
    }
    if (TestPhase==0)
    {
        auto* R=Runtime();
        if (!R || !R->TestAssemblyLine) return;
        R->TestAssemblyLine->ConfigureIncidentDemo(0);
        R->ResetCycle();
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryAutoWheelCycle")))R->SetAutoPathPlanningEnabled(true);
        // Exercise an independent build/reset before the actual run. Inspect
        // the scene after restoration so stray seat patches cannot pass simply
        // because the underlying workpiece still has valid rail geometry.
        auto* Wheel=R->TestAssemblyLine->WheelCell.Get();
        auto* Car=Wheel?Wheel->Assembly.Get():nullptr;
        FFactoryFrontSeatAttachments ResetCheck;
        if(!ResetCheck.Build(Car,Failure)){Finish();return;}
        ResetCheck.Reset();
        int32 Originals=0,Patches=0;
        for(TActorIterator<AVehicleProcessModule> It(GetWorld());It;++It)
        {
            if(It->VehicleFrame!=Car)continue;
            TInlineComponentArray<UStaticMeshComponent*> Meshes(*It);
            for(auto* Mesh:Meshes)if(UStaticMesh* Asset=Mesh->GetStaticMesh())
            {
                const FString Name=Asset->GetName();
                Originals+=Name==TEXT("SM_CamryFull_Body_InterfaceReview_MetalDark_01")?1:0;
                Patches+=(Name.StartsWith(TEXT("SM_Seat_Front_Attachment_")) || Name==TEXT("SM_Body_InterfaceReview_Remainder_Dark"))?1:0;
            }
        }
        if(Originals!=1 || Patches!=0){Failure=TEXT("앞좌석 시험 초기화 후 원본/중복 형상 확인 실패");Finish();return;}
        TestValues.Add(TEXT("front_attachment_reset"),1.);
        if (!Start()){Failure=R->Status;Finish();return;}
        FString Requested,Batch;
        const bool Single=FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleCase="),Requested);
        const bool IsBatch=FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleCases="),Batch,false);
        if(Single && IsBatch){Failure=TEXT("단일 부품과 목록 시험의 동시 지정");Finish();return;}
        if (Single || IsBatch)
        {
            TArray<FString> RequestedIds,Selection;
            if(IsBatch)Batch.ParseIntoArray(RequestedIds,TEXT(","),false);
            else RequestedIds.Add(Requested);
            for(auto Id:RequestedIds)
            {
                Id.TrimStartAndEndInline();
                if(!Id.StartsWith(TEXT("module:")))Id=TEXT("module:")+Id;
                const auto* Found=ModuleSequence.FindByPredicate([&](const FString& Known){return Known.Equals(Id,ESearchCase::IgnoreCase);});
                if(!Found||Selection.Contains(*Found)){Failure=TEXT("시험 부품 없음 또는 중복 · ")+Id;Finish();return;}
                Selection.Add(*Found);
            }
            if(Selection.IsEmpty()){Failure=TEXT("시험 부품 목록이 비었습니다");Finish();return;}
            if(FParse::Param(FCommandLine::Get(),TEXT("FactoryRepeatStationStock")))
            {
                // Reproduce a follower with the same supply constructor used
                // between production vehicles, before its conveyor starts.
                if(Selection.Num()!=1 || (Selection[0]!=TEXT("module:Seat_Front_L") && Selection[0]!=TEXT("module:Seat_Front_R")))
                {Failure=TEXT("반복 공급 시험에는 단일 앞좌석이 필요합니다");Finish();return;}
                FFactoryPipeline SupplyTemplate;
                SupplyTemplate.Capture(*this);
                auto& Before=Parts.FindChecked(Selection[0]);
                auto* Old=Before.Rigid.Get();
                auto* OldVisual=Old && Old->Visual.IsValid()?Cast<AVehicleProcessModule>(Old->Visual->GetOwner()):nullptr;
                if(!OldVisual || !Before.Supply){Failure=TEXT("반복 시험의 원래 공급물 누락");Finish();return;}
                const auto LocalCentre=[](const UPrimitiveComponent& Body)
                {return Body.GetComponentTransform().InverseTransformPosition(Body.GetCenterOfMass());};
                const double Mass=Old->Body->GetMass();
                const FVector Centre=LocalCentre(*Old->Body),Inertia=Old->Body->GetInertiaTensor();
                AFactoryPhysicsBody::Release(Before.Supply);Bodies.Remove(Before.Rigid);OpticalQueue.Remove(Before.Rigid);
                TotalMassKg-=Old->MassKg;Parts.Remove(Selection[0]);
                Old->Destroy();OldVisual->SetActorEnableCollision(false);OldVisual->SetActorHiddenInGame(true);OldVisual->VehicleFrame=nullptr;
                if(!SupplyTemplate.Supply(*this,FFactoryPipeline::EStock::Seat))
                {Failure=TEXT("후속 차량의 생산 공급대 복원 실패");Finish();return;}
                const auto& New=*Parts.FindChecked(Selection[0]).Rigid->Body;
                const double InertiaError=FVector::Dist(Inertia,New.GetInertiaTensor())/FMath::Max(1.,Inertia.Size());
                UE_LOG(LogTemp,Display,TEXT("REPEAT_SEAT_STOCK id=%s mass_delta_kg=%.5f com_delta_cm=%.5f relative_inertia_delta=%.6f"),
                    *Selection[0],New.GetMass()-Mass,FVector::Dist(Centre,LocalCentre(New)),InertiaError);
                if(FMath::Abs(New.GetMass()-Mass)>.01 || FVector::Dist(Centre,LocalCentre(New))>.01 || InertiaError>.001)
                {Failure=TEXT("후속 좌석의 질량·무게중심·관성이 원래 공급물과 다름");Finish();return;}
                TestValues.Add(TEXT("repeat_stock_verified"),1.);
            }
            if(FParse::Param(FCommandLine::Get(),TEXT("FactoryUpstreamFixture")))
            {
                TArray<FString> Upstream;
                FString Inputs;
                if(FParse::Value(FCommandLine::Get(),TEXT("FactoryUpstreamParts="),Inputs,false))
                {
                    TArray<FString> Names;Inputs.ParseIntoArray(Names,TEXT(","));
                    for(const auto& Name:Names)
                    {
                        const FString Id=TEXT("module:")+Name;
                        if(!ModuleSequence.Contains(Id) || Upstream.Contains(Id) || Selection.Contains(Id))
                        {Failure=TEXT("유효하지 않은 선행 부품 · ")+Id;Finish();return;}
                        Upstream.Add(Id);
                    }
                }
                else for(const auto& Id:ModuleSequence)
                {
                    if(Id==Selection[0])break;
                    if(Selection.Contains(Id)){Failure=TEXT("선행 치구에 포함된 작업 부품 · ")+Id;Finish();return;}
                    Upstream.Add(Id);
                }
                if(!InstallStationTestFixture(Upstream)){Finish();return;}
            }
            ModuleSequence=MoveTemp(Selection);
            TestValues.Add(TEXT("filtered"),1.);
            if(IsBatch)TestValues.Add(TEXT("batch"),1.);
        }
        TestValues.Add(TEXT("case_count"),ModuleSequence.Num());
        double TravelRatio=1.;
        if(FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleTravelRatio="),TravelRatio))
        {
            if(!Single || ModuleSequence.Num()!=1 || !FMath::IsFinite(TravelRatio) || TravelRatio<.1 || TravelRatio>1.)
            {Failure=TEXT("운반 속도 비교에는 단일 작업과 0.1~1.0의 속도 비율이 필요합니다.");Finish();return;}
            Parts.FindChecked(ModuleSequence[0]).Settings.Travel=TravelRatio;
        }
        Clock=.001;
        Sample();
        // A glass-only selection still follows the normal conveyor hand-off:
        // settle at the cabin datum first, then index from there to glazing.
        const bool FirstIsGlass=FFactoryModuleStation::UsesGlassArm(ModuleSequence[ModuleIndex]);
        if(FirstIsGlass)TestValues.Add(TEXT("initial_cabin_stop"),1.);
        TransferTo(FirstIsGlass?CabinDock:ModuleDock(ModuleSequence[ModuleIndex]),ELineStage::DockCabin);
        TestPhase=1;
        return;
    }
    Clock+=Dt;
    AdvanceFeeds(Dt);
    UpdateVacuumGrips(Dt);
    Sample();
    const bool Docked=DriveCarriage(Dt);
    if (!bRunning || !Vehicle.IsValid()){Failure=TEXT("시험 차체 또는 운반 제어 소실 · ")+Failure;Finish();return;}
    if (TestPhase==1)
    {
        const bool Intermediate=TestValues.Contains(TEXT("initial_cabin_stop"));
        const FTransform Dock=Intermediate?CabinDock:ModuleDock(ModuleSequence[ModuleIndex]);
        StableTime=ConfirmVehicleDock(Dock,Docked)?StableTime+Dt:0.;
        if(StableTime>.4)
        {
            StableTime=0.;
            if(Intermediate){TestValues.Remove(TEXT("initial_cabin_stop"));TransferTo(ModuleDock(ModuleSequence[ModuleIndex]),ELineStage::DockCabin);}
            else TestPhase=2;
        }
        else if((PhaseTime+=Dt)>150)
        {
            Failure=FString::Printf(TEXT("실내 도크 도달 실패 · 차체 편차 mm %s · 운반대 축 오차 %.2f mm"),
                *((MeasuredVehicle.GetLocation()-Dock.GetLocation())*10.).ToCompactString(),
                10.*FVector::DotProduct(CarriageTarget-MeasuredCarriage.GetLocation(),RailAxis));
            Finish();
        }
        return;
    }
    if (!ModuleSequence.IsValidIndex(ModuleIndex)){Finish();return;}
    auto& Part=Parts.FindChecked(ModuleSequence[ModuleIndex]);
#if UE_TRACE_ENABLED
    static const bool CaptureContact=FParse::Param(FCommandLine::Get(),TEXT("FactoryContactTrace"));
    if(CaptureContact && !TestValues.Contains(TEXT("contact_trace_attempted")))
    {
        const FVector Center=Part.Rigid->ShapeInVisual.GetLocation();
        const bool Near=IsValid(Part.Grip) &&
            FVector::Dist(Part.Measured.TransformPosition(Center),Part.MeasuredTarget.TransformPosition(Center))<=15.;
        if(!Near)TestValues.Remove(TEXT("contact_trace_since"));
        else
        {
            const double Now=FPlatformTime::Seconds();
            if(!TestValues.Contains(TEXT("contact_trace_since")))TestValues.Add(TEXT("contact_trace_since"),Now);
            if(Now-TestValues[TEXT("contact_trace_since")]>=5.)
            {
                TestValues.Add(TEXT("contact_trace_attempted"),1.);
                const auto File=FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir()/
                    (TEXT("FactoryContact_")+Part.Id.RightChop(7)+TEXT("_")+ProductId.ToString(EGuidFormats::Digits)+TEXT(".utrace")));
                const bool Saved=FTraceAuxiliary::WriteSnapshot(*File,16*1024*1024);
                UE_LOG(LogTemp,Display,TEXT("FACTORY_CONTACT_TRACE saved=%d file=%s"),Saved,*File);
            }
        }
    }
#endif
    if(FParse::Param(FCommandLine::Get(),TEXT("FactorySeatRepeatStart")) && !TestValues.Contains(TEXT("repeat_seat_start")))
    {
        const auto* Previous=Parts.Find(AFactoryFoldingBench::PartId);
        if(!Previous || !FFactoryModuleStation::PrimeRepeatSeatStart(GetOwner(),*Vehicle.Get(),*Previous,Failure))
        {if(Failure.IsEmpty())Failure=TEXT("후석 작업 후의 손목 시작 자세 누락");Finish();return;}
        TestValues.Add(TEXT("repeat_seat_start"),1.);
    }
    // The feed rail's measured destination is the centre of the collision
    // body. Its orientation at arrival is fixed by the physical fixture.
    if(!TestValues.Contains(Part.Id+TEXT(".start_s")))TestRackPose=Part.Rigid->VisualPose();
    const FTransform Rack=TestRackPose;
    const FString DistanceKey=Part.Id+TEXT(".motion");
    TestValues.FindOrAdd(DistanceKey)=FMath::Max(TestValues.FindRef(DistanceKey),
        FVector::Distance(Part.Rigid->VisualPose().GetTranslation(),Rack.GetTranslation()));
    auto& ModuleStation=Handler(Part.Id);
    if(!TestValues.Contains(Part.Id+TEXT(".start_s")))TestValues.Add(Part.Id+TEXT(".start_s"),Clock);
    const FString PreviousWrist=TEXT("previous_wrist/")+Part.SensorRobotId;
    if(!Part.Vision.Chassis.Valid())ReuseLockedChassisView(Part);
    if(PauseAtTurn && !TestValues.Contains(TEXT("turn_paused_at")) && Part.Id==TEXT("module:Seat_Front_L") &&
        ModuleStation.IsTraversingWaypoint(PauseWaypoint) && !UFactoryPhysicsConstraint::Broken(Part.Grip))
    {
        LineStage=ELineStage::Cabin;
        Stop();
        TestValues.Add(TEXT("turn_paused_at"),Clock);
        return;
    }
    const auto State=ModuleStation.Step(GetOwner(),*Vehicle.Get(),Part,Dt,Clock,MaxSampleAge,ActualVacuumPressurePa,ModuleDock(Part.Id),MeasuredCarriage);
    if(ModuleStation.CushionAnchorErrorMm.X>=0.)
    {
        TestValues.FindOrAdd(Part.Id+TEXT(".anchor_L"))=ModuleStation.CushionAnchorErrorMm.X;
        TestValues.FindOrAdd(Part.Id+TEXT(".anchor_R"))=ModuleStation.CushionAnchorErrorMm.Y;
    }
    if (Part.bMounted) RegisterInstalledBody(Part.Rigid.Get());
    if (IsValid(Part.Grip) && !UFactoryPhysicsConstraint::Broken(Part.Grip))
    {
        const FVector Center=Part.Rigid->Body->GetComponentLocation();
        if(!TestValues.Contains(Part.Id+TEXT(".grip")))
        {
            TestValues.Add(Part.Id+TEXT(".pickup_x"),Center.X);
            TestValues.Add(Part.Id+TEXT(".pickup_y"),Center.Y);
            TestValues.Add(Part.Id+TEXT(".pickup_z"),Center.Z);
            if(Part.Id==TEXT("module:Seat_Front_L"))
            {
                const FVector RackUp=(Part.MountInVehicle*ModuleDock(Part.Id)).GetUnitAxis(EAxis::Z);
                const FVector SeatUp=Part.Rigid->VisualPose().GetUnitAxis(EAxis::Z);
                const double Tilt=FMath::Acos(FMath::Clamp(RackUp.Dot(SeatUp),-1.,1.));
                TestValues.Add(Part.Id+TEXT(".pickup_tilt"),FMath::RadiansToDegrees(Tilt));
            }
        }
        const FVector Pickup(TestValues.FindRef(Part.Id+TEXT(".pickup_x")),TestValues.FindRef(Part.Id+TEXT(".pickup_y")),
            TestValues.FindRef(Part.Id+TEXT(".pickup_z")));
        double& HeldDistance=TestValues.FindOrAdd(Part.Id+TEXT(".held_distance"));
        HeldDistance=FMath::Max(HeldDistance,FVector::Distance(Center,Pickup));
        TestValues.FindOrAdd(Part.Id+TEXT(".grip"))=1;
    }
    const bool HasMount=IsValid(Part.Mount) && !UFactoryPhysicsConstraint::Broken(Part.Mount);
    const bool Released=TestValues.Contains(Part.Id+TEXT(".grip")) && !IsValid(Part.Grip);
    if(HasMount && Released)TestValues.FindOrAdd(Part.Id+TEXT(".hold"))+=Dt;
    if (State==EFactoryModuleStep::Running)return;
    TestValues.FindOrAdd(Part.Id+TEXT(".planning_wall"))=Part.ContactPlanWallSeconds;
    TestValues.FindOrAdd(Part.Id+TEXT(".handling_s"))=Clock-TestValues[Part.Id+TEXT(".start_s")];
    TestValues.FindOrAdd(Part.Id+TEXT(".travel_ratio"))=Part.Settings.Travel;
    const auto FinalDatums=FFactorySeatDatumInspection::Measure(Part,Vehicle.Get(),Clock,MaxSampleAge);
    if(FinalDatums.Count==4 && FinalDatums.bValid)
        TestValues.FindOrAdd(Part.Id+TEXT(".foot_error"))=FinalDatums.Points[FinalDatums.Worst].ErrorMm();
    TestValues.FindOrAdd(Part.Id+TEXT(".mount"))=HasMount?1.:0.;
    TestValues.FindOrAdd(Part.Id+TEXT(".released"))=Released?1.:0.;
    TestValues.FindOrAdd(Part.Id+TEXT(".speed"))=Part.SpeedMps;
    TestValues.FindOrAdd(Part.Id+TEXT(".wrist"))=ModuleStation.ToolInstanceId();
    TestValues.FindOrAdd(Part.Id+TEXT(".empty_travel"))=ModuleStation.MeasuredRackTravelCm;
    const bool HandoffValid=!TestValues.Contains(PreviousWrist) ||
        (TestValues.FindRef(PreviousWrist)==ModuleStation.ToolInstanceId() &&
         ModuleStation.MeasuredRackTravelCm+.55>=ModuleStation.RackDistanceCm);
    FString RowIssue;
    const auto* SeatSet=SeatRow(Part.Id);
    const bool Together=!SeatSet || SeatSet->CheckVisuals(Part.Rigid->VisualPose(),RowIssue);
    int32 TestFixtureRank=INDEX_NONE;
    const bool ExpectUpright=Runtime()->bAssembleRearSeatAsRow && Part.Id==TEXT("module:Seat_Front_L") &&
        !FParse::Value(FCommandLine::Get(),TEXT("FactorySeatFixtureRank="),TestFixtureRank);
    const double* PickupTilt=TestValues.Find(Part.Id+TEXT(".pickup_tilt"));
    const bool SupplyPoseValid=!ExpectUpright || (PickupTilt && *PickupTilt<=Part.Settings.AngleDeg);
    const bool Passed=State==EFactoryModuleStep::Complete && Part.Vision.Pickup.Valid() && Part.Vision.Chassis.Valid()
        && HandoffValid && Together && SupplyPoseValid && Part.bMounted && !IsValid(Part.Grip)
        && TestValues.FindRef(Part.Id+TEXT(".held_distance"))>25 && TestValues.FindRef(Part.Id+TEXT(".hold"))>=.25
        && !UFactoryPhysicsConstraint::Broken(Part.Mount) && Part.SpeedMps<=.01 && Part.ErrorMm<=5;
    const FString Detail=!HandoffValid && State==EFactoryModuleStep::Complete ?
        TEXT("연속 공정 공구 동일성 또는 빈 공구 이송 거리 확인 실패") :
        !SupplyPoseValid && State==EFactoryModuleStep::Complete?FString(TEXT("왼쪽 앞좌석 픽업 시 공급 자세 기울기 초과")):Passed?ModuleStation.Status:
        State==EFactoryModuleStep::Complete&&!Together?RowIssue:ModuleStation.Error;
    UE_LOG(LogTemp,Display,TEXT("MODULE_STATION_CHECK %s pass=%d detail=%s"),*Part.Id,Passed,*Detail);
    TestResults.Add({Part.Id+TEXT("|")+Detail,Passed});
    TestValues.FindOrAdd(Part.Id+TEXT(".error"))=Part.ErrorMm;
    if (Passed)
    {
        if(ModuleStation.SaveVerifiedRoute(Part))
            UE_LOG(LogTemp,Display,TEXT("FACTORY_SEAT_ROUTE_BAKED %s"),*Part.Id);
        TestValues.FindOrAdd(PreviousWrist)=ModuleStation.ToolInstanceId();
        ModuleStation.FinishJob();
    }
    if (!Passed)
    {
        ModuleStation.Clear();
        TestValues.Remove(PreviousWrist);
        if(Part.bMounted)UnregisterInstalledBody(Part.Rigid.Get());
        AFactoryPhysicsBody::Release(Part.Grip);
        AFactoryPhysicsBody::Release(Part.Mount);
        AFactoryPhysicsBody::Release(Part.Supply);
        Part.bMounted=false;
        Part.Rigid->ResetPose(Rack);
        Part.Supply=AFactoryPhysicsBody::Connect(GetOwner(),Part.Rigid->Body,nullptr,Part.Rigid->GetActorTransform());
        if(FParse::Param(FCommandLine::Get(),TEXT("FactoryStopOnModuleFailure"))){Finish();return;}
    }
    ++ModuleIndex;
    if(ModuleSequence.IsValidIndex(ModuleIndex) && !ModuleDock(Part.Id).Equals(ModuleDock(ModuleSequence[ModuleIndex])))
    {
        TransferTo(ModuleDock(ModuleSequence[ModuleIndex]),ELineStage::DockCabin);
        TestPhase=1;
    }
    if (ModuleIndex==ModuleSequence.Num())Finish();
    else if(TestValues.Contains(TEXT("batch")))Finish(false);
}

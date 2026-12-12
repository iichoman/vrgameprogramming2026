#include "FactoryWristCamera.h"
#include "FactoryChaosSimulation.h"
#include "FactoryPhysicsBody.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Dom/JsonObject.h"
#include "Misc/Paths.h"
#include "Misc/CommandLine.h"

void UFactoryChaosSimulation::AddWheelCaseJig(const FVector& Supply,const FVector& Hub)
{
    // A physical stanchion on the inbound side of the hub, leaving both sides open.
    FVector Centre=FMath::Lerp(Supply,Hub,.36)-WheelStation.GetUnitAxis(EAxis::X)*16.;
    const double Top=Supply.Z-1.;
    Centre.Z=Top*.5;
    auto* Post=NewObject<UStaticMeshComponent>(GetOwner(),MakeUniqueObjectName(GetOwner(),UStaticMeshComponent::StaticClass(),TEXT("WheelCaseJig")),RF_Transient);
    GetOwner()->AddInstanceComponent(Post);
    Post->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));
    Post->SetMobility(EComponentMobility::Movable);
    Post->SetCollisionProfileName(TEXT("BlockAll"));Post->SetGenerateOverlapEvents(false);
    Post->SetWorldTransform(FTransform(WheelStation.GetRotation(),Centre,FVector(8.,10.,Top)/100.));
    Post->RegisterComponent();TransferBeds.Add(Post);
    UE_LOG(LogTemp,Display,TEXT("ASSEMBLY_FIXTURE original_cm=%s shifted_cm=%s post_cm=%s size_cm=8,10,%.2f"),
        *DefaultSupplyCentre.ToString(),*ShiftedSupplyCentre.ToString(),*Centre.ToString(),Top);
}

bool UFactoryChaosSimulation::PlanWheel(FFactoryChaosJob& J,FFactoryChaosPart& P,const FTransform& Hub,const FVector& Out)
{
    if(!P.Rigid->Visual.IsValid()){Fault(TEXT("실제 휠 메시 연결 소실"),&J);return false;}
    auto& In=J.PathInput;auto& Arm=*J.Robot.Get();
    if(!J.PendingAssembly)
    {
        J.PlanStartWall=FPlatformTime::Seconds();J.PlanRequestedUtc=FDateTime::UtcNow();
        In=FAssemblyPathInput();
        In.Pickup=P.Vision.Pickup.ObjectWorld;In.Mount=Hub;In.Outward=Out.GetSafeNormal();
        In.PartCentre=P.Rigid->ShapeInVisual.GetLocation();In.RadiusM=P.WheelRadiusM;In.MassKg=P.Rigid->MassKg;
        In.Gravity=FMath::Abs(GetWorld()->GetGravityZ())*.01;
        In.CapacityN=P.Settings.GripN*P.Settings.Friction*(MechanicalGripCapacityN/1500.);
        In.MomentArmM=.15; // same force-to-torque limit as the physical jaw constraint
        const double Pad=100.*Arm.WheelJaw.PadRadiusM;
        In.Insertion=100.*P.WheelWidthM+2.*Pad;In.Withdrawal=In.Insertion+2.*Pad;
        In.Lift=100.*In.RadiusM;In.Entry=In.Insertion+In.Lift;
        In.PickupClearance=In.Insertion;
        In.TravelRate=P.Settings.Travel;In.ReturnRate=P.Settings.Return;In.ApproachRate=P.Settings.Approach;
        if(!SingleWheelCase.IsEmpty())FParse::Value(FCommandLine::Get(),TEXT("FactoryWheelCandidateRank="),In.CandidateRank);
        const FVector WheelAxis=Hub.InverseTransformVectorNoScale(In.Outward);
        for(double Roll:{0.,-15.,15.})
        {
            auto Grip=P.TCPInPart;const FQuat Rotation(WheelAxis,FMath::DegreesToRadians(Roll));
            Grip.SetLocation(In.PartCentre+Rotation.RotateVector(Grip.GetLocation()-In.PartCentre));
            Grip.SetRotation((Rotation*Grip.GetRotation()).GetNormalized());
            In.Grasps.Add(Grip);
        }
        const FString Directory=SingleWheelCase.IsEmpty()?FPaths::ProjectSavedDir()/TEXT("FactoryAssemblyRoutes"):
            FPaths::ProjectSavedDir()/TEXT("FactoryWheelCases")/ProductId.ToString(EGuidFormats::Digits);
        J.PathCache=FPaths::ConvertRelativePathToFull(Directory/(J.Task.Id+TEXT(".assemblyroute")));
        UE_LOG(LogTemp,Display,TEXT("ASSEMBLY_PLAN planner=reverse_assembly task=%s pickup=%s hub=%s cache=%s"),
            *J.Task.Id,*In.Pickup.ToString(),*Hub.ToString(),*J.PathCache);
        J.PendingAssembly=FactoryAssemblyPathPlanner::Begin(Arm,*P.Rigid->Visual.Get(),In,J.PathCache);
    }
    auto Path=MakeShared<FAssemblyPath>();FString Why;
    const auto State=J.PendingAssembly->Advance(*Path,Why);
    if(State==FactoryAssemblyPathPlanner::EProgress::Pending)return false;
    J.PendingAssembly.Reset();
    const bool OK=State==FactoryAssemblyPathPlanner::EProgress::Ready;
    J.SearchWall=FPlatformTime::Seconds()-J.PlanStartWall;
    if(!OK){Fault(TEXT("휠 조립 경로 탐색 실패 · ")+Why,&J);return false;}
    if(!Path->ApproachBlocker.IsEmpty()){++P.TravelDetours;++Arm.WristCamera->Detours;Arm.WristCamera->AvoidanceState=Path->ApproachBlocker;}
    UE_LOG(LogTemp,Display,TEXT("DEPTH_APPROACH task=%s method=%s obstacle=%s"),*J.Task.Id,Path->bCacheHit?TEXT("revalidated_cache"):*Path->ApproachMethod,*Path->ApproachBlocker);
    if(!Path->bCacheHit)++Arm.PlannedRouteCount;
    J.AssemblyPath=Path;P.TCPInPart=Path->GripInPart;
    UE_LOG(LogTemp,Display,TEXT("ASSEMBLY_SELECTED task=%s grasp=%d candidates=%d qualified=%d cache_hit=%d method=%s estimate_s=%.3f search_wall_s=%.3f"),
        *J.Task.Id,Path->Selected,Path->Candidates,Path->Qualified,Path->bCacheHit,*Path->TransferMethod,Path->EstimatedSeconds,J.SearchWall);
    return true;
}

void UFactoryChaosSimulation::ObserveWheelContacts(ARobotArm& Arm,AFactoryPhysicsBody& Wheel)
{
    auto Observe=[&](AFactoryPhysicsBody& Body)
    {
        Body.BlockingContact.RemoveAll(this);
        Body.BlockingContact.AddUObject(this,&UFactoryChaosSimulation::WheelContact);
    };
    Observe(Wheel);for(auto Link:Arm.ChaosPhysics->Links)Observe(*Link);
}

void UFactoryChaosSimulation::WheelContact(AFactoryPhysicsBody& Body,AActor* Other,UPrimitiveComponent* Component)
{
    if(!bRunning)return;
    auto* Counterpart=Cast<AFactoryPhysicsBody>(Other);
    for(auto& J:Jobs)
    {
        if(J.Task.PartType!=TEXT("wheel")||J.bComplete||!J.Robot.IsValid())continue;
        auto* P=Parts.Find(J.Task.PartId);if(!P||!P->Rigid.IsValid()||!P->AutomaticPath.IsSet())continue;
        const auto& Robot=*J.Robot->ChaosPhysics;
        const int32 Link=Robot.Links.IndexOfByKey(&Body);
        const bool Wheel=P->Rigid.Get()==&Body;
        if(!Wheel&&Link==INDEX_NONE)continue;
        const int32 OtherLink=Robot.Links.IndexOfByKey(Counterpart);
        if((Link!=INDEX_NONE&&OtherLink!=INDEX_NONE&&FMath::Abs(Link-OtherLink)<=1)
            ||(Link==0&&Counterpart==Robot.Base.Get()))continue;
        const bool JawAndWheel=(Wheel&&OtherLink>=4)||(Link>=4&&Counterpart==P->Rigid.Get());
        if(JawAndWheel&&J.Stage>=1&&J.Stage<=7)continue;
        if(JawAndWheel&&J.Stage==8
            &&FVector::Dist(J.Robot->GetTCPWorld().GetLocation(),MeasuredVehicle.TransformPosition(J.ReleasedTCPInVehicle))<=100.*P->WheelWidthM)continue;
        const bool Hub=Counterpart&&Counterpart->PartId==
            (J.Task.Id.EndsWith(TEXT("fl"))||J.Task.Id.EndsWith(TEXT("fr"))?TEXT("module:RunningGear_Front"):TEXT("module:RunningGear_Rear"));
        if(Wheel&&Hub&&J.Stage>=5 && P->ErrorMm<=P->Settings.PositionMm+10.)continue;
        if(Wheel&&J.Stage<=2&&Component&&Component->ComponentHasTag(TEXT("FactoryWheelSupport")))continue;
        ++J.ForbiddenContacts;
        if(J.ForbiddenContacts==1)J.ForbiddenPair=FString::Printf(TEXT("stage=%d %s / %s"),J.Stage,*Body.PartId,*Body.LastContact);
    }
}

bool UFactoryChaosSimulation::RecordWheelCase(FJsonObject& O) const
{
    if(Jobs.Num()!=1)return false;
    const auto& J=Jobs[0];const auto* P=Parts.Find(J.Task.PartId);
    if(!P||!P->Rigid.IsValid()||!J.Robot.IsValid())return false;
    const bool Auto=P->AutomaticPath.Get(false);
    O.SetStringField(TEXT("planner"),!P->AutomaticPath.IsSet()?TEXT("pending"):Auto?TEXT("reverse_assembly"):TEXT("preset"));
    O.SetBoolField(TEXT("assembly_planner_called"),J.PlanStartWall>=0.);
    O.SetStringField(TEXT("fixture"),bStockWheelFixture?TEXT("stock"):TEXT("shifted_with_jig"));
    O.SetStringField(TEXT("default_supply_centre_cm"),DefaultSupplyCentre.ToString());
    O.SetStringField(TEXT("shifted_supply_centre_cm"),ShiftedSupplyCentre.ToString());
    if(J.PlanStartWall>=0.)O.SetStringField(TEXT("observed_pickup_pose"),J.PathInput.Pickup.ToString());
    O.SetStringField(TEXT("route_file"),J.PathCache);
    O.SetNumberField(TEXT("legacy_route_hits"),J.Robot->TaughtRouteHits);
    const int32 LegacyPlans=J.Robot->PlannedRouteCount-(J.AssemblyPath&&!J.AssemblyPath->bCacheHit?1:0);
    O.SetNumberField(TEXT("legacy_online_segments"),LegacyPlans);
    O.SetNumberField(TEXT("geometry_search_wall_s"),J.SearchWall);
    if(J.PlanStartWall>=0.)O.SetStringField(TEXT("plan_requested_utc"),J.PlanRequestedUtc.ToIso8601());
    if(J.FirstPassedWall>=0.)O.SetStringField(TEXT("physical_pass_utc"),J.PlanPassedUtc.ToIso8601());
    O.SetNumberField(TEXT("first_chaos_pass_wall_s"),J.FirstPassedWall);
    O.SetNumberField(TEXT("pickup_to_retreat_sim_s"),P->GripObservedAt<0||J.RetreatAt<0?-1:J.RetreatAt-P->GripObservedAt);
    O.SetNumberField(TEXT("grip_observed_at_s"),P->GripObservedAt);
    O.SetNumberField(TEXT("carried_cm"),P->CarriedDistanceCm);
    O.SetNumberField(TEXT("withdrawal_cm"),J.VerifiedWithdrawalCm);
    O.SetNumberField(TEXT("release_hold_s"),J.RetentionSeconds);
    O.SetNumberField(TEXT("forbidden_contacts"),J.ForbiddenContacts);
    O.SetStringField(TEXT("first_forbidden_contact"),J.ForbiddenPair);
    const bool Retained=P->IsRetainedOn(Vehicle.Get())&&!P->Grip;
    O.SetBoolField(TEXT("retained_after_retreat"),Retained);
    const auto Plant=P->Rigid->VisualPose(),Hub=J.TargetInVehicle*Vehicle->VisualPose();
    const auto* MeshRoot=P->Rigid->Visual.Get();
    const double MeshTravel=MeshRoot&&P->GripObservedAt>=0.?FVector::Dist(MeshRoot->GetComponentLocation(),P->PickupPosition):0.;
    const double MeshToBody=MeshRoot?10.*FVector::Dist(MeshRoot->GetComponentLocation(),Plant.GetLocation()):-1.;
    O.SetNumberField(TEXT("visible_mesh_displacement_cm"),MeshTravel);
    O.SetNumberField(TEXT("visible_mesh_body_residual_mm"),MeshToBody);
    const double Mm=FVector::Dist(Plant.GetLocation(),Hub.GetLocation())*10.;
    const double Deg=FMath::RadiansToDegrees(Plant.GetRotation().AngularDistance(Hub.GetRotation()));
    O.SetNumberField(TEXT("final_position_mm"),Mm);O.SetNumberField(TEXT("final_angle_deg"),Deg);
    O.SetNumberField(TEXT("position_tolerance_mm"),P->Settings.PositionMm);O.SetNumberField(TEXT("angle_tolerance_deg"),P->Settings.AngleDeg);
    const bool Mounted=J.bComplete&&P->Vision.Pickup.Valid()&&P->Vision.Chassis.Valid()&&J.ForbiddenContacts==0&&P->GripObservedAt>0.&&P->CarriedDistanceCm>5.
        &&MeshTravel>5.&&MeshToBody>=0.&&MeshToBody<1.&&J.RetentionSeconds>=.5&&Retained
        &&Mm<=P->Settings.PositionMm&&Deg<=P->Settings.AngleDeg&&J.VerifiedWithdrawalCm>=J.WheelWithdrawalCm()-.5;
    const bool FixtureMatches=bStockWheelFixture?DefaultSupplyCentre.Equals(ShiftedSupplyCentre,.001):
        FVector::Dist(DefaultSupplyCentre,ShiftedSupplyCentre)>1.;
    if(!Auto)
    {
        const bool UsedPreset=bStockWheelFixture?J.Robot->TaughtRouteHits==FAssemblyPath::Withdraw+1 && P->bHomeConfirmed:LegacyPlans>0;
        return Mounted&&FixtureMatches&&UsedPreset&&P->AutomaticPath.IsSet()&&J.PlanStartWall<0.&&!J.AssemblyPath
            &&J.CommandedAssemblyLegs==0&&J.PathCache.IsEmpty()&&J.Robot->TaughtRouteHits+LegacyPlans>=FAssemblyPath::Withdraw+1;
    }
    if(!J.AssemblyPath)return false;
    const auto& Path=*J.AssemblyPath;
    O.SetNumberField(TEXT("manual_waypoints"),0); // the planner API accepts only scenes and part recipes
    O.SetNumberField(TEXT("assembly_cache_hits"),Path.bCacheHit?1:0);
    O.SetNumberField(TEXT("candidates"),Path.Candidates);O.SetNumberField(TEXT("qualified"),Path.Qualified);
    O.SetNumberField(TEXT("physical_candidate_rank"),J.PathInput.CandidateRank+1);
    O.SetNumberField(TEXT("selected_grasp"),Path.Selected);O.SetStringField(TEXT("transfer_method"),Path.TransferMethod);
    O.SetStringField(TEXT("direct_blocker"),Path.DirectBlocker);
    const double HomeSeconds=Path.Legs[FAssemblyPath::Home].Duration/FMath::Clamp(J.PathInput.ReturnRate,.1,1.);
    O.SetNumberField(TEXT("estimated_approach_through_retreat_s"),Path.EstimatedSeconds-HomeSeconds);
    O.SetNumberField(TEXT("estimated_grip_through_retreat_motion_s"),Path.EstimatedFromGrip-HomeSeconds);
    O.SetNumberField(TEXT("estimated_approach_through_home_s"),Path.EstimatedSeconds);
    O.SetNumberField(TEXT("estimated_home_motion_s"),HomeSeconds);
    TArray<TSharedPtr<FJsonValue>> Executed;
    const TCHAR* Names[]={TEXT("approach"),TEXT("pickup"),TEXT("lift"),TEXT("transfer"),TEXT("align"),TEXT("insert"),TEXT("withdraw"),TEXT("home")};
    for(int32 I=0;I<FAssemblyPath::Count;++I)
        if(J.CommandedAssemblyLegs&(1u<<I))Executed.Add(MakeShared<FJsonValueString>(Names[I]));
    O.SetArrayField(TEXT("commanded_planner_legs"),Executed);
    const bool AvoidedJig=Path.DirectBlocker.Contains(TEXT("WheelCaseJig"))&&Path.TransferMethod!=TEXT("cartesian");
    O.SetBoolField(TEXT("bypassed_blocking_jig"),AvoidedJig);
    return Mounted&&FixtureMatches&&J.Robot->TaughtRouteHits==0&&LegacyPlans==0&&!Path.bCacheHit&&Path.Qualified>0
        &&(bStockWheelFixture||AvoidedJig)&&Executed.Num()==FAssemblyPath::Count&&J.RecoveryAttempts==0
        &&IFileManager::Get().FileExists(*J.PathCache);
}

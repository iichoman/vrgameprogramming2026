#include "SensorAssemblyLine.h"
#include "FactoryRuntime.h"
#include "AutonomousAssemblyLine.h"
#include "AssemblyDebugVisualization.h"
#include "WheelAssemblyCell.h"
#include "DoorAssemblyCell.h"
#include "RobotArm.h"
#include "CamryAssembly.h"
#include "Components/SceneComponent.h"
#include "EngineUtils.h"
#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include "DrawDebugHelpers.h"

namespace
{
bool Within(const FVector& P,const FVector& Extent) { return FMath::Abs(P.X)<=Extent.X && FMath::Abs(P.Y)<=Extent.Y && FMath::Abs(P.Z)<=Extent.Z; }
void Publish(FLineSensorReading& R, FName Id, FVector Value, double Now, bool Valid=true)
{ R.SensorId=Id; R.Value=Value; R.MeasuredAt=Now; R.bValid=Valid; }
}
void UArrivalSensorBank::Reset(AActor* InVehicle,const FTransform& InStation)
{
    Vehicle=InVehicle; Station=InStation; LastSample=-1; bPublishPosition=true;
    Occupancy=Arrival=Position=Speed=FLineSensorReading();
    Sample(0);
}
bool UArrivalSensorBank::Healthy(double Now) const
{ return Occupancy.Fresh(Now,MaxAge) && Arrival.Fresh(Now,MaxAge) && Position.Fresh(Now,MaxAge) && Speed.Fresh(Now,MaxAge); }
void UArrivalSensorBank::Sample(double Now)
{
    if (LastSample>=0 && Now-LastSample+1.e-9<SamplePeriod) return;
    if (!IsValid(Vehicle)) { Occupancy.bValid=Arrival.bValid=Position.bValid=Speed.bValid=false; return; }
    const FVector Local=Station.InverseTransformPosition(Vehicle->GetActorLocation());
    const bool Observed=Within(Local,ObservationHalfExtentCm);
    const FVector MeasuredSpeed=LastSample>=0 ? (Local-PreviousPosition)/(Now-LastSample) : FVector::ZeroVector;
    bool Occupied=Within(Local,FVector(250,150,150));
    for (TActorIterator<AActor> It(GetWorld());It;++It)
        if (*It!=Vehicle && It->ActorHasTag(TEXT("SensorWorkpiece")) && Within(Station.InverseTransformPosition(It->GetActorLocation()),FVector(250,150,150))) Occupied=true;
    Publish(Occupancy,TEXT("ZONE_OCCUPIED"),FVector(Occupied?1:0,0,0),Now);
    Publish(Arrival,TEXT("ARRIVAL_SWITCH"),FVector(Within(Local,ArrivalHalfExtentCm)?1:0,0,0),Now);
    if (bPublishPosition) Publish(Position,TEXT("BODY_POSITION"),Local,Now,Observed);
    Publish(Speed,TEXT("BODY_SPEED"),MeasuredSpeed,Now,Observed && LastSample>=0);
    PreviousPosition=Local; LastSample=Now;
}
void UConveyorPlant::Reset(AActor* InVehicle,AActor* InCarriage,FVector InTarget)
{ Vehicle=InVehicle; Carriage=InCarriage; Target=InTarget; Velocity=FVector::ZeroVector; bRun=false; bJammed=false; }
void UConveyorPlant::Step(double Dt)
{
    if (!Vehicle || !Carriage) return;
    if (bJammed) { Velocity=FVector::ZeroVector; return; }
    const FVector Error=Target-Vehicle->GetActorLocation();
    const double Remaining=Error.Size();
    const double DesiredSpeed=bRun ? FMath::Min(CruiseSpeedCmS,FMath::Sqrt(2*AccelerationCmS2*Remaining)) : 0;
    const FVector Desired=Error.GetSafeNormal()*DesiredSpeed;
    Velocity+=(Desired-Velocity).GetClampedToMaxSize(AccelerationCmS2*Dt);
    FVector Delta=Velocity*Dt;
    if (bRun && Delta.Size()>=Remaining) { Delta=Error; Velocity=FVector::ZeroVector; }
    Vehicle->AddActorWorldOffset(Delta,false);
    Carriage->AddActorWorldOffset(Delta,false);
}
ASensorAssemblyLine::ASensorAssemblyLine()
{
    Sensors=CreateDefaultSubobject<UArrivalSensorBank>(TEXT("ArrivalSensors"));
    Conveyor=CreateDefaultSubobject<UConveyorPlant>(TEXT("ConveyorPlant"));
}
void ASensorAssemblyLine::Record(const FString& Kind,const FString& Message)
{
    const FString Row=FString::Printf(TEXT("%.4f,%s,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%d,%s\n"),SensorTime,*Kind,*Message,
        Sensors->Position.Value.X,Sensors->Position.Value.Y,Sensors->Position.Value.Z,Sensors->Speed.Value.Size(),
        SensorTime-Sensors->Position.MeasuredAt,Sensors->Healthy(SensorTime)?1:0,
        Sensors->Arrival.Value.X>.5?1:0,Sensors->Occupancy.Value.X>.5?1:0,int32(ArrivalPhase),
		WheelCell ? *WheelCell->GetLeftSensorSummary() : TEXT("no wheel cell"));
    if (!EventLog.IsEmpty()) FFileHelper::SaveStringToFile(Row,*EventLog,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,&IFileManager::Get(),FILEWRITE_Append);
}
bool ASensorAssemblyLine::ResetLine()
{
    if (Conveyor) Conveyor->CommandRun(false);
    if (WheelCell) WheelCell->bEnableTransport=true;
	if (WheelCell) WheelCell->bSensorDrivenLeftRobot=true;
    if (!Super::ResetLine()) return false;
    WheelCell->bEnableTransport=false;
    SensorTime=Remainder=RunTime=StableTime=NoProgressTime=0;
    MaxDockOvershootCm=0;bDockOvershootRecovered=false;bOvershootOutbound=bOvershootReturning=false;
    bInjected=bStopRecorded=bLoggedComplete=false; LastLeftRobotState.Reset();
    ArrivalPhase=EArrivalPhase::Ready;
    Sensors->Reset(WheelCell->Assembly,WheelStationPose());
    Conveyor->Reset(WheelCell->Assembly,WheelCell->TransportCarriage,WheelStationPose().GetLocation());
    // Initial velocity requires two samples; Start waits for valid measurements.
    EventLog=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorLineRuns"),FGuid::NewGuid().ToString(EGuidFormats::Digits)+TEXT(".csv"));
    IFileManager::Get().MakeDirectory(*FPaths::GetPath(EventLog),true);
    FFileHelper::SaveStringToFile(TEXT("time_s,event,reason,x_cm,y_cm,z_cm,speed_cm_s,position_age_s,sensors_healthy,arrival,occupied,phase,left_robot_sensor_state\n"),*EventLog);
    Status=TEXT("센서 갱신 대기 · 측정값 확인 후 시작");
    Record(TEXT("RESET"),TEXT("reset to upstream"));
    return true;
}
bool ASensorAssemblyLine::SelectDemo(EArrivalDemo Selection)
{
    if (ArrivalPhase==EArrivalPhase::Moving || ArrivalPhase==EArrivalPhase::Docking || (ArrivalPhase==EArrivalPhase::Released && Stage!=EAssemblyLineStage::Complete && Stage!=EAssemblyLineStage::Fault)) return false;
    Demo=Selection; return ResetLine();
}
void ASensorAssemblyLine::AfterProcessEntry()
{
    Conveyor->Reset(WheelCell->Assembly,WheelCell->TransportCarriage,WheelCell->Assembly->GetActorLocation());
    Conveyor->CommandRun(false);ArrivalPhase=EArrivalPhase::Released;
    Remainder=0;bLoggedComplete=false;
    Sensors->Reset(WheelCell->Assembly,WheelCell->Assembly->GetActorTransform());
    Record(TEXT("PROCESS_ENTRY"),ProcessRoute[ActiveProcessIndex].Id.ToString()+TEXT(" / ")+SkippedProcessSummary().Replace(TEXT("\n"),TEXT("; ")));
}
bool ASensorAssemblyLine::StartLine()
{
    if (ArrivalPhase!=EArrivalPhase::Ready || !bReady) return false;
    if (!Sensors->Healthy(SensorTime)) { Status=TEXT("시작 대기: 센서 무효 또는 갱신 지연"); return false; }
    if (Sensors->Occupancy.Value.X>.5) { Status=TEXT("시작 차단: 작업 구역 점유"); Record(TEXT("START_DENIED"),TEXT("zone occupied")); return false; }
    if (Sensors->Speed.Value.Size()>StopSpeedCmS) { Status=TEXT("시작 대기: 차체가 움직이고 있음"); return false; }
    ArrivalPhase=EArrivalPhase::Moving;
    Conveyor->CommandRun(true);
    Status=TEXT("반입 중 · 도착 센서 대기");
    Record(TEXT("RUN_COMMAND"),TEXT("zone clear and sensors fresh"));
    return true;
}
void ASensorAssemblyLine::StopLine()
{
    if (ArrivalPhase==EArrivalPhase::Released) { Super::StopLine(); Record(TEXT("STOP_COMMAND"),TEXT("operator during assembly")); return; }
    if (ArrivalPhase!=EArrivalPhase::Moving && ArrivalPhase!=EArrivalPhase::Docking) return;
    Conveyor->CommandRun(false);
    ArrivalPhase=EArrivalPhase::Stopped; bReady=false;
    Status=TEXT("운전자 정지 명령 · 감속 후 정지, R 초기화 필요");
    Record(TEXT("STOP_COMMAND"),TEXT("operator"));
}
void ASensorAssemblyLine::SensorFault(const FString& Reason)
{
    Conveyor->CommandRun(false);
    ArrivalPhase=EArrivalPhase::Fault;
    Fail(Reason);
    Record(TEXT("FAULT_STOP_COMMAND"),Reason);
}
void ASensorAssemblyLine::FixedStep(double Dt)
{
    SensorTime+=Dt;
	BeforeSensorStep(Dt);
    // Injection only changes the plant or sensor publishing. Decision code below
    // never reads the demo selection or injection flag.
    if (ArrivalPhase==EArrivalPhase::Moving && !bInjected && RunTime>=2)
    {
        bInjected=true;
        switch(Demo)
        {
        case EArrivalDemo::Jam: Conveyor->bJammed=true; Record(TEXT("INJECT"),TEXT("drive jam")); break;
        case EArrivalDemo::MisDock: Conveyor->Target+=FVector(0,1,0); Record(TEXT("INJECT"),TEXT("drive target lateral offset 1 cm")); break;
        case EArrivalDemo::PositionDropout: Sensors->bPublishPosition=false; Record(TEXT("INJECT"),TEXT("position packets dropped")); break;
        default: break;
        }
    }
    if (ArrivalPhase!=EArrivalPhase::Released)
    {
        Conveyor->Step(Dt);
        UpdateLiftSupports();
        if (WheelCell && WheelCell->Assembly){WheelCell->Assembly->GetLeftDoor()->SetWorldTransform(DoorSupplyWorld);if(SecondDoorCell)WheelCell->Assembly->GetRightDoor()->SetWorldTransform(SecondDoorSupplyWorld);}
    }
    const double PreviousSample=Sensors->Arrival.MeasuredAt;
    Sensors->Sample(SensorTime);
    if (Sensors->Arrival.MeasuredAt!=PreviousSample && ArrivalPhase!=EArrivalPhase::Released) Record(TEXT("SAMPLE"),TEXT("sensor update"));
    if (ArrivalPhase==EArrivalPhase::Stopped || ArrivalPhase==EArrivalPhase::Fault)
    {
        if(DoorCell)DoorCell->AdvanceRetiredParts(Dt);if(SecondDoorCell)SecondDoorCell->AdvanceRetiredParts(Dt);
        if(WheelCell)WheelCell->AdvanceSimulation(Dt);
        if(DoorCell)DoorCell->AdvanceSimulation(Dt);if(SecondDoorCell)SecondDoorCell->AdvanceSimulation(Dt);
        if (!bStopRecorded && Sensors->Speed.Fresh(SensorTime,Sensors->MaxAge) && Sensors->Speed.Value.Size()<=StopSpeedCmS)
        { bStopRecorded=true; Record(TEXT("STOP_CONFIRMED"),TEXT("measured speed settled")); }
        return;
    }
    if (ArrivalPhase==EArrivalPhase::Ready) { Status=Sensors->Healthy(SensorTime)?TEXT("준비 · 센서 정상, 시작 가능"):TEXT("센서 갱신 대기"); return; }
    if (ArrivalPhase==EArrivalPhase::Released)
    {
        Super::AdvanceLine(Dt);
		if (WheelCell && Stage==EAssemblyLineStage::Wheels)
		{
			const FString State=WheelCell->GetLaneStage(true);
			if (State!=LastLeftRobotState) { LastLeftRobotState=State; Record(TEXT("ROBOT_DECISION"),State); }
		}
        if ((Stage==EAssemblyLineStage::Complete || Stage==EAssemblyLineStage::Fault) && !bLoggedComplete)
        { bLoggedComplete=true; Record(TEXT("ASSEMBLY_RESULT"),Status); }
        return;
    }
    RunTime+=Dt;
    if (!Sensors->Healthy(SensorTime)) { SensorFault(TEXT("센서 신호 무효 또는 0.25초 이상 갱신 끊김")); return; }
    const bool Arrived=Sensors->Arrival.Value.X>.5;
    const double Speed=Sensors->Speed.Value.Size();
    if (ArrivalPhase==EArrivalPhase::Moving)
    {
        if (bDemoDockOvershoot && Arrived && !bOvershootOutbound)
        {
            OvershootDirectionWorld=Conveyor->Velocity.GetSafeNormal();
            OvershootTarget=Conveyor->Target+OvershootDirectionWorld*35.0;
            Conveyor->Target=OvershootTarget;
            bOvershootOutbound=true;
            Status=TEXT("도착 감지 · 정지점 초과 재현 중");
            Record(TEXT("OVERSHOOT_INJECT"),TEXT("conveyor target 35 cm beyond station"));
        }
        else if (bOvershootOutbound && !bOvershootReturning)
        {
            MaxDockOvershootCm=FMath::Max(MaxDockOvershootCm,
                FMath::Max(0.0,FVector::DotProduct(WheelCell->Assembly->GetActorLocation()-WheelStationPose().GetLocation(),OvershootDirectionWorld)));
            Status=FString::Printf(TEXT("도킹 초과 %.1fcm · 후진 준비"),MaxDockOvershootCm);
            if(FVector::Distance(WheelCell->Assembly->GetActorLocation(),OvershootTarget)<0.5 && Speed<=StopSpeedCmS)
            {Conveyor->Target=WheelStationPose().GetLocation();bOvershootReturning=true;Record(TEXT("REVERSE_COMMAND"),TEXT("return to dock"));}
        }
        else if(bOvershootReturning)
        {
            Status=FString::Printf(TEXT("후진 재도킹 · 현재 오차 %.1fcm / 최대 초과 %.1fcm"),Sensors->Position.Value.Size(),MaxDockOvershootCm);
            if(Sensors->Position.Value.Size()<=DockToleranceCm && Speed<=StopSpeedCmS)
            {Conveyor->CommandRun(false);ArrivalPhase=EArrivalPhase::Docking;bDockOvershootRecovered=true;Record(TEXT("OVERSHOOT_RECOVERED"),TEXT("position and speed accepted"));}
        }
        else if (Arrived)
        {
            Conveyor->CommandRun(false); ArrivalPhase=EArrivalPhase::Docking;
            Status=TEXT("도착 감지 · 정지 명령, 위치와 속도 확인 중");
            Record(TEXT("ARRIVAL_STOP_COMMAND"),TEXT("arrival switch detected"));
        }
        else
        {
            NoProgressTime=Speed<=StopSpeedCmS ? NoProgressTime+Dt : 0;
            if (RunTime>1 && NoProgressTime>1.5) { SensorFault(TEXT("이송 정체: 이동 명령 중 측정 속도가 1.5초간 정지")); return; }
            if (RunTime>ArrivalTimeoutSeconds+(bDemoDockOvershoot?10.0:0.0)) { SensorFault(TEXT("도착 제한시간 초과")); return; }
        }
    }
    else if (ArrivalPhase==EArrivalPhase::Docking)
    {
        // The arrival switch is a momentary trigger. The position and speed
        // sensors confirm docking after the conveyor finishes braking.
        const bool Aligned=Sensors->Position.Value.Size()<=DockToleranceCm && Speed<=StopSpeedCmS;
        StableTime=Aligned ? StableTime+Dt : 0;
        Status=FString::Printf(TEXT("도킹 확인 · 위치 %.1f mm / 속도 %.1f mm/s · 안정 %.2f/%.2f초"),Sensors->Position.Value.Size()*10,Speed*10,StableTime,StableSeconds);
        if (StableTime+1.e-9>=StableSeconds)
        {
            Record(TEXT("DOCK_ACCEPTED"),TEXT("arrival position speed stable"));
            if (!Super::StartLine()) { SensorFault(Status); return; }
            ArrivalPhase=EArrivalPhase::Released;
            Record(TEXT("WHEEL_START_COMMAND"),TEXT("sensor gate released"));
			switch(Demo)
			{
			case EArrivalDemo::WheelMissing: WheelCell->InjectLeftWheelMissing(); Record(TEXT("INJECT"),TEXT("left wheel removed from rack")); break;
			case EArrivalDemo::WheelDisplaced: WheelCell->InjectLeftWheelDisplacement(FVector(0,-4,0)); Record(TEXT("INJECT"),TEXT("left wheel shifted 4 cm")); break;
			case EArrivalDemo::GripFailure: WheelCell->LeftSensors->bGripActuatorFault=true; Record(TEXT("INJECT"),TEXT("left gripper cannot latch")); break;
			case EArrivalDemo::WheelPoseDropout: WheelCell->LeftSensors->bPublishPickupPose=false; Record(TEXT("INJECT"),TEXT("left wheel pose packets dropped")); break;
			default: break;
			}
        }
        else if (RunTime>ArrivalTimeoutSeconds) SensorFault(TEXT("도킹 불합격: 위치 또는 정지 조건 미충족"));
    }
}
bool ASensorAssemblyLine::AdvanceLine(double Seconds)
{
    if (!FMath::IsFinite(Seconds) || Seconds<0 || Seconds>1) { StopLine(); return false; }
    Remainder+=Seconds;
    while (Remainder+1.e-9>=1./120.) { Remainder-=1./120.; FixedStep(1./120.); }
    return ArrivalPhase!=EArrivalPhase::Fault && Stage!=EAssemblyLineStage::Fault;
}
void ASensorAssemblyLine::Tick(float Seconds)
{
    Super::Tick(Seconds);
    DrawSensorVisualization();
}
void ASensorAssemblyLine::SetSensorVisualization(bool Enabled)
{
    bShowSensorVisualization=Enabled;
    if(WheelCell)WheelCell->bShowSensorVisualization=bShowSensorVisualization;
    for(auto* Cell:{DoorCell.Get(),SecondDoorCell.Get()})if(Cell)
    {Cell->bShowSensorVisualization=bShowSensorVisualization;for(auto P:Cell->PartPlants)if(IsValid(P))P->bShowContacts=bShowSensorVisualization;}
}
void ASensorAssemblyLine::DrawSensorVisualization() const
{
    bool Visible=bShowSensorVisualization;
    if(GetWorld())for(TActorIterator<AFactoryRuntime> It(GetWorld());It;++It)
        if(It->TestAssemblyLine==this&&It->bExperimentPanelOpen){Visible=false;break;}
    if(WheelCell)WheelCell->bShowSensorVisualization=Visible;
    for(auto* Cell:{DoorCell.Get(),SecondDoorCell.Get()})if(Cell)
    {Cell->bShowSensorVisualization=Visible;for(auto P:Cell->PartPlants)if(IsValid(P))P->bShowContacts=Visible;}

    if (!Visible || !Sensors || !GetWorld() || (GetWorld()->WorldType!=EWorldType::PIE && GetWorld()->WorldType!=EWorldType::Game)) return;
	if(DoorCell&&DoorCell->MeasuredDoorWidthCm>0)
	{
		const FColor Color=DoorCell->bDoorSizePassed?FColor::Green:FColor::Red;
		DrawDebugLine(GetWorld(),DoorCell->DoorSizeLeftHitWorld,DoorCell->DoorSizeRightHitWorld,Color,false,.08f,0,4.f);
		AssemblyDebugVisualization::SensorSphere(GetWorld(),DoorCell->DoorSizeLeftHitWorld,6,10,Color);
		AssemblyDebugVisualization::SensorSphere(GetWorld(),DoorCell->DoorSizeRightHitWorld,6,10,Color);
		DrawDebugString(GetWorld(),(DoorCell->DoorSizeLeftHitWorld+DoorCell->DoorSizeRightHitWorld)*.5+FVector(0,0,65),
			FString::Printf(TEXT("DOOR SIZE: %.1fcm / %.1f +/- 1.0cm: %s"),DoorCell->MeasuredDoorWidthCm,DoorCell->NominalDoorWidthCm,
				DoorCell->bDoorSizePassed?TEXT("PASS"):TEXT("REJECT")),nullptr,Color,.08f,false,1.f);
	}
	if (WheelCell && WheelCell->FrontLeftWheelMeasuredDiameterCm>0)
	{
		const FColor SizeColor=WheelCell->bFrontLeftWheelSizePassed?FColor::Green:FColor::Red;
		DrawDebugLine(GetWorld(),WheelCell->WheelSizeNearHitWorld,WheelCell->WheelSizeFarHitWorld,SizeColor,false,.08f,0,4.f);
		AssemblyDebugVisualization::SensorSphere(GetWorld(),WheelCell->WheelSizeNearHitWorld,6,10,SizeColor);
		AssemblyDebugVisualization::SensorSphere(GetWorld(),WheelCell->WheelSizeFarHitWorld,6,10,SizeColor);
		DrawDebugString(GetWorld(),(WheelCell->WheelSizeNearHitWorld+WheelCell->WheelSizeFarHitWorld)*.5+FVector(0,0,65),
			FString::Printf(TEXT("WHEEL SIZE: %.1fcm / 66.0 +/- 1.0cm: %s"),WheelCell->FrontLeftWheelMeasuredDiameterCm,
				WheelCell->bFrontLeftWheelSizePassed?TEXT("PASS"):TEXT("REJECT")),nullptr,SizeColor,.08f,false,1.f);
		const FVector SizeCenter=WheelCell->GetWheelWorld(0).GetLocation();
		AssemblyDebugVisualization::SensorSphere(GetWorld(),SizeCenter,33,24,FColor::Green);
		AssemblyDebugVisualization::SensorSphere(GetWorld(),SizeCenter,33*WheelCell->FrontLeftWheelSizeScale,24,SizeColor);
	}
	if (WheelCell && (WheelCell->bFrontLeftWheelRejecting || WheelCell->bFrontLeftWheelRejected))
	{
		const FVector Current=WheelCell->GetWheelWorld(0).GetLocation();
		DrawDebugLine(GetWorld(),WheelCell->WheelRejectStartWorld,WheelCell->WheelRejectTargetWorld,FColor::Red,false,.08f,0,3.f);
		AssemblyDebugVisualization::SensorSphere(GetWorld(),WheelCell->WheelRejectTargetWorld,20,12,FColor::Red);
		AssemblyDebugVisualization::SensorSphere(GetWorld(),Current,14,12,FColor::Red);
		DrawDebugString(GetWorld(),WheelCell->WheelRejectTargetWorld+FVector(0,0,85),
			WheelCell->bFrontLeftWheelRejected?TEXT("REJECTED WHEEL: LOCAL HOLD POINT"):TEXT("REJECTED WHEEL: MOVING TO HOLD POINT"),
			nullptr,FColor::Red,.08f,false,1.f);
	}
	if (WheelCell && WheelCell->LeftPickupReplans>0)
	{
		const FVector Before=WheelCell->PreviousPickupWorld;
		const FVector After=WheelCell->ReplannedPickupWorld;
		AssemblyDebugVisualization::SensorSphere(GetWorld(),Before,13,12,FColor(150,150,150));
		AssemblyDebugVisualization::SensorSphere(GetWorld(),After,13,12,FColor::Yellow);
		DrawDebugLine(GetWorld(),Before,After,FColor::Yellow,false,.08f,0,2.f);
		DrawDebugString(GetWorld(),After+FVector(0,0,50),
			FString::Printf(TEXT("PICKUP REPLAN: %.1fcm | #%d"),FVector::Distance(Before,After),WheelCell->LeftPickupReplans),
			nullptr,FColor::Yellow,.08f,false,1.f);
	}
    if(WheelCell&&WheelCell->bUseContactPhysics)for(int I=0;I<4;++I)
    {
        const auto* Grip=WheelCell->LaneForWheel(I);if(!Grip||!Grip->ContactGrip.bInitialized)continue;
        const FVector At=WheelCell->GetWheelWorld(I).GetLocation();
        const int Contacts=WheelCell->PhysicalGripContacts(I);
        const auto Color=Contacts>0?FColor::Green:FColor::Red;
        AssemblyDebugVisualization::SensorSphere(GetWorld(),At,22,16,Color);
        DrawDebugString(GetWorld(),At+FVector(0,0,80),FString::Printf(TEXT("%s | contacts %d | %.1fkg | %.0fN / %.0fN | slip %.1fmm"),
            *WheelCell->PartPhysics[I].PartId,Contacts,WheelCell->PartPhysics[I].Mass,Grip->AppliedForceN,Grip->CapacityN,Grip->SlipMm),nullptr,Color,.08f);
    }
	if (WheelCell && WheelCell->bLaserScanFrontLeftHub)
	{
		const FWheelHubScanReading* Stages[]={&WheelCell->FrontLeftDockScan,&WheelCell->FrontLeftPreMountScan,&WheelCell->FrontLeftFinalWheelScan};
		const TCHAR* Labels[]={TEXT("1 ARRIVAL HUB"),TEXT("2 PRE-MOUNT HUB"),TEXT("3 POST-MOUNT WHEEL")};
		for (int32 I=0;I<3;++I)
		{
			const auto& R=*Stages[I];
			if (R.MeasuredAt<0) continue;
			const FColor Color=R.bValid?FColor::Green:FColor::Red;
			const FVector Center=R.bValid?R.MeasuredWorld.GetLocation():WheelCell->GetMountWorld(0).GetLocation();
			AssemblyDebugVisualization::SensorSphere(GetWorld(),Center,10+I*4,12,Color);
			DrawDebugString(GetWorld(),Center+FVector(0,0,35+I*25),FString::Printf(TEXT("%s: %s %d/5 RMS %.2fmm t=%.2fs"),Labels[I],R.bValid?TEXT("PASS"):TEXT("FAIL"),R.HitCount,R.ResidualMm,R.MeasuredAt),nullptr,Color,.08f,false,1.f);
		}
		const FWheelHubScanReading* Latest=Stages[2]->MeasuredAt>=0?Stages[2]:(Stages[1]->MeasuredAt>=0?Stages[1]:Stages[0]);
		if (Latest->MeasuredAt>=0)
			for (const FVector& End:Latest->RayEndsWorld)
			{
				const bool Hit=FVector::Distance(Latest->ScanOriginWorld,End)<1499;
				const FVector DrawEnd=Hit?End:Latest->ScanOriginWorld+(End-Latest->ScanOriginWorld).GetSafeNormal()*80;
				DrawDebugLine(GetWorld(),Latest->ScanOriginWorld,DrawEnd,Hit?FColor::Cyan:FColor::Red,false,.08f,0,1.5f);
			}
	}
    const FVector Station=Sensors->Station.GetLocation();
    const bool Fresh=Sensors->Healthy(SensorTime);
    const FColor Color=Fresh ? (Sensors->Arrival.Value.X>.5 ? FColor::Green : FColor::Cyan) : FColor::Red;
    DrawDebugBox(GetWorld(),Station,FVector(250,150,150),FColor::Cyan,false,.08f,0,1.5f);
    DrawDebugLine(GetWorld(),Station,Station+FVector(0,0,180),Color,false,.08f,0,2.f);
    AssemblyDebugVisualization::SensorSphere(GetWorld(),Station+FVector(0,0,180),12,12,Color);
    DrawDebugString(GetWorld(),Station+FVector(0,0,205),Fresh ? TEXT("DOCK SENSOR: LIVE") : TEXT("DOCK SENSOR: STALE"),nullptr,Color,.08f,false,1.f);
    if (bDemoDockOvershoot && bOvershootOutbound && IsValid(WheelCell) && IsValid(WheelCell->Assembly))
    {
        const FVector Stop=WheelStationPose().GetLocation();
        const FVector Actual=WheelCell->Assembly->GetActorLocation();
        const FColor ActualColor=bDockOvershootRecovered?FColor::Green:FColor::Yellow;
        AssemblyDebugVisualization::SensorSphere(GetWorld(),Stop,17,12,FColor::Green);
        AssemblyDebugVisualization::SensorSphere(GetWorld(),OvershootTarget,17,12,FColor::Red);
        DrawDebugLine(GetWorld(),Stop,OvershootTarget,FColor::Red,false,.08f,0,3.f);
        AssemblyDebugVisualization::SensorSphere(GetWorld(),Actual,12,12,ActualColor);
        DrawDebugString(GetWorld(),Stop+FVector(0,0,240),
            FString::Printf(TEXT("DOCK %.1fcm / <= %.1fcm | max overshoot %.1fcm | %s"),
                FVector::Distance(Actual,Stop),DockToleranceCm,MaxDockOvershootCm,
                bDockOvershootRecovered?TEXT("RECOVERED"):bOvershootReturning?TEXT("RETURNING"):TEXT("OVERSHOOT")),
            nullptr,ActualColor,.08f,false,1.f);
    }
    if (Sensors->Position.Fresh(SensorTime,Sensors->MaxAge))
        AssemblyDebugVisualization::SensorSphere(GetWorld(),Sensors->Station.TransformPosition(Sensors->Position.Value),9,10,FColor::Yellow);
	if (ArrivalPhase==EArrivalPhase::Released && WheelCell && WheelCell->bSensorDrivenLeftRobot
		&& WheelCell->LeftSensors && IsValid(WheelCell->LeftRobot))
	{
		const UWheelRobotSensorBank* ArmSensors=WheelCell->LeftSensors;
		const double Now=WheelCell->SimulationTimeSeconds;
		const FVector TCP=WheelCell->LeftRobot->GetTCPWorld().GetLocation();
		const bool Present=ArmSensors->Presence.Fresh(Now,ArmSensors->MaxAge) && ArmSensors->Presence.bDetected;
		const bool Gripped=ArmSensors->Gripped.Fresh(Now,ArmSensors->MaxAge) && ArmSensors->Gripped.bDetected;
		const FColor ArmColor=!Present ? FColor::Red : Gripped ? FColor::Green : FColor::Yellow;
		AssemblyDebugVisualization::SensorSphere(GetWorld(),TCP,9,10,ArmColor);
		DrawDebugString(GetWorld(),TCP+FVector(0,0,45),
			FString::Printf(TEXT("LEFT SENSOR: wheel %s | grip %s"),Present?TEXT("YES"):TEXT("NO"),Gripped?TEXT("YES"):TEXT("NO")),
			nullptr,ArmColor,.08f,false,1.f);
		if(WheelCell->LeftGripRetries>0 && WheelCell->GetLeftStage()==EWheelStage::ApproachPickup)
		{
			const FVector Retreat=WheelCell->GetLeftGripState().TargetTCP.GetLocation();
			DrawDebugLine(GetWorld(),TCP,Retreat,FColor::Cyan,false,.08f,0,2.f);
			AssemblyDebugVisualization::SensorSphere(GetWorld(),Retreat,11,12,FColor::Cyan);
			DrawDebugString(GetWorld(),Retreat+FVector(0,0,55),
				FString::Printf(TEXT("GRIP RETRY %d: RETREAT THEN REAPPROACH"),WheelCell->LeftGripRetries),
				nullptr,FColor::Cyan,.08f,false,1.f);
		}
		if (ArmSensors->PickupPose.bValid && ArmSensors->PickupPose.MeasuredAt>=0)
		{
			const FVector Measured=ArmSensors->PickupPose.Pose.GetLocation();
			const bool PoseFresh=ArmSensors->PickupPose.Fresh(Now,ArmSensors->MaxAge);
			const FColor MeasurementColor=PoseFresh?FColor::Yellow:FColor::Red;
			AssemblyDebugVisualization::SensorSphere(GetWorld(),Measured,10,10,MeasurementColor);
			DrawDebugLine(GetWorld(),TCP,Measured,MeasurementColor,false,.08f,0,1.f);
			if (!PoseFresh || WheelCell->GetLeftStage()==EWheelStage::WaitPose)
				DrawDebugString(GetWorld(),Measured+FVector(0,0,95),
					FString::Printf(TEXT("WHEEL PICKUP POSE: %s | age %.2fs / max %.2fs | sample %.2fs"),
						PoseFresh?TEXT("NEW SAMPLE"):TEXT("STALE - ARM WAITING"),
						FMath::Max(0.0,Now-ArmSensors->PickupPose.MeasuredAt),ArmSensors->MaxAge,
						ArmSensors->PickupPose.MeasuredAt),
					nullptr,PoseFresh?FColor::Green:FColor::Red,.08f,false,1.f);
		}
		const int32 WheelIndex=WheelCell->GetActiveLeftWheelIndex();
		if(WheelIndex>=0 && WheelIndex<2)
		{
			const FVector Actual=WheelCell->GetWheelWorld(WheelIndex).GetLocation();
			const FVector Target=WheelCell->GetMountWorld(WheelIndex).GetLocation();
			if(WheelCell->IsWheelVisible(WheelIndex))
				AssemblyDebugVisualization::SensorSphere(GetWorld(),Actual,6,12,FColor::White);
			AssemblyDebugVisualization::SensorSphere(GetWorld(),Target,10,12,FColor::Green);
			if(ArmSensors->PickupPose.bValid && ArmSensors->PickupPose.MeasuredAt>=0)
				DrawDebugLine(GetWorld(),ArmSensors->PickupPose.Pose.GetLocation(),Target,FColor(80,150,255),false,.08f,0,1.f);
		}
	}
}
FString ASensorAssemblyLine::GetSummary() const
{
    const TCHAR* Names[]={TEXT("정상"),TEXT("이송 멈춤"),TEXT("도킹 위치 틀어짐"),TEXT("위치 센서 끊김"),TEXT("타이어 없음"),TEXT("타이어 위치 틀어짐"),TEXT("파지 실패"),TEXT("타이어 위치 센서 끊김")};
    return FString::Printf(TEXT("센서 기반 차체 반입 · %s\n%s\n\n도착 %s | 구역 점유 %s | 측정 %s\n위치 오차 X %.1f / Y %.1f / Z %.1f mm\n속도 %.1f mm/s | 위치값 나이 %.2f초\n타이어 %d/4 | 반입 경과 %.1f초\n%s\n\n1~8 상황 선택 / Enter 시작 / Space 정지 / R 초기화"),Names[int32(Demo)],*Status,
        Sensors->Arrival.Value.X>.5?TEXT("감지"):TEXT("미감지"),Sensors->Occupancy.Value.X>.5?TEXT("있음"):TEXT("없음"),
        Sensors->Healthy(SensorTime)?TEXT("정상"):TEXT("무효·오래됨"),Sensors->Position.Value.X*10,Sensors->Position.Value.Y*10,Sensors->Position.Value.Z*10,
        Sensors->Speed.Value.Size()*10,SensorTime-Sensors->Position.MeasuredAt,WheelCell?WheelCell->MountedCount:0,RunTime,
		WheelCell ? *WheelCell->GetLeftSensorSummary() : TEXT("왼팔 센서 없음"));
}

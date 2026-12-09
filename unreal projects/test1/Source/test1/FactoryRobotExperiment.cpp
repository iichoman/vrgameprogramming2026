#include "FactoryRuntime.h"
#include "FactoryCabinArm.h"
#include "FactoryChaosSimulation.h"
#include "FactoryAssemblyEquipment.h"
#include "FactoryPhysicsBody.h"
#include "Components/BoxComponent.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"

bool AFactoryRuntime::SetExperimentRobotValue(const FString& Id,double FFactoryRobotSettings::*Member,double Value,double Min,double Max)
{
    auto* Item=Layout.Find(Id);
    if(!CanEdit()||!Item||Item->Kind!=EFactoryItemKind::ArticulatedRobot||!FMath::IsFinite(Value)||Value<Min||Value>Max)return false;
    if(FMath::IsNearlyEqual(Item->Robot.*Member,Value,1.e-6))return true;
    BeginEdit();Item->Robot.*Member=Value;FinishDiscreteEdit();
    Status=Item->NameKo+TEXT(" 설정 변경 · 다음 실행에 적용 / 배치 저장 필요");return true;
}

void AFactoryRuntime::PinRobotBaseline()
{
    if(!CanEdit())return;
    RobotExperimentBaseline.Reset();
    for(const auto& Item:Layout.Items)if(Item.Kind==EFactoryItemKind::ArticulatedRobot)RobotExperimentBaseline.Add(Item.Id,Item.Robot);
    Status=TEXT("현재 로봇별 설정을 비교 기준으로 지정했습니다.");
}

bool AFactoryRuntime::RestoreRobotBaseline(const FString& Id)
{
    auto* Item=Layout.Find(Id);const auto* Base=RobotExperimentBaseline.Find(Id);
    if(!CanEdit()||!Item||!Base)return false;
    BeginEdit();
    // Restore only operator parameters, never task assignments or cabin port ordering.
    Item->Robot.Travel=Base->Travel;Item->Robot.Approach=Base->Approach;Item->Robot.Return=Base->Return;
    Item->Robot.Friction=Base->Friction;Item->Robot.GripN=Base->GripN;Item->Robot.VacuumPa=Base->VacuumPa;
    Item->Robot.PositionMm=Base->PositionMm;Item->Robot.AngleDeg=Base->AngleDeg;
    Item->Robot.SensorsConnected=Base->SensorsConnected;
    FinishDiscreteEdit();Status=Item->NameKo+TEXT("만 기준 설정으로 복원했습니다.");return true;
}

FString AFactoryRuntime::RobotDifferenceText(const FString& Id) const
{
    const auto* Item=Layout.Find(Id);const auto* Base=RobotExperimentBaseline.Find(Id);
    if(!Item||!Base)return TEXT("비교 기준 미지정");
    FString Out;
    auto Add=[&](const TCHAR* Name,double Before,double After,const TCHAR* Unit){
        if(!FMath::IsNearlyEqual(Before,After,1.e-6))Out+=FString::Printf(TEXT("%s  %g → %g %s\n"),Name,Before,After,Unit);};
    Add(TEXT("운반"),Base->Travel*100,Item->Robot.Travel*100,TEXT("%"));
    Add(TEXT("접근"),Base->Approach*100,Item->Robot.Approach*100,TEXT("%"));
    Add(TEXT("후퇴"),Base->Return*100,Item->Robot.Return*100,TEXT("%"));
    Add(TEXT("마찰"),Base->Friction,Item->Robot.Friction,TEXT(""));
    Add(TEXT("파지력"),Base->GripN,Item->Robot.GripN,TEXT("N"));
    Add(TEXT("흡착 차압"),Base->VacuumPa,Item->Robot.VacuumPa,TEXT("Pa"));
    Add(TEXT("위치 공차"),Base->PositionMm,Item->Robot.PositionMm,TEXT("mm"));
    Add(TEXT("각도 공차"),Base->AngleDeg,Item->Robot.AngleDeg,TEXT("°"));
    if(Base->SensorsConnected!=Item->Robot.SensorsConnected)Out+=TEXT("센서 연결 상태 변경\n");
    return Out.IsEmpty()?TEXT("선택 로봇은 기준 설정과 같습니다."):Out;
}

bool FFactoryModuleStation::SpeedTelemetry(double& Limit,double& Measured) const
{
    if(!Tool.IsValid()||!Tool->Body)return false;
    Limit=CommandSpeedLimitCmS;Measured=Tool->Body->GetPhysicsLinearVelocity().Size();return true;
}

bool UFactoryChaosSimulation::RobotTelemetry(const FString& Id,double& Command,double& Observed,double& Fraction,FString& Stage,bool& Linear) const
{
    Command=Observed=0.;Fraction=1.;Stage=TEXT("실행 대기");Linear=false;
    const auto* R=Runtime();const auto* Item=R?R->Layout.Find(Id):nullptr;if(!Item)return false;
    Linear=AFactoryCabinArm::IsHandler(Item->TypeId);
    if(!IsPrepared())return false;
    if(!Linear)if(const auto* Product=ObservationProduct(Item->TypeId.Contains(TEXT("door")));Product!=this)
        return Product->RobotTelemetry(Id,Command,Observed,Fraction,Stage,Linear);
    if(Linear)
    {
        const auto* Root=LineRoot();
        const auto& Station=Item->TypeId==TEXT("glazing_robot")?Root->GlassHandler:
            Item->TypeId==TEXT("seat_robot_right")?Root->RightSeatHandler:Root->SeatHandler;
        Stage=Station.Status;Fraction=Station.ActiveSpeedFraction;
        return Station.SpeedTelemetry(Command,Observed);
    }
    const auto* E=Cast<AFactoryAssemblyEquipment>(R->Equipment.FindRef(Id).Get());const auto* Arm=E?E->GetArm():nullptr;
    if(!Arm)return false;
    Command=Arm->CommandedJointSpeedDegPerSec;Observed=Arm->MeasuredJointSpeedDegPerSec;Fraction=Arm->FactorySpeedFraction;
    for(const auto& Job:Jobs)if(Job.Task.RobotId==Id && !Job.bComplete)
    {
        const auto* Part=Parts.Find(Job.Task.PartId);
        if(!Part || !Part->bSafetyHeld || !Arm->ChaosPhysics)continue;
        TArray<double> Angles,Velocities;Arm->ChaosPhysics->ReadState(Angles,Velocities);
        Command=Observed=0.;
        for(double Speed:Velocities)Observed=FMath::Max(Observed,FMath::Abs(FMath::RadiansToDegrees(Speed)));
        Stage=Job.Task.Id+TEXT(" · 작업자 안전 정지");
        return !Velocities.IsEmpty();
    }
    Stage=TEXT("작업 대기 / 완료");
    const TCHAR* Stages[]={TEXT("공급 접근"),TEXT("파지 접근"),TEXT("들어 올리기"),TEXT("운반"),TEXT("장착 접근"),TEXT("정렬·삽입"),TEXT("유지 검사"),TEXT("공구 해제"),TEXT("후퇴"),TEXT("진동 감쇠"),TEXT("복구 후퇴"),TEXT("도어 닫힘"),TEXT("래치 유지 검사")};
    for(const auto& Job:Jobs)if(Job.Task.RobotId==Id&&!Job.bComplete)
    {Stage=Job.Task.Id+TEXT(" · ")+(Job.WheelRecoveryPhase?Job.WheelRecoveryStatus:Job.Stage>=0&&Job.Stage<UE_ARRAY_COUNT(Stages)?FString(Stages[Job.Stage]):TEXT("검사 / 복구"));break;}
    if(!bRunning)Stage=TEXT("종료 · ")+Stage;
    return true;
}

void AFactoryRuntime::SampleRobotSpeeds()
{
    if(!ChaosSimulation||!ChaosSimulation->HasActiveLine())return;
    const double Time=bAssembleRearSeatAsRow?SupplyClock:ChaosSimulation->Clock;
    for(const auto& Item:Layout.Items)if(Item.Kind==EFactoryItemKind::ArticulatedRobot)
    {
        auto& HistoryPoints=RobotSpeedHistory.FindOrAdd(Item.Id);
        if(!HistoryPoints.IsEmpty()&&Time<HistoryPoints.Last().X)HistoryPoints.Reset();
        if(!HistoryPoints.IsEmpty()&&Time-HistoryPoints.Last().X<.1)continue;
        double Command,Observed,Fraction;FString Stage;bool Linear;
        const bool Valid=ChaosSimulation->RobotTelemetry(Item.Id,Command,Observed,Fraction,Stage,Linear);
        HistoryPoints.Add(FVector(Time,Valid?Command:-1.,Valid?Observed:-1.));
        if(HistoryPoints.Num()>180)HistoryPoints.RemoveAt(0);
    }
}

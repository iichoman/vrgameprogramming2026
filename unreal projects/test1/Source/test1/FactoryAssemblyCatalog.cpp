#include "FactoryModuleStation.h"
#include "FactoryP2Line.h"
#include "FactoryRuntime.h"
#include "FactoryAssemblyEquipment.h"
#include "FactoryCabinArm.h"
#include "FactoryEquipmentRegistry.h"
#include "AutonomousAssemblyLine.h"
#include "WheelAssemblyCell.h"
#include "DoorAssemblyCell.h"
#include "RobotArm.h"
#include "CamryAssembly.h"
#include "Components/SceneComponent.h"
#include "DoorPoseComponent.h"
#include "DoorInspectionComponent.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"
#include "EngineUtils.h"
#include "UObject/UObjectIterator.h"
#include "UObject/UObjectGlobals.h"
#include "Async/Async.h"

namespace
{
const FString Types[]={TEXT("assembly_wheel_left"),TEXT("assembly_wheel_right"),TEXT("assembly_door")};
}
const FFactoryRobotCalibration* AFactoryRuntime::AssemblyCalibration(const FString& TypeId) const
{
    return RobotCalibrations.FindByPredicate([&](const auto& C){return C.TypeId==TypeId&&C.IsValid();});
}
FName AFactoryRuntime::AssemblyRuntimeTag() const
{return FName(*(TEXT("FactoryRuntime.")+AssemblyRuntimeId.ToString(EGuidFormats::Digits)+TEXT(".")+GetName()));}
bool AFactoryRuntime::IsPaletteTypeAllowed(const FString& Id) const
{
    return bUseAssemblyIntegration?(Id==TEXT("zone")||AFactoryCabinArm::IsHandler(Id)||AFactoryAssemblyEquipment::IsAssemblyType(Id)):(!AFactoryCabinArm::IsHandler(Id)&&!AFactoryAssemblyEquipment::IsAssemblyType(Id));
}
bool AFactoryRuntime::InitializeAssemblyCatalog()
{
    auto* L=TestAssemblyLine.Get();if(!L||!L->WheelCell||!L->DoorCell)return false;
    if(!AssemblyRuntimeId.IsValid())AssemblyRuntimeId=FGuid::NewGuid();
    // Register once per module lifetime; enumerate current objects after reinstancing,
    // rather than retaining pointers to the pre-patch world actors.
    static const FDelegateHandle ReloadHook=FCoreUObjectDelegates::ReloadCompleteDelegate.AddLambda([](EReloadCompleteReason){
        for(TObjectIterator<AFactoryRuntime> It;It;++It)
            if(IsValid(*It)&&!It->IsTemplate()&&!It->HasAnyFlags(RF_NewerVersionExists)&&It->GetWorld()&&It->bUseAssemblyIntegration)
            {
                It->QueueAssemblyReloadRecovery();
                if(!It->GetWorld()->IsGameWorld())
                {
                    const TWeakObjectPtr<AFactoryRuntime> Weak(*It);
                    AsyncTask(ENamedThreads::GameThread,[Weak](){if(Weak.IsValid())Weak->RecoverAssemblyAfterReload();});
                }
            }
    });
    TArray<ARobotArm*> Legacy;
    const TArray<ARobotArm*> Inputs={L->WheelCell->LeftRobot.Get(),L->WheelCell->RightRobot.Get(),L->DoorCell->Robot.Get()};
    for(int32 I=0;I<3;++I)
    {
        auto* Source=AssemblyTemplates.IsValidIndex(I)&&IsValid(AssemblyTemplates[I])?AssemblyTemplates[I].Get():Inputs[I];
        if(!AssemblyCalibration(Types[I]))
        {
            if(!IsValid(Source)||Cast<AFactoryAssemblyEquipment>(Source->GetOwner()))
            {Status=TEXT("원본 로봇 보정 데이터가 없습니다: ")+Types[I];return false;}
            FFactoryRobotCalibration C;C.Capture(Types[I],*Source);
            if(!C.IsValid()){Status=TEXT("로봇 보정 데이터가 잘못되었습니다: ")+Types[I];return false;}
            RobotCalibrations.Add(MoveTemp(C));
        }
        for(auto* A:{Source,Inputs[I]})if(IsValid(A)&&!Cast<AFactoryAssemblyEquipment>(A->GetOwner()))Legacy.AddUnique(A);
    }
    if(auto* A=L->RightDoorRobot.Get();IsValid(A)&&!Cast<AFactoryAssemblyEquipment>(A->GetOwner()))Legacy.AddUnique(A);
    if(CalibratedLeftRear.Num()!=6)CalibratedLeftRear=L->WheelCell->LeftRearApproachAnglesDegrees;
    if(CalibratedRightRear.Num()!=6)CalibratedRightRear=L->WheelCell->RightRearApproachAnglesDegrees;
    // Migrate only the old fixed-cell map. A v3 layout with deleted robots stays deleted.
    TSharedPtr<FJsonObject> Source;double Version=0;
    if(FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(InitialLayoutJson),Source)&&Source)
        Source->TryGetNumberField(TEXT("version"),Version);
    for(int32 I=0;I<3;++I)
    {
        const auto* T=AssemblyCalibration(Types[I]);if(!T)continue;
        if(Version<3)
        {
            const auto* D=Registry->Find(Types[I]);if(!D)continue;
            FFactoryLayoutItem Item;Item.Id=TEXT("default_")+Types[I];Item.TypeId=Types[I];
            Item.NameKo=D->NameKo;Item.NameEn=D->NameEn;Item.Size=D->FootprintCm;
            Item.Kind=EFactoryItemKind::ArticulatedRobot;Item.Position=FVector2D(T->BaseWorld.GetLocation());Item.Yaw=T->BaseWorld.Rotator().Yaw;
            if(!Layout.Find(Item.Id))Layout.Items.Add(Item);
            Layout.AssemblyBindings.Add(Types[I],Item.Id);
        }
    }
    FactoryTasks::MigrateLegacy(Layout);
    // Capture every required source before removing anything; unrelated robots survive.
    AssemblyTemplates.Reset();
    for(auto* A:Legacy)
    {
        if(L->WheelCell->LeftRobot==A)L->WheelCell->LeftRobot=nullptr;
        if(L->WheelCell->RightRobot==A)L->WheelCell->RightRobot=nullptr;
        if(L->DoorCell->Robot==A)L->DoorCell->Robot=nullptr;
        if(L->RightDoorRobot==A)L->RightDoorRobot=nullptr;
        A->Destroy();
    }
    EnsureRightDoor();
    if(Layout.LayoutVersion<5)
    {
        const auto* Spec=FactoryTasks::Find(TEXT("door_fr"));
        if(!Spec){Status=TEXT("오른쪽 도어 작업 정의가 로드되지 않았습니다. 프로젝트 모듈을 다시 불러오세요.");UE_LOG(LogTemp,Error,TEXT("%s"),*Status);return false;}
        // Upgrade once; a user-deleted v5 robot is never respawned by this migration.
        const auto* D=Registry->Find(TEXT("assembly_door"));const auto* T=AssemblyCalibration(TEXT("assembly_door"));
        auto* Car=L->WheelCell->Assembly.Get();
        if(D&&T&&Car)
        {
            const auto Left=Car->GetDoorPoseController(ECamryDoorSide::Left)->GetReferencePoseInBody();
            const auto Right=Car->GetDoorPoseController(ECamryDoorSide::Right)->GetReferencePoseInBody();
            const FQuat Q(FVector::UpVector,PI);const FTransform M(Q,Right.GetLocation()-Q.RotateVector(Left.GetLocation()));
            auto Station=L->VehicleAtWheelStation;Station.AddToTranslation(L->DoorStationOffsetCm);
            const auto Body=Car->GetBodyFrame()->GetComponentTransform().GetRelativeTransform(Car->GetActorTransform())*Station;
            const auto P=(T->BaseWorld.GetRelativeTransform(Body)*M)*Body;
            FFactoryLayoutItem I;I.Id=TEXT("default_door_second");I.TypeId=TEXT("assembly_door");I.NameKo=TEXT("도어 로봇 2");I.NameEn=TEXT("Door Robot 2");
            I.Kind=EFactoryItemKind::ArticulatedRobot;I.Position=FVector2D(P.GetLocation());I.Yaw=P.Rotator().Yaw;I.Size=D->FootprintCm;
            if(!Layout.Find(I.Id))Layout.Items.Add(I);
            auto* Task=Layout.Tasks.FindByPredicate([](const auto& V){return V.Id==TEXT("door_fr");});
            if(!Task){FFactoryTask New;New.Id=Spec->Id;New.Operation=Spec->Operation;New.ProductId=TEXT("vehicle_1");New.TargetPort=Spec->TargetPort;New.PartType=Spec->PartType;New.SourcePort=Spec->SourcePort;Layout.Tasks.Add(New);Task=&Layout.Tasks.Last();}
            Task->RobotId=I.Id;Task->PartId=TEXT("part_door_fr");
        }
        for(auto& Tsk:Layout.Tasks)if(Tsk.PartId.IsEmpty())Tsk.PartId=TEXT("part_")+Tsk.Id;
        Layout.LayoutVersion=5;
    }
    if(Layout.LayoutVersion<6)
    {
        for(const FString Id:{TEXT("door_rl"),TEXT("door_rr")})
        {
            const auto* Spec=FactoryTasks::Find(Id);
            const FString Front=Id==TEXT("door_rl")?TEXT("door_fl"):TEXT("door_fr");
            const auto* Original=Layout.Tasks.FindByPredicate([&](const auto& T){return T.Id==Front;});
            FFactoryTask T;T.Id=Id;T.Operation=Spec->Operation;T.ProductId=TEXT("vehicle_1");
            T.TargetPort=Spec->TargetPort;T.PartType=Spec->PartType;T.SourcePort=Spec->SourcePort;
            T.PartId=TEXT("part_")+Id;T.RobotId=Original?Original->RobotId:FString();
            if(auto* Existing=Layout.Tasks.FindByPredicate([&](const auto& V){return V.Id==Id;}))*Existing=T;
            else Layout.Tasks.Add(T);
        }
        Layout.LayoutVersion=6;
    }
    if(!Layout.bCabinCellsInitialized)
    {
        for(bool Glass:{false,true})
        {
            const FString Type=Glass?TEXT("glazing_robot"):TEXT("seat_robot");
            const auto* D=Registry->Find(Type);
            if(!D)return false;
            auto Frame=L->WheelStationPose();
            Frame.AddToTranslation(L->DoorStationOffsetCm*(Glass?.73:.50));
            FFactoryLayoutItem Item;
            Item.Id=TEXT("default_")+Type;Item.TypeId=Type;
            Item.NameKo=D->NameKo;Item.NameEn=D->NameEn;Item.Kind=EFactoryItemKind::ArticulatedRobot;
            Item.Size=D->FootprintCm;
            Item.Position=FVector2D(Frame.TransformPosition(FVector(Glass?-80.:-260.,0,0)));
            Item.Yaw=Frame.Rotator().Yaw;
            if(!Layout.Find(Item.Id))Layout.Items.Add(Item);
        }
        Layout.bCabinCellsInitialized=true;
    }
    if(bAssembleRearSeatAsRow)
    {
        auto* SharedSeat=Layout.Items.FindByPredicate([](const auto& I){return I.TypeId==TEXT("seat_robot");});
        if(SharedSeat)
        {
            if(!Registry->Find(TEXT("seat_robot_left")) || !Registry->Find(TEXT("seat_robot_right")))
            {Status=TEXT("좌우 좌석 로봇 설비 정의 누락");return false;}
            FFactoryLayoutItem Right=*SharedSeat;
            const FVector2D Offset(SharedSeat->Transform().GetUnitAxis(EAxis::Y)*AFactoryCabinArm::SideOffsetCm);
            Right.Id=TEXT("default_seat_robot_right");
            Right.TypeId=TEXT("seat_robot_right");SharedSeat->TypeId=TEXT("seat_robot_left");
            SharedSeat->Position-=Offset;Right.Position+=Offset;
            for(auto* Item:{SharedSeat,&Right})
            {
                const auto* Type=Registry->Find(Item->TypeId);
                Item->NameKo=Type->NameKo;Item->NameEn=Type->NameEn;Item->Size=Type->FootprintCm;
                if(Item->Robot.CabinPorts.IsSet())
                {
                    const auto Allowed=CabinPortsFor(Item->TypeId);
                    Item->Robot.CabinPorts.GetValue().RemoveAll([&](const FString& Id){return !Allowed.Contains(Id);});
                }
            }
            Layout.Items.Add(MoveTemp(Right));
        }
    }
    if(bAssembleRearSeatAsRow && !bDoorOnlyPreview && FactoryP2Line::IsMap(GetWorld()))
    {
        if(!GetWorld()->IsGameWorld())L->Modify();
        FactoryP2Line::AlignEquipment(Layout,L->DoorStationOffsetCm);
    }
    return true;
}
AFactoryCabinArm* AFactoryRuntime::CabinArmFor(const FString& Id) const
{
    if(FFactoryModuleStation::UsesGlassArm(Id))return GlassArm.Get();
    return bAssembleRearSeatAsRow && Id==TEXT("module:Seat_Front_R")?RightSeatArm.Get():SeatArm.Get();
}
TArray<FString> AFactoryRuntime::CabinPortsFor(const FString& Type) const
{
    if(Type==TEXT("seat_robot_left"))return {TEXT("module:Seat_Front_L"),TEXT("module:Seat_Folding_Bench")};
    if(Type==TEXT("seat_robot_right"))return {TEXT("module:Seat_Front_R")};
    return FFactoryModuleStation::DefaultPorts(Type==TEXT("glazing_robot"),bAssembleRearSeatAsRow);
}
void AFactoryRuntime::BindAssemblyRobots()
{
    auto* L=TestAssemblyLine.Get();if(!L||!L->WheelCell||!L->DoorCell)return;
    EnsureRightDoor();ConfigurePartPlacement();
    auto Find=[&](const FString& Id)->ARobotArm*
    {
        const auto* Task=Layout.Tasks.FindByPredicate([&](const auto& T){return T.Id==Id;});
        auto* A=Task?Cast<AFactoryAssemblyEquipment>(Equipment.FindRef(Task->RobotId).Get()):nullptr;
        return A?A->GetArm():nullptr;
    };
    auto* W=L->WheelCell.Get();
    W->TaskRobots={Find(TEXT("wheel_fl")),Find(TEXT("wheel_rl")),Find(TEXT("wheel_fr")),Find(TEXT("wheel_rr"))};
    W->LeftRobot=W->TaskRobots[0];W->RightRobot=W->TaskRobots[2];L->DoorCell->Robot=Find(TEXT("door_fl"));
    W->TaskPartIndices.Reset();W->TaskReferences.Reset();
    for(const TCHAR* Id:{TEXT("wheel_fl"),TEXT("wheel_rl"),TEXT("wheel_fr"),TEXT("wheel_rr")})
    {const auto* Task=Layout.Tasks.FindByPredicate([&](const auto& V){return V.Id==Id;});
        const auto* Spec=FactoryTasks::Find(Id);
        const auto* P=Task&&!Task->PartId.IsEmpty()?FactoryTasks::Find(Task->PartId.Mid(5)):Spec;
        W->TaskPartIndices.Add(P?P->WheelIndex:W->TaskPartIndices.Num());
        FWheelTaskReference Ref;
        Ref.TaskId=Task?Task->Id:Id;
        Ref.PartId=Task&&!Task->PartId.IsEmpty()?Task->PartId:TEXT("part_")+Ref.TaskId;
        Ref.TargetPort=Task?Task->TargetPort:(Spec?Spec->TargetPort:TEXT(""));
        Ref.SourcePort=Task?Task->SourcePort:(Spec?Spec->SourcePort:TEXT(""));
        W->TaskReferences.Add(MoveTemp(Ref));}
    if(RightDoorCell)RightDoorCell->Robot=Find(TEXT("door_fr"));
    L->DoorTaskRobots={Find(TEXT("door_fl")),Find(TEXT("door_rl")),Find(TEXT("door_fr")),Find(TEXT("door_rr"))};
    L->RightDoorRobot=Find(TEXT("door_fr"));
    L->DoorRequests.Reset();
    for(const auto& T:Layout.Tasks)if(T.PartType==TEXT("door"))
    {
        FAssemblyOperationRequest Request;Request.ProductId=T.ProductId;Request.PartId=T.PartId.IsEmpty()?TEXT("part_")+T.Id:T.PartId;
        Request.EquipmentId=T.RobotId;Request.TaskId=T.Id;Request.SourcePort=T.SourcePort;Request.TargetPort=T.TargetPort;
        L->DoorRequests.Add(T.Id,Request);
    }
    W->PrepareTaskLanes();
    for(int32 Lane=0;Lane<4;++Lane)
    {
        const int32 Index=Lane,Side=Index/2;
        const auto* Arm=W->TaskRobots[Index].Get();const auto* T=AssemblyCalibration(Types[Side]);
        const auto& Original=Side==0?CalibratedLeftRear:CalibratedRightRear;
        auto& Angles=W->RearTransit[Lane];Angles=Original;
        if(Arm&&T&&!Arm->GetActorTransform().Equals(T->BaseWorld,.001))
        {
            TArray<double> Radians;for(double D:Original)Radians.Add(FMath::DegreesToRadians(D));FTransform Local;
            Angles.Reset();
            if(FRobotKinematics::ForwardKinematics(T->Definitions(),Radians,T->ToolInLastJointCm,Local))
            {
                const auto Goal=(Local*T->BaseWorld).GetRelativeTransform(Arm->GetActorTransform());
                auto Solution=FRobotKinematics::SolveInverseKinematics(Arm->GetDefinitions(),Arm->ToolInLastJointCm,Goal,Radians);
                if(!Solution.IsSuccess())
                {
                    TArray<double> Home;for(double Q:Arm->InitialAnglesDegrees)Home.Add(FMath::DegreesToRadians(Q));
                    FRobotIKSettings Settings;Settings.MaxRestarts=12;
                    Solution=FRobotKinematics::SolveInverseKinematics(Arm->GetDefinitions(),Arm->ToolInLastJointCm,Goal,Home,Settings);
                }
                if(Solution.IsSuccess())for(double R:Solution.JointRadians)Angles.Add(FMath::RadiansToDegrees(R));
            }
        }
    }
    W->LeftRearApproachAnglesDegrees=W->RearTransit[1];W->RightRearApproachAnglesDegrees=W->RearTransit[3];
}

bool AFactoryRuntime::ValidateAssemblyBindings(FString& Error) const
{
    if(!IsValid(SeatArm)||!IsValid(GlassArm)||(bAssembleRearSeatAsRow&&!IsValid(RightSeatArm)))
    {Error=TEXT("시트 로봇과 유리 흡착 로봇을 각각 한 대 배치하세요.");return false;}
    for(const auto* Arm:{SeatArm.Get(),RightSeatArm.Get(),GlassArm.Get()})
    {
        if(!Arm)continue;
        const auto& Item=Arm->GetDefinition();
        if(!Layout.Contains(Item)){Error=Item.NameKo+TEXT(" 작업 설비가 공장 경계 밖에 있습니다.");return false;}
        if(Layout.Items.FilterByPredicate([&](const auto& I){return I.TypeId==Item.TypeId;}).Num()!=1)
        {Error=Item.NameKo+TEXT(" 전용 셀에는 담당 설비 한 대가 필요합니다.");return false;}
    }
    if(!FactoryTasks::Validate(Layout,Error,true))return false;
    for(const auto& Task:Layout.Tasks)
    {
        const auto* I=Layout.Find(Task.RobotId);
        const auto* A=I?Cast<AFactoryAssemblyEquipment>(Equipment.FindRef(I->Id).Get()):nullptr;
        if(!I||!IsValid(A)||!IsValid(A->GetArm())){Error=TEXT("작업 로봇 인스턴스가 없습니다.");return false;}
        if(!Layout.Contains(*I)){Error=I->NameKo+TEXT("이 공장 경계 밖에 있습니다.");return false;}
    }
    const auto* LeftFront=Layout.Tasks.FindByPredicate([](const auto& T){return T.Id==TEXT("door_fl");});
    const auto* RightFront=Layout.Tasks.FindByPredicate([](const auto& T){return T.Id==TEXT("door_fr");});
    if(LeftFront && RightFront && LeftFront->RobotId==RightFront->RobotId)
    {Error=TEXT("현재 두 도어는 병렬 작업이므로 서로 다른 로봇에 할당하세요.");return false;}
    const auto* LeftRear=Layout.Tasks.FindByPredicate([](const auto& T){return T.Id==TEXT("door_rl");});
    const auto* RightRear=Layout.Tasks.FindByPredicate([](const auto& T){return T.Id==TEXT("door_rr");});
    if(LeftRear && RightRear && LeftRear->RobotId==RightRear->RobotId)
    {Error=TEXT("좌우 뒷문은 병렬 작업이므로 서로 다른 로봇에 할당하세요.");return false;}
    return true;
}

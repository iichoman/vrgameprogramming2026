#include "FactoryChaosSimulation.h"
#include "FactoryRuntime.h"
#include "FactoryInspection.h"
#include "FactoryPhysicsBody.h"
#include "FactoryPhysicsConstraint.h"
#include "FactoryCabinArm.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"
#include "Components/BoxComponent.h"
#include "PhysicsEngine/BodySetup.h"
#include "Kismet/GameplayStatics.h"
#include "Engine/World.h"
#include "Misc/SecureHash.h"

void UFactoryChaosSimulation::BeginProgram(FFactoryChaosPart& P,const FString& Port,const FTransform& Base,const FTransform& Target,const FTransform& Tool,const ARobotArm* JointArm)
{
    auto* R=Runtime();
    if(const auto* Item=R->Layout.Find(P.SensorRobotId))P.Settings=Item->Robot;
    if(P.Type==TEXT("wheel"))
    {
        // A serviced physical gripper is shared by later work on the same line.
        const auto Serviced=[&](const UFactoryChaosSimulation* Product)
        {return Product->Jobs.ContainsByPredicate([&](const FFactoryChaosJob& J)
            {return J.WheelReplacementCount>0 && J.Task.RobotId==P.SensorRobotId;});};
        const auto* Root=LineRoot();
        if(Serviced(Root) || Root->Following.ContainsByPredicate([&](const auto& Other){return Serviced(Other.Get());}))
        {
            const FFactoryRobotSettings Nominal;
            P.Settings.GripN=Nominal.GripN;P.Settings.Friction=Nominal.Friction;
        }
    }
    auto& Program=P.Candidate;
    P.Verified.Reset();
    Program=FFactoryCycleProgram();Program.Robot=P.SensorRobotId;Program.Part=P.Id;Program.Port=Port;
    Program.Automatic=P.AutomaticPath.Get(R->IsAutoPathPlanningEnabled());
    Program.Base=Base;Program.Pickup=P.SupplyDatum;Program.Mount=Target;Program.Tool=Tool;
    Program.MassKg=P.Rigid->MassKg;Program.Settings=P.Settings;
    const auto* Shape=P.Rigid->Body->GetBodySetup();
    Program.Shape=Shape?Shape->BodySetupGuid.ToString():FString();
    const auto* ChassisShape=Vehicle.IsValid()?Vehicle->Body->GetBodySetup():nullptr;
    if(!Shape || !ChassisShape || !Shape->BodySetupGuid.IsValid() || !ChassisShape->BodySetupGuid.IsValid())return;
    FString Hardware=UGameplayStatics::GetCurrentLevelName(R,true)+TEXT("|")+ChassisShape->BodySetupGuid.ToString();
    Hardware+=FString::Printf(TEXT("|%d|%.9g|%.9g|%.9g|%.9g|%.9g"),int(R->bAssembleRearSeatAsRow),
        GetWorld()->GetGravityZ(),MechanicalGripCapacityN,VacuumPressurePa,VacuumLeakPerSecond,MaxSampleAge);
    if(ContactFriction!=.65 || ContactRestitution!=.05)
        Hardware+=FString::Printf(TEXT("|material=%.9g,%.9g"),ContactFriction,ContactRestitution);
    if(JointArm)
    {
        FFactoryRobotCalibration ArmCalibration;ArmCalibration.Capture(Program.Robot,*JointArm);
        ArmCalibration.BaseWorld=FTransform::Identity; // Base is checked separately with the measured pose.
        FString Text;
        FFactoryRobotCalibration::StaticStruct()->ExportText(Text,&ArmCalibration,nullptr,nullptr,PPF_None,nullptr);
        Hardware+=Text;
    }
    const FTCHARToUTF8 Bytes(*Hardware);
    Program.Hardware=FMD5::HashBytes(reinterpret_cast<const uint8*>(Bytes.Get()),Bytes.Length());
    if(!P.Settings.FastParts.Contains(P.Id) || P.bInterrupted)return;
    auto Cached=R->VerifiedCycles.FindRef(Program.Key());
    if(!Cached.IsValid() || !Program.Compatible(*Cached))
    {
        Cached=Program.LoadCompatible();
        if(Cached.IsValid())R->VerifiedCycles.Add(Program.Key(),Cached);
    }
    P.Verified=Cached;
}

void UFactoryChaosSimulation::FinishProgram(FFactoryChaosPart& P)
{
    if(!P.bHomeConfirmed || P.bInterrupted || P.SafetyStops>0 || !P.bMounted || IsValid(P.Grip) ||
        !P.IsRetainedOn(Vehicle.Get()) || P.Candidate.Part.IsEmpty() || P.Candidate.Hardware.IsEmpty())return;
    if(FFactoryModuleStation::Handles(P.Id) && !FFactoryModuleStation::UsesGlassArm(P.Id))
    {
        const FString File=P.Candidate.CacheFile()+TEXT(".route");
        if(Handler(P.Id).SaveCycleSeatRoute(P,File))P.Candidate.SeatFile=File;
    }
    Runtime()->VerifiedCycles.Add(P.Candidate.Key(),MakeShared<FFactoryCycleProgram>(P.Candidate));
    if(!P.Candidate.Save())UE_LOG(LogTemp,Warning,TEXT("FACTORY_ROUNDTRIP_CACHE_WRITE robot=%s part=%s"),*P.SensorRobotId,*P.Id);
}

bool UFactoryChaosSimulation::CanRecover() const
{
    const auto* R=Runtime();
    if(!R || (R->RunState!=EFactoryRunState::Fault && R->RunState!=EFactoryRunState::Stopped))return false;
    return bResumeThisProduct || Following.ContainsByPredicate([](const auto& P){return P && P->bResumeThisProduct;});
}
FString UFactoryChaosSimulation::RecoveryTargetText() const
{
    const auto* P=FaultProduct.Get();
    if(Runtime()->Status.StartsWith(TEXT("작업 재개 대기")))return Runtime()->Status;
    if(!P)return TEXT("정지한 차량과 완료된 작업을 유지합니다.");
    return FString::Printf(TEXT("%d호차 · %s · %s"),FMath::Max(1,P->LineNumber),
        FaultPartId.IsEmpty()?TEXT("라인"):*Runtime()->ObjectName(FaultPartId),*P->Failure);
}
bool UFactoryChaosSimulation::CanReplaceFaultPart() const
{
    if(!CanRecover() || !FaultProduct.IsValid())return false;
    const auto* P=FaultProduct->Parts.Find(FaultPartId);
    return P && P->Rigid.IsValid() && !P->bMounted && !P->bNeedsMountRepair && !P->bHomeConfirmed && P->MountedObservedAt<0. &&
        !(P->Replacements>0 && P->Supply && !P->bFeedArrived) && UFactoryPhysicsConstraint::Broken(P->Mount) &&
        UFactoryPhysicsConstraint::Broken(P->Grip) && !P->SensorRobotId.IsEmpty();
}

bool UFactoryChaosSimulation::ReplaceFeedPart(FFactoryChaosPart& P,FString& Reason)
{
    auto* Old=P.Rigid.Get();
    if(!Old || P.bMounted || P.bNeedsMountRepair || P.bHomeConfirmed || P.MountedObservedAt>=0. || !UFactoryPhysicsConstraint::Broken(P.Mount) || !UFactoryPhysicsConstraint::Broken(P.Grip))
    {Reason=TEXT("파지 중이거나 장착된 부품은 교체할 수 없습니다.");return false;}
    FTransform SupplyStart=P.SupplyDatum;SupplyStart.AddToTranslation(-P.FeedAxis*35.);
    const FVector Centre=SupplyStart.TransformPosition(Old->ShapeInVisual.GetLocation());
    auto Occupied=[&](const UFactoryChaosSimulation* Other)
    {
        if(!Other || Other==this || !Other->Vehicle.IsValid())return false;
        const auto* OtherPart=Other->Parts.Find(P.Id);
        return OtherPart && OtherPart->Rigid.IsValid() && !OtherPart->bMounted &&
            FVector::Dist(OtherPart->Rigid->Body->GetComponentLocation(),Centre)<35.+Old->Body->Bounds.SphereRadius;
    };
    auto* Root=LineRoot();
    if(Occupied(Root) || Root->Following.ContainsByPredicate([&](const auto& Other){return Occupied(Other.Get());}))
    {Reason=TEXT("다른 차량의 부품이 현재 공급 구간을 점유합니다.");return false;}

    auto* New=Old->MakeReplacement(SupplyStart);
    if(!New){Reason=TEXT("교체 부품의 물리 형상 생성 실패");return false;}
    FFactoryChaosPart Fresh;
    Fresh.Id=P.Id;Fresh.Type=P.Type;Fresh.Rigid=New;Fresh.Settings=P.Settings;Fresh.SensorRobotId=P.SensorRobotId;
    Fresh.TCPInPart=Fresh.NominalGrip=P.NominalGrip;Fresh.DoorHingeInPart=P.DoorHingeInPart;
    Fresh.MountInVehicle=P.MountInVehicle;Fresh.RowDatums=P.RowDatums;Fresh.FoldingSeat=P.FoldingSeat;
    Fresh.WheelRadiusM=P.WheelRadiusM;Fresh.WheelWidthM=P.WheelWidthM;
    Fresh.FeedAxis=P.FeedAxis;Fresh.FeedGoal=P.FeedGoal;Fresh.SupplyDatum=P.SupplyDatum;
    Fresh.Replacements=P.Replacements+1;Fresh.bInterrupted=true;
    if(!ConnectFeedRail(Fresh)){New->Destroy();Reason=TEXT("교체 공급 레일 구속 생성 실패");return false;}
    if(FFactoryModuleStation::Handles(P.Id) && IsCurrentModule(ModuleSequence.IndexOfByKey(P.Id)) &&
        !Handler(P.Id).ResumeCheckpoint(true,Reason))
    {AFactoryPhysicsBody::Release(Fresh.Supply);New->Destroy();return false;}
    for(auto& J:Jobs)if(J.Task.PartId==P.Id)
    {
        const auto Original=J;
        J=FFactoryChaosJob();J.Task=Original.Task;J.Robot=Original.Robot;
        J.TargetInVehicle=Original.TargetInVehicle;J.DoorHingeInTarget=Original.DoorHingeInTarget;
        if(J.Robot.IsValid() && J.Robot->ChaosPhysics)
        {J.Robot->ChaosPhysics->SetPayload(nullptr,0.);J.Robot->SetMotionPart(nullptr,false);}
    }
    if(Fresh.FoldingSeat.IsValid())Fresh.FoldingSeat->ReplaceUninstalledStock();
    AFactoryPhysicsBody::Release(P.Supply);AFactoryPhysicsBody::Release(P.Grip);AFactoryPhysicsBody::Release(P.Mount);
    UnregisterInstalledBody(Old);
    Old->TransferVisualTo(*New);
    New->PrimaryActorTick.AddPrerequisite(Vehicle.Get(),Vehicle->PrimaryActorTick);
    Bodies.Remove(Old);Bodies.Add(New);Old->Destroy();
    P=MoveTemp(Fresh);return true;
}

bool UFactoryChaosSimulation::ResumeProduction(bool ReplacePart)
{
    auto* R=Runtime();
    if(!R || !CanRecover())return false;
    auto Refuse=[&](const FString& Reason){R->Status=TEXT("작업 재개 대기 · ")+Reason;R->bNeedsPanel=true;return false;};
    auto* Failed=FaultProduct.Get();
    auto* Target=Failed?Failed->Parts.Find(FaultPartId):nullptr;
    if(ReplacePart && !CanReplaceFaultPart())return Refuse(TEXT("공급 가능한 미장착 부품을 확인하세요."));
    TArray<UFactoryChaosSimulation*> Products;
    if(bResumeThisProduct)Products.Add(this);
    for(UFactoryChaosSimulation* Other:Following)if(Other && Other->bResumeThisProduct)Products.Add(Other);
    // Validate every paused product before replacing stock or moving a shared wrist.
    FString Why;
    for(auto* Product:Products)
    {
        for(int32 I=Product->ModuleIndex;I<=Product->ModuleIndex+1;++I)
            if(Product->IsCurrentModule(I) &&
                !Product->Handler(Product->ModuleSequence[I]).CanResumeCheckpoint(Why))return Refuse(Why);
        if(!Product->Vehicle.IsValid() || !Product->Carriage.IsValid() || !Product->bPublishMeasurements ||
            UFactoryPhysicsConstraint::Broken(Product->ChassisClamp.Get()))return Refuse(TEXT("차체 센서 또는 고정 구속을 확인하세요."));
        for(auto* Link:Product->Connections)if(UFactoryPhysicsConstraint::Broken(Link))return Refuse(TEXT("운반대 구속이 풀려 있습니다."));
        for(auto& Pair:Product->Parts)
        {
            auto& P=Pair.Value;
            if(!P.Rigid.IsValid() || !P.Rigid->HasFiniteState())return Refuse(P.Id+TEXT(" · 물리 상태 무효"));
            if(P.bNeedsMountRepair || ((P.bHomeConfirmed || P.MountedObservedAt>=0.) && !P.IsRetainedOn(Product->Vehicle.Get())))
                return Refuse(P.Id+TEXT(" · 이미 장착한 부품의 고정 연결을 복구하세요."));
            if((P.bMounted && !P.IsRetainedOn(Product->Vehicle.Get())) || (IsValid(P.Mount) && UFactoryPhysicsConstraint::Broken(P.Mount)))
                return Refuse(P.Id+TEXT(" · 장착 연결 손실"));
            if(!P.SensorRobotId.IsEmpty() && !P.bHomeConfirmed)
            {
                auto* Item=R->Layout.Find(P.SensorRobotId);
                if(!Item || !Item->Robot.SensorsConnected)return Refuse(P.Id+TEXT(" · 담당 로봇 센서 연결 필요"));
                if(ReplacePart && &P==Target)continue;
                if(!P.bMounted && UFactoryPhysicsConstraint::Broken(P.Supply) && UFactoryPhysicsConstraint::Broken(P.Grip) &&
                    UFactoryPhysicsConstraint::Broken(P.Mount))
                {
                    FaultProduct=Product;FaultPartId=P.Id;
                    return Refuse(P.Id+TEXT(" · 부품을 놓쳤습니다. 교체·재공급을 선택하세요."));
                }
            }
        }
    }
    if(ReplacePart && !Failed->ReplaceFeedPart(*Target,Why))return Refuse(Why);
    for(auto* Product:Products)
    {
        for(int32 I=Product->ModuleIndex;I<=Product->ModuleIndex+1;++I)
            if(Product->IsCurrentModule(I) &&
                !Product->Handler(Product->ModuleSequence[I]).ResumeCheckpoint(false,Why))return Refuse(Why);
    }
    for(auto* Product:Products)
    {
        Product->CarriageTarget=Product->SuspendedCarriageTarget;
        Product->Failure.Reset();Product->PhaseTime=Product->StableTime=0.;
        for(auto& Pair:Product->Parts)
        {
            auto& P=Pair.Value;
            const auto* Item=R->Layout.Find(P.SensorRobotId);
            if(!Item)continue;
            const bool Started=!P.Candidate.Part.IsEmpty() && !P.bHomeConfirmed;
            P.Settings=Item->Robot;
            if(Started){P.bInterrupted=true;P.Verified.Reset();}
            if(!P.bFeedArrived && P.Supply)P.FeedStartedAt=Product->Clock;
            if(P.Grip && !UFactoryPhysicsConstraint::Broken(P.Grip))
            {
                const bool Vacuum=P.Type==TEXT("door") || FFactoryModuleStation::UsesGlassArm(P.Id);
                const double Capacity=Vacuum?FMath::Min(Product->ActualVacuumPressurePa,P.Settings.VacuumPa)*4.*PI*.03*.03:
                    P.Settings.GripN*P.Settings.Friction*(P.Type==TEXT("wheel")?Product->MechanicalGripCapacityN/1500.:1.);
                P.Grip->SetLinearBreakable(true,FMath::Max(.001,Capacity)*100.);
                P.Grip->SetAngularBreakable(true,FMath::Max(.001,Capacity)*(P.Type==TEXT("wheel")||P.Type==TEXT("door")?.15:.20)*10000.);
            }
        }
        for(auto& J:Product->Jobs)if(!J.bComplete)
        {
            J.bCommanded=false;J.Stable=J.Elapsed=0.;
            J.SensorHoldAt=-1.;J.AvoidanceAttempts=0;
            if(J.Stage==8)J.bHaltedAtWithdrawalEnd=false;
            J.PendingAssembly.Reset();
            // Loaded and installed stages already own a complete part-specific
            // plan. The new command reconnects from measured joints and checks
            // the remaining stroke. A new pickup plan starts only at the rack.
            if(J.Stage==0){J.AssemblyPath.Reset();J.PathInput=FAssemblyPathInput();J.HomePath={};}
            J.ForbiddenContacts=0;J.ForbiddenPair.Reset();
            if(J.Robot.IsValid())J.Robot->bMotionBlocked=false;
            auto* P=Product->Parts.Find(J.Task.PartId);
            if(J.Stage<=1 && P && P->Type==TEXT("door"))
            {
                J.DoorPickup={};
                P->Vision.Pickup={};
            }
            if(J.Stage==0 && P){P->AutomaticPath.Reset();P->Vision={};P->TCPInPart=P->NominalGrip;}
            else if(P && J.Stage<=5 && P->Vision.Chassis.Valid())P->Vision.Chassis={};
        }
        Product->bResumeThisProduct=false;Product->bRunning=true;
    }
    if(Failed)Failed->RecoveryEvents.Add({Failed->Clock,FaultPartId,Target?Target->SensorRobotId:FString(),
        ReplacePart?TEXT("replace_and_resume"):TEXT("resume"),FString()});
    Failure.Reset();FaultProduct.Reset();FaultPartId.Reset();
    R->Inspection().InteractionIssue.Reset();R->RunState=EFactoryRunState::Transfer;
    R->Status=ReplacePart?TEXT("교체 부품 공급 · 기존 차량 작업 재개"):TEXT("설정 반영 · 기존 차량 작업 재개");
    R->bNeedsPanel=true;return true;
}


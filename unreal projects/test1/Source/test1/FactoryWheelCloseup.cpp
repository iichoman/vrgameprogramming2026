#include "FactoryRuntime.h"
#include "AutonomousAssemblyLine.h"
#include "WheelAssemblyCell.h"
#include "FactoryChaosSimulation.h"
#include "CamryAssembly.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Styling/SlateBrush.h"
#include "Engine/World.h"
#include "DrawDebugHelpers.h"
#include "HAL/PlatformTime.h"

namespace
{
const TCHAR* WheelName(int32 Index)
{
    static const TCHAR* Names[]={TEXT("왼쪽 앞"),TEXT("왼쪽 뒤"),TEXT("오른쪽 앞"),TEXT("오른쪽 뒤")};
    return Index>=0&&Index<4?Names[Index]:TEXT("대기");
}
const TCHAR* WheelStageName(EWheelStage Stage)
{
    switch(Stage)
    {
    case EWheelStage::ApproachPickup: return TEXT("부품 접근");
    case EWheelStage::Grip: return TEXT("파지");
    case EWheelStage::Lift: return TEXT("들어 올리기");
    case EWheelStage::Transfer: return TEXT("운반");
    case EWheelStage::RecheckHub: return TEXT("허브 재검사");
    case EWheelStage::ApproachMount: return TEXT("장착 위치 접근");
    case EWheelStage::Align: return TEXT("허브 정렬");
    case EWheelStage::Fasten: return TEXT("가상 체결");
    case EWheelStage::Release: return TEXT("그리퍼 해제");
    case EWheelStage::Retract: return TEXT("팔 후퇴");
    case EWheelStage::WaitSupply: return TEXT("부품 공급 대기");
    case EWheelStage::WaitPose: return TEXT("위치 측정 대기");
    case EWheelStage::Fault: return TEXT("문제 감지");
    default: return TEXT("작업 대기");
    }
}
bool InWheelWork(EWheelStage Stage)
{
    return Stage!=EWheelStage::Idle&&Stage!=EWheelStage::Complete
        &&Stage!=EWheelStage::Fault&&Stage!=EWheelStage::Stopped;
}
}

int32 AFactoryRuntime::WheelCloseupActiveIndex() const
{
    if(WheelCloseupIndex>=0&&WheelCloseupIndex<4)return WheelCloseupIndex;
    if(IsDoorCloseup())
    {
        int32 Index=INDEX_NONE,JobStage=0;FVector Door,Hinge;FQuat Rotation;FString Stage;
        return ChaosSimulation&&ChaosSimulation->DoorCloseupTarget(INDEX_NONE,Index,Door,Hinge,Rotation,Stage,JobStage)?Index:INDEX_NONE;
    }
    if(IsValid(ChaosSimulation)&&ChaosSimulation->IsPrepared())
    {
        int32 Index=INDEX_NONE;FVector Wheel,Hub;FQuat Rotation;FString Stage;
        return ChaosSimulation->WheelCloseupTarget(INDEX_NONE,Index,Wheel,Hub,Rotation,Stage)?Index:INDEX_NONE;
    }
    const auto* Cell=IsValid(TestAssemblyLine)?TestAssemblyLine->WheelCell.Get():nullptr;
    if(!IsValid(Cell))return INDEX_NONE;
    if(Cell->bLaserScanFrontLeftHub)
    {
        const FWheelLane* Left=Cell->LaneForWheel(0);
        if(Left&&(Left->Stage==EWheelStage::ScanDock||Left->Stage==EWheelStage::ScanPreMount||Left->Stage==EWheelStage::ScanFinal))return 0;
        double Latest=-1;
        for(const FWheelHubScanReading* Reading:{&Cell->FrontLeftDockScan,&Cell->FrontLeftPreMountScan,&Cell->FrontLeftFinalWheelScan})
            Latest=FMath::Max(Latest,Reading->MeasuredAt);
        const double Age=Cell->SimulationTimeSeconds-Latest;
        if(Latest>=0&&Age>=0&&Age<4.0)return 0;
    }
    int32 Best=INDEX_NONE,BestRank=-1;
    for(int32 LaneIndex=0;LaneIndex<4;++LaneIndex)
    {
        const auto* Lane=Cell->LaneSnapshot(LaneIndex);
        if(!Lane||Lane->WheelIndex<0||Lane->WheelIndex>=4||!InWheelWork(Lane->Stage))continue;
        const int32 Rank=Lane->Stage==EWheelStage::Align||Lane->Stage==EWheelStage::Fasten
            ||Lane->Stage==EWheelStage::Release||Lane->Stage==EWheelStage::ApproachMount?3
            :Lane->Stage==EWheelStage::Grip||Lane->Stage==EWheelStage::Lift
            ||Lane->Stage==EWheelStage::Transfer?2:1;
        if(Rank>BestRank){Best=Lane->WheelIndex;BestRank=Rank;}
    }
    return Best==INDEX_NONE?0:Best;
}

FString AFactoryRuntime::WheelCloseupStatus() const
{
    if(IsDoorCloseup())
    {
        int32 Index=INDEX_NONE,JobStage=0;FVector Door,Hinge;FQuat Rotation;FString Stage;
        if(!ChaosSimulation||!ChaosSimulation->DoorCloseupTarget(WheelCloseupIndex,Index,Door,Hinge,Rotation,Stage,JobStage))
            return TEXT("문 근접 카메라 · 실행 후 문 조립을 추적합니다.");
        return ChaosSimulation->ObservationProductLabel(true)+TEXT("\n")+(CloseupQuality==2?FString(TEXT("영상 일시정지 · 물리/센서는 계속 동작\n")):FString())+FString::Printf(TEXT("%s · %s문 · %s\n초점: %s"),
            WheelCloseupIndex==INDEX_NONE?TEXT("자동 추적"):TEXT("선택한 문 고정"),WheelName(Index),*Stage,*WheelCloseupFocusLabel);
    }
    if(IsValid(ChaosSimulation)&&ChaosSimulation->IsPrepared())
    {
        int32 Index=INDEX_NONE;FVector Wheel,Hub;FQuat Rotation;FString Stage;
        if(!ChaosSimulation->WheelCloseupTarget(WheelCloseupIndex,Index,Wheel,Hub,Rotation,Stage))
            return TEXT("Chaos 휠 작업 연결 대기");
        FString Result=FString::Printf(TEXT("%s · %s 휠 · %s"),
            WheelCloseupIndex==INDEX_NONE?TEXT("자동 추적"):TEXT("고정 보기"),WheelName(Index),*Stage);
        if(!WheelCloseupFocusLabel.IsEmpty())Result+=TEXT("\n초점: ")+WheelCloseupFocusLabel;
        return ChaosSimulation->ObservationProductLabel(false)+TEXT("\n")+Result;
    }
    const auto* Cell=IsValid(TestAssemblyLine)?TestAssemblyLine->WheelCell.Get():nullptr;
    if(!IsValid(Cell))return TEXT("휠 공정 연결 대기");
    const int32 Index=WheelCloseupActiveIndex();
    const FWheelLane* Lane=Cell->LaneForWheel(Index);
    FString Result=FString::Printf(TEXT("%s · %s · %s"),WheelCloseupIndex==INDEX_NONE?TEXT("자동 추적"):TEXT("고정 보기"),
        WheelName(Index),Lane?WheelStageName(Lane->Stage):TEXT("작업 대기"));
    if(Index>=0&&Index<4&&Cell->PartPhysics[Index].Time>0)
    {
        const auto& Body=Cell->PartPhysics[Index];
        Result+=FString::Printf(TEXT("\n접촉 %d개 · 전달력 %.0f N · 마찰 용량 %.0f N"),
            Body.GripContacts,Body.GripForce.Size(),Body.GripFrictionCapacityN);
    }
    if(Index==0)
    {
        if(WheelCloseupScanProgress()>=0)
        {
            const TCHAR* ScanNames[]={TEXT("차량 도착 허브"),TEXT("장착 직전 허브"),TEXT("장착 후 휠")};
            const int32 Step=WheelCloseupScanStep();
            Result+=FString::Printf(TEXT("\n빨간 레이저 훑기 %d/3 · %s · 광선 %d/5 측정 중"),
                Step+1,ScanNames[FMath::Clamp(Step,0,2)],Cell->ScanRayIndex);
        }
    }
    else
        Result+=TEXT("\n레이저 3단계 검사: 현재 왼쪽 앞 휠만 지원");
    return Result;
}

FFactoryWheelScanView AFactoryRuntime::WheelCloseupInspection(int32 Step) const
{
    FFactoryWheelScanView View;
    if(Step<0||Step>2)return View;
    int Hits=0;double Time=-1,Residual=0,Limit=Step==0?0:5.;
    bool Valid=false,Active=false,Enabled=false,Running=false;
    FString Failure;
    const bool Chaos=IsValid(ChaosSimulation)&&ChaosSimulation->IsPrepared();
    if(Chaos)
    {
        FFactoryChaosLaserReading Reading;
        const auto* Product=ChaosSimulation->ObservationProduct(false);
        if(!Product->bEnableFrontLeftLaser){View.State=TEXT("비활성");return View;}
        Product->ReadWheelLaser(Step,Reading,Active);
        View.State=Reading.bValid?(Step==2?TEXT("유지 확인"):TEXT("관측 기준 확보")):TEXT("관측 대기");
        View.Color=Reading.bValid?FLinearColor(.25f,.9f,.5f):FLinearColor(1.f,.65f,.15f);
        View.Detail=TEXT("조립 목표·합격 기준은 팀원 손목 카메라/Chaos 실행기가 결정합니다.\n붉은 스캔은 해당 관측 단계의 시각화이며 별도의 구체 판정을 사용하지 않습니다.");
        if(Reading.SampleTime>=0)
        {
            View.Evidence=Step==2?FString::Printf(TEXT("장착 위치 오차 %.2f mm · 확인 %.2f s"),Reading.ResidualMm,Reading.SampleTime):
                FString::Printf(TEXT("기준점 %d개 · 정합 잔차 %.2f mm\n촬영 %.2f s / 확인 %.2f s"),Reading.HitCount,Reading.ResidualMm,Reading.ExposureTime,Reading.SampleTime);
            View.Detail+=TEXT("\n")+Reading.Source;
        }
        else View.Evidence=TEXT("해당 단계의 손목 관측/장착 유지 확인 대기");
        if(!Reading.Failure.IsEmpty()){View.Evidence+=TEXT("\n")+Reading.Failure;View.Color=FLinearColor(1.f,.65f,.15f);}
        return View;
    }
    else if(const auto* Cell=IsValid(TestAssemblyLine)?TestAssemblyLine->WheelCell.Get():nullptr)
    {
        Enabled=Cell->bLaserScanFrontLeftHub;
        const FWheelHubScanReading* Readings[]={&Cell->FrontLeftDockScan,&Cell->FrontLeftPreMountScan,&Cell->FrontLeftFinalWheelScan};
        const auto& Reading=*Readings[Step];
        Hits=Reading.HitCount;Time=Reading.MeasuredAt;Residual=Reading.ResidualMm;
        Valid=Reading.bValid;Failure=Reading.FailureReason;
        const auto* Lane=Cell->LaneForWheel(0);
        const EWheelStage Stages[]={EWheelStage::ScanDock,EWheelStage::ScanPreMount,EWheelStage::ScanFinal};
        Active=Lane&&Lane->Stage==Stages[Step];Running=Lane&&InWheelWork(Lane->Stage);
        if(Step==2)Limit=Cell->QualityToleranceMm;
    }
    if(!Enabled){View.State=TEXT("비활성");View.Detail=TEXT("레이저 검사가 꺼져 있습니다.");return View;}
    View.Detail=TEXT("왼쪽 앞 휠 · 가상 8 cm 구형 프록시 / 광선 5개\n합격 조건: 명중 3/5 이상 · 중심 잔차 1 mm 이하");
    if(Step>0)View.Detail+=FString::Printf(TEXT("\n이전 검사 중심과 차이 %.1f mm 이하"),Limit);
    View.Detail+=TEXT("\n카메라 영상은 관찰용이며 영상 인식 결과가 아닙니다.");
    if(!Failure.IsEmpty())
    {View.State=TEXT("실패");View.Color=FLinearColor(1.f,.22f,.15f);View.Detail+=TEXT("\n실패 이유: ")+Failure;}
    else if(Valid){View.State=TEXT("통과");View.Color=FLinearColor(.25f,.9f,.5f);}
    else if(Active){View.State=TEXT("측정 중");View.Color=FLinearColor(1.f,.65f,.15f);}
    else if(Time<0&&Hits>0&&!Running){View.State=TEXT("중단 · 미완료");View.Color=FLinearColor(1.f,.65f,.15f);}
    if(Time>=0)
        View.Evidence=Hits>=3
            ?FString::Printf(TEXT("명중 %d/5 · 잔차 %.2f/1 mm · %.2f s"),Hits,Residual,Time)
            :FString::Printf(TEXT("명중 %d/5 · 잔차 산출 불가 · %.2f s"),Hits,Time);
    else if(Active||Hits>0)
        View.Evidence=FString::Printf(TEXT("명중 %d/5 · 잔차/시각은 완료 후 표시"),Hits);
    else View.Evidence=TEXT("미측정 · 명중 ≥3/5 · 잔차 ≤1 mm");
    if(!Failure.IsEmpty())View.Evidence+=TEXT("\n")+Failure;
    return View;
}

float AFactoryRuntime::WheelCloseupScanProgress() const
{
    if(IsValid(ChaosSimulation)&&ChaosSimulation->IsPrepared())return -1.f;
    const auto* Cell=IsValid(TestAssemblyLine)?TestAssemblyLine->WheelCell.Get():nullptr;
    if(!IsValid(Cell)||!Cell->bLaserScanFrontLeftHub||WheelCloseupActiveIndex()!=0)return -1.f;
    double Latest=-1;
    for(const FWheelHubScanReading* Reading:{&Cell->FrontLeftDockScan,&Cell->FrontLeftPreMountScan,&Cell->FrontLeftFinalWheelScan})
        Latest=FMath::Max(Latest,Reading->MeasuredAt);
    const double Age=Cell->SimulationTimeSeconds-Latest;
    const FWheelLane* Lane=Cell->LaneForWheel(0);
    if(Lane&&(Lane->Stage==EWheelStage::ScanDock||Lane->Stage==EWheelStage::ScanPreMount||Lane->Stage==EWheelStage::ScanFinal))
        return float(Cell->ScanRayIndex+Cell->ScanRayElapsed/.4)/5.f;
    return -1.f;
}

bool AFactoryRuntime::WheelCloseupScanFrame(FVector2D& Center,FVector2D& Across,FVector2D& Up,int32& Samples) const
{
    const auto* Cell=IsValid(TestAssemblyLine)?TestAssemblyLine->WheelCell.Get():nullptr;
    if(!IsValid(Cell)||!IsValid(WheelCloseupCapture)||WheelCloseupScanProgress()<0)return false;
    const FQuat Body=IsValid(Cell->Assembly)?Cell->Assembly->GetBodyFrame()->GetComponentQuat():FQuat::Identity;
    const FVector C=Cell->ScanNominalCenter+Body.RotateVector(FVector(0,-10,0));
    const FVector X=Body.RotateVector(FVector(33,0,0));
    const FVector Z=Body.RotateVector(FVector(0,0,33));
    const FTransform Camera=WheelCloseupCapture->GetComponentTransform();
    const double TanHalf=FMath::Tan(FMath::DegreesToRadians(WheelCloseupCapture->FOVAngle*.5));
    auto Project=[&](const FVector& World,FVector2D& Out)
    {
        const FVector Local=Camera.InverseTransformPosition(World);
        if(Local.X<10)return false;
        Out=FVector2D(.5+Local.Y/(2*Local.X*TanHalf),.5-Local.Z/(2*Local.X*TanHalf/(16.0/9.0)));
        return true;
    };
    FVector2D Right,Top;
    if(!Project(C,Center)||!Project(C+X,Right)||!Project(C+Z,Top))return false;
    Across=Right-Center;Up=Top-Center;Samples=Cell->ScanRayIndex;
    return true;
}

int32 AFactoryRuntime::WheelCloseupScanStep() const
{
    const auto* Cell=IsValid(TestAssemblyLine)?TestAssemblyLine->WheelCell.Get():nullptr;
    if(!IsValid(Cell))return 0;
    const FWheelLane* Lane=Cell->LaneForWheel(0);
    if(Lane&&Lane->Stage==EWheelStage::ScanFinal)return 2;
    if(Lane&&Lane->Stage==EWheelStage::ScanPreMount)return 1;
    if(Cell->FrontLeftFinalWheelScan.MeasuredAt>=0&&Cell->FrontLeftFinalWheelScan.MeasuredAt>=Cell->FrontLeftPreMountScan.MeasuredAt)
        return 2;
    if(Cell->FrontLeftPreMountScan.MeasuredAt>=0&&Cell->FrontLeftPreMountScan.MeasuredAt>=Cell->FrontLeftDockScan.MeasuredAt)
        return 1;
    return 0;
}

void AFactoryRuntime::ToggleWheelCloseup()
{
    if(bWheelCloseupVisible){bWheelCloseupVisible=false;bNeedsPanel=true;return;}
    if(!bUseAssemblyIntegration||!IsValid(TestAssemblyLine)||!IsValid(TestAssemblyLine->WheelCell))
    {Status=TEXT("근접 카메라: 휠 조립 라인 연결이 필요합니다.");return;}
    // The close-up is specifically a laser inspection view; enable its supported
    // front-left scan before the next cycle so opening the view is sufficient.
    if(!IsDoorCloseup()&&!IsValid(ChaosSimulation))TestAssemblyLine->WheelCell->bLaserScanFrontLeftHub=true;
    if(!IsValid(WheelCloseupCapture))
    {
        WheelCloseupTarget=NewObject<UTextureRenderTarget2D>(this,TEXT("WheelCloseupFeed"));
        WheelCloseupTarget->RenderTargetFormat=RTF_RGBA8;
        WheelCloseupTarget->ClearColor=FLinearColor::Black;
        WheelCloseupTarget->InitAutoFormat(640,360);
        WheelCloseupTarget->UpdateResourceImmediate(true);
        WheelCloseupCapture=NewObject<USceneCaptureComponent2D>(this,TEXT("WheelCloseupCapture"));
        AddInstanceComponent(WheelCloseupCapture);
        WheelCloseupCapture->SetupAttachment(RootComponent);
        WheelCloseupCapture->bCaptureEveryFrame=false;
        WheelCloseupCapture->bCaptureOnMovement=false;
        WheelCloseupCapture->CaptureSource=SCS_FinalColorLDR;
        WheelCloseupCapture->FOVAngle=46.f;
        WheelCloseupCapture->TextureTarget=WheelCloseupTarget;
        WheelCloseupCapture->RegisterComponent();
        WheelCloseupBrush=MakeShared<FSlateBrush>();
        WheelCloseupBrush->DrawAs=ESlateBrushDrawType::Image;
        WheelCloseupBrush->ImageSize=FVector2D(640,360);
        WheelCloseupBrush->SetResourceObject(WheelCloseupTarget);
    }
    bWheelCloseupVisible=true;
    bExperimentPanelOpen=false;
    bWheelCloseupFocusReady=false;
    WheelCloseupCaptureDelay=0;
    UpdateWheelCloseup(0);
    bNeedsPanel=true;
}

void AFactoryRuntime::UpdateWheelCloseup(float DeltaSeconds)
{
    const double Now=FPlatformTime::Seconds();
    if(CloseupStatsWall<=0)CloseupStatsWall=Now;
    ++CloseupStatsFrames;CloseupStatsSim+=DeltaSeconds;
    if(Now-CloseupStatsWall>=1.)
    {
        const double Wall=Now-CloseupStatsWall;
        CloseupMeasuredFps=CloseupStatsFrames/Wall;
        CloseupMeasuredRate=CloseupStatsSim/Wall;
        CloseupMeasuredCaptures=CloseupStatsCaptures/Wall;
        CloseupStatsWall=Now;CloseupStatsFrames=CloseupStatsCaptures=0;CloseupStatsSim=0;
    }
    if(IsDoorCloseup()&&bDoorInspectionMarkers&&ChaosSimulation)
    {
        FFactoryDoorInspectionView View;
        if(ChaosSimulation->DoorInspectionFrame(WheelCloseupIndex,View)&&View.Fresh)
        {
            DrawDebugSphere(GetWorld(),View.Target,1.5,12,FColor::Cyan,false,0,0,.6);
            DrawDebugSphere(GetWorld(),View.Observed,1.,12,FColor::Yellow,false,0,0,.6);
            DrawDebugLine(GetWorld(),View.Observed,View.Target,FColor::Yellow,false,0,0,.6);
        }
    }
    if(!bWheelCloseupVisible||!IsValid(WheelCloseupCapture)||!IsValid(TestAssemblyLine))return;
    auto* Cell=TestAssemblyLine->WheelCell.Get();
    if(!IsValid(Cell))return;
    if(CloseupQuality==2)return; // Keep the last image; sensing and physics continue.
    if(WheelCloseupCaptureDelay>0&&Now<CloseupNextCaptureReal)return;
    WheelCloseupCaptureDelay=1;
    CloseupNextCaptureReal=Now+(CloseupQuality==0?.2:.1);
    if(IsDoorCloseup())
    {
        int32 Index=INDEX_NONE,JobStage=0;FVector Door,Hinge;FQuat Rotation;FString Stage;
        if(!ChaosSimulation||!ChaosSimulation->DoorCloseupTarget(WheelCloseupIndex,Index,Door,Hinge,Rotation,Stage,JobStage))return;
        const bool Scanning=ChaosSimulation->IsDoorLaserScanning(Index);
        const bool Aligning=!Scanning&&JobStage>=4&&JobStage<=6;
        const FVector Desired=Aligning?Hinge:Door;
        WheelCloseupFocusLabel=Aligning?TEXT("문 힌지 · 정렬/삽입"):JobStage>=7?TEXT("장착된 문 · 해제/후퇴/닫힘"):TEXT("문 전체 · 파지/운반");
        if(Scanning)WheelCloseupFocusLabel=TEXT("문 전체 · 레이저 표면 스캔");
        if(!bWheelCloseupFocusReady||WheelCloseupFocusIndex!=Index){WheelCloseupFocus=Desired;DoorCloseupViewSlot=0;}
        else WheelCloseupFocus=FMath::Lerp(WheelCloseupFocus,Desired,1.-FMath::Exp(-.8));
        bWheelCloseupFocusReady=true;WheelCloseupFocusIndex=Index;
        const double Side=Index<2?-1.:1.;
        const double Distance=WheelCloseupDistanceCm*(Aligning?.85:1.55);
        const FVector Offset(-65,Side*Distance,Aligning?45.:75.);
        const FQuat Manual=FRotator(WheelCloseupPitchDeg,WheelCloseupYawDeg,0).Quaternion();
        FVector Camera=WheelCloseupFocus+Rotation.RotateVector(Manual.RotateVector(Offset));
        // Use a few bounded visibility queries at the capture rate. Manual
        // rotation takes priority; this only adjusts the default automatic view.
        if(FMath::IsNearlyZero(WheelCloseupYawDeg)&&FMath::IsNearlyZero(WheelCloseupPitchDeg))
        {
            static const double Angles[]={0.,-35.,35.,-65.,65.};
            auto Position=[&](int32 Slot){return WheelCloseupFocus+Rotation.RotateVector(FRotator(0,Angles[Slot],0).RotateVector(Offset));};
            auto Visibility=[&](const FVector& Position)
            {
                FHitResult Hit;FCollisionQueryParams Query(SCENE_QUERY_STAT(DoorCloseupVisibility),false,this);
                const double DistanceToFocus=FVector::Distance(Position,WheelCloseupFocus);
                return GetWorld()->LineTraceSingleByChannel(Hit,Position,WheelCloseupFocus,ECC_Visibility,Query)
                    ?FMath::Clamp(Hit.Distance/FMath::Max(1.,DistanceToFocus),0.,1.):1.;
            };
            double Score=Visibility(Position(DoorCloseupViewSlot));
            if(Score<.90)
                for(int32 Slot=0;Slot<5;++Slot)
                {
                    const double Candidate=Visibility(Position(Slot));
                    if(Candidate>Score+.08){Score=Candidate;DoorCloseupViewSlot=Slot;}
                }
            Camera=Position(DoorCloseupViewSlot);
            if(Score<.90)WheelCloseupFocusLabel+=TEXT(" · 가림 있음: 수동 회전 가능");
        }
        WheelCloseupCapture->SetWorldLocationAndRotation(Camera,(WheelCloseupFocus-Camera).Rotation());
        WheelCloseupCapture->CaptureScene();++CloseupStatsCaptures;return;
    }
    int32 Index=WheelCloseupActiveIndex();
    if(Index<0||Index>=4)return;
    FVector Wheel,Hub;FQuat BodyRotation;int32 JobStage=0;
    const bool bChaos=IsValid(ChaosSimulation)&&ChaosSimulation->IsPrepared();
    if(bChaos)
    {
        FString Stage;
        if(!ChaosSimulation->WheelCloseupTarget(WheelCloseupIndex,Index,Wheel,Hub,BodyRotation,Stage,&JobStage))return;
    }
    else
    {
        Wheel=Cell->GetWheelWorld(Index).GetLocation();
        Hub=Cell->GetMountTargetWorld(Index).GetLocation();
        BodyRotation=IsValid(Cell->Assembly)?Cell->Assembly->GetBodyFrame()->GetComponentQuat():FQuat::Identity;
    }
    const FWheelLane* Lane=bChaos?nullptr:Cell->LaneForWheel(Index);
    const bool bWatchingHubScan=!bChaos&&Index==0&&Cell->bLaserScanFrontLeftHub&&Lane
        &&(Lane->Stage==EWheelStage::Idle||Lane->Stage==EWheelStage::ApproachPickup
            ||Lane->Stage==EWheelStage::RecheckHub||Lane->Stage==EWheelStage::ScanDock
            ||Lane->Stage==EWheelStage::ScanPreMount);
    bool HubFocus=bWatchingHubScan;
    bool MountedFocus=false;
    if(bChaos)
    {
        HubFocus=JobStage>=4&&JobStage<=6;
        MountedFocus=JobStage>=7&&JobStage<=8;
        if(Index==0)
        {
            for(int32 Step=0;Step<3;++Step)
            {
                FFactoryChaosLaserReading Reading;bool Active=false;
                if(!ChaosSimulation->ReadWheelLaser(Step,Reading,Active))continue;
                const bool Recent=Reading.SampleTime>=0&&ChaosSimulation->Clock-Reading.SampleTime>=0
                    &&ChaosSimulation->Clock-Reading.SampleTime<2.;
                if(Active||Recent){HubFocus=Step<2;MountedFocus=Step==2;}
            }
        }
    }
    else if(Lane)
    {
        HubFocus|=Lane->Stage==EWheelStage::ApproachMount||Lane->Stage==EWheelStage::Align
            ||Lane->Stage==EWheelStage::Fasten;
        MountedFocus=Lane->Stage==EWheelStage::ScanFinal||Lane->Stage==EWheelStage::Release
            ||Lane->Stage==EWheelStage::Retract;
    }
    const FVector DesiredFocus=HubFocus?Hub:Wheel;
    WheelCloseupFocusLabel=HubFocus?TEXT("허브 · 검사/장착 위치"):MountedFocus?TEXT("장착된 휠 · 유지 검사"):TEXT("휠 · 파지/운반");
    // Follow the observed target with bounded smoothing; switching wheels snaps
    // to the new target rather than travelling through the vehicle interior.
    if(!bWheelCloseupFocusReady||WheelCloseupFocusIndex!=Index)
        WheelCloseupFocus=DesiredFocus;
    else WheelCloseupFocus=FMath::Lerp(WheelCloseupFocus,DesiredFocus,1.-FMath::Exp(-8.*.1));
    bWheelCloseupFocusReady=true;WheelCloseupFocusIndex=Index;
    const FVector Focus=WheelCloseupFocus;
    const double Side=Index<2?-1.:1.;
    const FVector DefaultOffset(-70,Side*WheelCloseupDistanceCm,65);
    const FQuat ManualRotation=FRotator(WheelCloseupPitchDeg,WheelCloseupYawDeg,0).Quaternion();
    const FVector Camera=Focus+BodyRotation.RotateVector(ManualRotation.RotateVector(DefaultOffset));
    WheelCloseupCapture->SetWorldLocationAndRotation(Camera,(Focus-Camera).Rotation());
    WheelCloseupCapture->CaptureScene();
    ++CloseupStatsCaptures;
}

void AFactoryRuntime::SetCloseupQuality(int32 Quality)
{
    CloseupQuality=FMath::Clamp(Quality,0,2);
    if(WheelCloseupTarget&&CloseupQuality!=2)
    {
        WheelCloseupTarget->ResizeTarget(CloseupQuality==0?320:640,CloseupQuality==0?180:360);
    }
    WheelCloseupCaptureDelay=0;CloseupNextCaptureReal=0;bNeedsPanel=true;
}
FString AFactoryRuntime::CloseupPerformanceSummary() const
{
    const TCHAR* Quality=CloseupQuality==0?TEXT("절약 320×180 / 최대 5회·초"):
        CloseupQuality==1?TEXT("표준 640×360 / 최대 10회·초"):TEXT("영상 일시정지 · 마지막 화면 유지");
    return FString::Printf(TEXT("%s\n실측 화면 %.1f FPS · 근접 촬영 %.1f회/초\n월드 시간/현실 시간 %.2f배 · 물리 계산 가속 보장값 아님"),
        Quality,CloseupMeasuredFps,CloseupMeasuredCaptures,CloseupMeasuredRate);
}

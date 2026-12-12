#include "FactoryCabinArm.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "FactorySensorChart.h"
#include "FactoryRuntime.h"
#include "FactoryFastCycle.h"
#include "FactoryChaosSimulation.h"
#include "FactoryExperimentSettings.h"
#include "FactoryAssemblyEquipment.h"
#include "RobotArm.h"
#include "FactoryProcessRunner.h"
#include "AutonomousAssemblyLine.h"
#include "AssemblySituationCatalog.h"
#include "WheelAssemblyCell.h"
#include "FactoryEquipmentRegistry.h"
#include "FactoryViewport.h"
#include "Framework/Application/SlateApplication.h"
#include "Framework/Application/IInputProcessor.h"
#include "Engine/World.h"
#include "Widgets/Layout/SWrapBox.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Fonts/CompositeFont.h"
#include "HAL/FileManager.h"
#include "Misc/Paths.h"
#include "Styling/CoreStyle.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SComboBox.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/Input/SNumericEntryBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SConstraintCanvas.h"
#include "Widgets/Images/SImage.h"
#include "Rendering/DrawElementTypes.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SOverlay.h"
#include "Widgets/Text/STextBlock.h"

namespace
{
// SceneCapture's final-color target can carry zero alpha even when RGB is valid.
// Draw the camera feed as an opaque image so Slate does not hide the scene.
class SFactoryOpaqueCapture final : public SLeafWidget
{
public:
    SLATE_BEGIN_ARGS(SFactoryOpaqueCapture) {}
        SLATE_ARGUMENT(const FSlateBrush*, Image)
        SLATE_ARGUMENT(AFactoryRuntime*, Runtime)
    SLATE_END_ARGS()

    void Construct(const FArguments& Args) { Brush=Args._Image; Runtime=Args._Runtime; ForceVolatile(true); }
    virtual FVector2D ComputeDesiredSize(float) const override
    { return Brush?Brush->ImageSize:FVector2D::ZeroVector; }
    virtual int32 OnPaint(const FPaintArgs&,const FGeometry& Geometry,const FSlateRect&,
        FSlateWindowElementList& Elements,int32 Layer,const FWidgetStyle& Style,bool) const override
    {
        if(Brush)FSlateDrawElement::MakeBox(Elements,Layer,Geometry.ToPaintGeometry(),Brush,
            ESlateDrawEffect::IgnoreTextureAlpha,Style.GetColorAndOpacityTint());
        FVector2D Center,Across,Up;int32 Samples=0;
        if(Runtime&&Runtime->WheelCloseupScanFrame(Center,Across,Up,Samples))
        {
            const FVector2f Size(Geometry.GetLocalSize());
            auto Pixel=[&](const FVector2D& P){return FVector2f(P.X*Size.X,P.Y*Size.Y);};
            TArray<FVector2f> Outline;
            for(int32 I=0;I<=64;++I)
            {
                const double Angle=2*PI*I/64;
                Outline.Add(Pixel(Center+Across*FMath::Cos(Angle)+Up*FMath::Sin(Angle)));
            }
            FSlateDrawElement::MakeLines(Elements,Layer+1,Geometry.ToPaintGeometry(),MoveTemp(Outline),
                ESlateDrawEffect::None,FLinearColor(1.f,.12f,.12f,.48f),true,1.f);
            // The scene capture already contains the 3D sheet and its sampled contour.
            for(int32 I=0;I<5;++I)
            {
                const float X=Size.X*(.29f+.105f*I);
                TArray<FVector2f> Mark={FVector2f(X,Size.Y*.92f),FVector2f(X+Size.X*.075f,Size.Y*.92f)};
                FSlateDrawElement::MakeLines(Elements,Layer+2,Geometry.ToPaintGeometry(),MoveTemp(Mark),
                    ESlateDrawEffect::None,I<Samples?FLinearColor(1.f,.25f,.2f,1.f):FLinearColor(1.f,.25f,.2f,.25f),true,2.f);
            }
        }
        return Layer+3;
    }
private:
    const FSlateBrush* Brush=nullptr;
    AFactoryRuntime* Runtime=nullptr;
};

// Scoped to this live factory UI, before the editor's Ctrl+Z command routing.
// No UObject layout changes: safe to install through Live Coding and restart Play.
class FFactoryShortcutInput final : public IInputProcessor, public TSharedFromThis<FFactoryShortcutInput>
{
public:
    FFactoryShortcutInput(AFactoryRuntime* R,TSharedRef<SWidget> P,TSharedRef<SFactoryViewport> V,bool Restore)
        : Runtime(R),Root(P),Surface(V),bRestoreFocus(Restore) {}
    static bool Contains(const TSharedPtr<SWidget>& Parent,const TSharedPtr<SWidget>& Child)
    {
        if(!Parent||!Child)return false;if(Parent==Child)return true;
        if(auto* Children=Parent->GetChildren())for(int32 I=0;I<Children->Num();++I)
            if(Contains(Children->GetChildAt(I),Child))return true;
        return false;
    }
    virtual void Tick(float,FSlateApplication& App,TSharedRef<ICursor>) override
    {
        if(!Runtime.IsValid()||!Root.IsValid()||!Runtime->GetWorld()||!Runtime->GetWorld()->IsGameWorld())
        {App.UnregisterInputPreProcessor(AsShared());return;}
        // Restore after Slate has attached the rebuilt tree, not just during removal/addition.
        if(bRestoreFocus)
        {
            bRestoreFocus=false;
            if(auto V=Surface.Pin())App.SetKeyboardFocus(V,EFocusCause::SetDirectly);
        }
    }
    virtual bool HandleKeyDownEvent(FSlateApplication& App,const FKeyEvent& E) override
    {
        if(!Runtime.IsValid()||!Root.IsValid()||!E.IsControlDown()||(E.GetKey()!=EKeys::Z&&E.GetKey()!=EKeys::Y))return false;
        const auto Focus=App.GetKeyboardFocusedWidget();
        if(!Contains(Root.Pin(),Focus))return false;
        // Text/numeric fields retain their own Undo and IME handling.
        if(Focus.IsValid()&&Focus->GetTypeAsString().Contains(TEXT("EditableText")))return false;
        if(!E.IsRepeat())Runtime->ViewportKey(E.GetKey(),true,E.IsShiftDown());
        return true;
    }
private:
    TWeakObjectPtr<AFactoryRuntime> Runtime;
    TWeakPtr<SWidget> Root;
    TWeakPtr<SFactoryViewport> Surface;
    bool bRestoreFocus;
};

struct FFactoryPanelChoice
{
    FString Id;
    FString Label;
    FFactoryPanelChoice(const FString& InId, const FString& InLabel) : Id(InId), Label(InLabel) {}
};

struct FFactoryNameDraft
{
    FString ItemId;
    FString Korean;
    FString English;
};

// Read-only presentation: phase transitions remain owned by WheelAssemblyCell.
FString DemoRecoveryText(const AWheelAssemblyCell* W)
{
    if(!IsValid(W))return TEXT("조립 라인 연결 대기");
    switch(W->SlipRecoveryPhase)
    {
    case 1:return TEXT("낙하 감지 · 로봇 대기 / 충돌면 확인");
    case 2:return TEXT("작업자 호출 · 낙하 휠로 이동 중");
    case 3:return TEXT("작업자 회수 · 불량 휠 격리 중");
    case 4:return TEXT("대체 휠 공급 중 · 로봇 대기");
    default:
        if(W->SlipFailureMassKg>0)return W->MountedCount==4?TEXT("복구 후 휠 4개 조립 완료"):TEXT("재공급 후 조립 공정 · 진행/중단은 아래 상태 참조");
        const TCHAR* Stages[]={TEXT("작업 대기"),TEXT("부품 접근"),TEXT("파지 확인"),TEXT("부품 들어 올리기"),TEXT("운반"),TEXT("장착 위치 접근"),TEXT("정렬 검사"),TEXT("체결"),TEXT("그리퍼 해제"),TEXT("로봇 후퇴"),TEXT("다음 작업 위치 이동"),TEXT("부품 공급 대기"),TEXT("위치 측정 대기"),TEXT("휠 공정 완료"),TEXT("문제 감지 · 중단"),TEXT("사용자 정지")};
        const int32 Index=static_cast<int32>(W->GetLeftStage());
        return Index>=0&&Index<UE_ARRAY_COUNT(Stages)?FString(Stages[Index]):W->GetLaneStage(true);
    }
}
FString DemoEvidenceText(const AWheelAssemblyCell* W)
{
    if(!IsValid(W))return TEXT("측정 데이터 없음");
    FString S=TEXT("네 휠 공통 접촉 물리 · 가상 센서/간소화 모델\n");
    const TCHAR* Names[]={TEXT("왼쪽 앞"),TEXT("왼쪽 뒤"),TEXT("오른쪽 앞"),TEXT("오른쪽 뒤")};
    for(int I=0;I<4;++I)
    {
        const auto& B=W->PartPhysics[I];
        S+=B.Time>0?FString::Printf(TEXT("%s · %.1fkg · 접촉 %d개 · 전달 %.1fN / 마찰 용량 %.1fN\n"),Names[I],B.Mass,B.GripContacts,B.GripForce.Size(),B.GripFrictionCapacityN)
            :FString::Printf(TEXT("%s · 파지 측정 대기\n"),Names[I]);
    }
    if(W->SlipFailureMassKg>0)S+=FString::Printf(TEXT("낙하 대상: %s · %.1fkg\n"),Names[W->DroppedWheelIndex],W->SlipFailureMassKg);
    S+=TEXT("왼쪽 앞 휠 전용 규격 레이저: ");
    if(W->FrontLeftWheelSizeMeasuredAt>=0)
        S+=FString::Printf(TEXT("휠 지름 %.1f cm / 허용 65–67 cm\n규격 판정: %s · 표본 %.2f초"),W->FrontLeftWheelMeasuredDiameterCm,W->bFrontLeftWheelSizePassed?TEXT("합격"):TEXT("불합격"),W->FrontLeftWheelSizeMeasuredAt);
    else S+=TEXT("휠 지름 측정 대기");
    return S;
}

FString FactoryRoleLabel(const FString& Role)
{
    if (Role == TEXT("work")) return TEXT("작업 구역 (Work)");
    if (Role == TEXT("supply")) return TEXT("부품 공급 (Supply)");
    if (Role == TEXT("buffer")) return TEXT("대기 구역 (Buffer)");
    if (Role == TEXT("walkway")) return TEXT("보행 통로 (Walkway)");
    if (Role == TEXT("rework")) return TEXT("재작업 구역 (Rework)");
    if (Role == TEXT("reserve")) return TEXT("확장 공간 (Reserve)");
    return TEXT("용도 선택");
}
}

void AFactoryRuntime::CreatePanel()
{
    if(!GEngine||!GEngine->GameViewport)return;
    auto& Model=Inspection();const uint64 Generation=++PanelGeneration;
    const bool RestoreFocus=ViewportSurface.IsValid()&&(ViewportSurface->HasKeyboardFocus()||ViewportSurface->HasAnyUserFocus());
    const FString FontFile=FPaths::ProjectContentDir()/TEXT("DigitalTwin/Fonts/NanumGothic.ttf");
    auto Composite=MakeShared<FCompositeFont>(FName(TEXT("NanumGothic")),FontFile,EFontHinting::Default,EFontLoadingPolicy::LazyLoad);
    const FSlateFontInfo Font(Composite,14),HeadingFont(Composite,17),Small(Composite,11);
    const FLinearColor Text(.92f,.95f,.98f),Muted(.58f,.68f,.78f),Blue(.2f,.72f,1.f),Orange(1.f,.55f,.2f);
    const TAttribute<bool> Editing=TAttribute<bool>::CreateLambda([this](){return CanEdit();});
    auto Button=[this,Font](const FString& Label,TFunction<void()> Action,TAttribute<bool> Enabled=true)->TSharedRef<SWidget>
    {return SNew(SButton).IsFocusable(false).IsEnabled(Enabled).ContentPadding(FMargin(9,7)).OnClicked_Lambda([this,Action](){Action();if(ViewportSurface)FSlateApplication::Get().SetKeyboardFocus(ViewportSurface.ToSharedRef());return FReply::Handled();})[SNew(STextBlock).Font(Font).Text(FText::FromString(Label))];};
    auto Card=[](TSharedRef<SWidget> Child)->TSharedRef<SWidget>{return SNew(SBorder).Padding(12).BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush")).BorderBackgroundColor(FLinearColor(.025f,.038f,.057f,.97f))[Child];};
    TSharedRef<SVerticalBox> Rows=SNew(SVerticalBox);
    auto Label=[&](const FString& Value,bool Heading=false){Rows->AddSlot().AutoHeight().Padding(0,Heading?9:4)[SNew(STextBlock).Font(Heading?HeadingFont:Font).ColorAndOpacity(Heading?Blue:Text).Text(FText::FromString(Value)).AutoWrapText(true)];};
    auto Dynamic=[&](TFunction<FString()> Get){Rows->AddSlot().AutoHeight().Padding(0,5)[SNew(STextBlock).Font(Font).ColorAndOpacity(Text).AutoWrapText(true).Text_Lambda([Get](){return FText::FromString(Get());})];};
    auto Number=[&](const FString& Caption,TFunction<double()> Get,TFunction<void(double)> Set,double Min,double Max,bool RobotSetting=false)
    {Rows->AddSlot().AutoHeight().Padding(0,4)[SNew(SHorizontalBox)+SHorizontalBox::Slot().FillWidth(1).Padding(0,0,8,0).VAlign(VAlign_Center)[SNew(STextBlock).Font(Font).AutoWrapText(true).Text(FText::FromString(Caption))]
        +SHorizontalBox::Slot().FillWidth(1)[SNew(SNumericEntryBox<double>).Font(Font).IsEnabled_Lambda([this,RobotSetting](){return CanEdit() || (RobotSetting && FixedProduction() && ChaosSimulation->CanRecover());}).AllowSpin(false).MinValue(Min).MaxValue(Max).MaxFractionalDigits(3)
            .Value_Lambda([Get]()->TOptional<double>{return Get();}).OnValueCommitted_Lambda([this,Generation,Get,Set,RobotSetting](double V,ETextCommit::Type Commit){if(Generation==PanelGeneration&&(CanEdit() || (RobotSetting && FixedProduction() && ChaosSimulation->CanRecover()))&&Commit!=ETextCommit::OnCleared&&!FMath::IsNearlyEqual(V,Get(),.00001))Set(V);})]];};
    auto Pair=[&](TSharedRef<SWidget> A,TSharedRef<SWidget> B){Rows->AddSlot().AutoHeight().Padding(0,4)[SNew(SHorizontalBox)+SHorizontalBox::Slot().FillWidth(1).Padding(0,0,3,0)[A]+SHorizontalBox::Slot().FillWidth(1).Padding(3,0,0,0)[B]];};

    // Top-level actions stay visible; property controls appear only for the active context.
    auto Top=SNew(SWrapBox).UseAllottedSize(true).InnerSlotPadding(FVector2D(0,4));
    if(ChaosSimulation)Top->AddSlot().Padding(0,0,10,0)[Button(TEXT("로봇 속도·설정"),[this](){
        bExperimentPanelOpen=!bExperimentPanelOpen;
        if(bExperimentPanelOpen&&RobotExperimentBaseline.IsEmpty())PinRobotBaseline();
        bNeedsPanel=true;
    })];
    Top->AddSlot().Padding(4,0,10,0).VAlign(VAlign_Center)[SNew(STextBlock).Font(HeadingFont).ColorAndOpacity(Text).Text_Lambda([this](){return FText::FromString(TEXT("공장 시뮬레이터  ·  ")+StateText()+(bDirty?TEXT("  • 미저장"):TEXT("")));})];
    if(FixedProduction()&&!bDoorOnlyPreview)
    {
        if(bAssembleRearSeatAsRow)Top->AddSlot().Padding(3,0)[Button(TEXT("연속 생산"),[this](){
            if(SupplyEnabled && SupplyMode==ESupplyMode::WhenWheelFree)return;
            SupplyMode=ESupplyMode::WhenWheelFree;if(!PendingVehicles)RequestVehicle();bNeedsPanel=true;},
            TAttribute<bool>::CreateLambda([this](){return RunState!=EFactoryRunState::Stopped && RunState!=EFactoryRunState::Fault &&
                !(SupplyEnabled && SupplyMode==ESupplyMode::WhenWheelFree);}))];
        Top->AddSlot().Padding(3,0)[Button(TEXT("2대 연속 생산"),[this](){StartTwoVehicleBatch();},
            TAttribute<bool>::CreateLambda([this](){return PendingVehicles==0 && (CanEdit()||RunState==EFactoryRunState::Complete);}))];
        Top->AddSlot()[Button(TEXT("차체 공급 +1"),[this](){RequestVehicle();})];
        Top->AddSlot().Padding(3,0)[Button(TEXT("로봇 편집"),[this](){OpenDetails(EFactoryDetailTab::Robots);})];
    }
    else Top->AddSlot().Padding(3,0)[Button(TEXT("실행"),[this](){if(!StartCycle()){RefreshInspection();OpenDetails(EFactoryDetailTab::Problems);}},Editing)];
    if(bUseAssemblyIntegration && ChaosSimulation)Top->AddSlot().Padding(3,0)[Button(FString::Printf(TEXT("배속 ×%d"),PlaybackRate),[this](){CyclePlaybackRate();})];
    if(bUseAssemblyIntegration && !ChaosSimulation)Top->AddSlot().Padding(3,0)[Button(TEXT("다음 공정"),[this](){SkipToNextProcess();},
        TAttribute<bool>::CreateLambda([this](){return !ChaosSimulation&&IsValid(TestAssemblyLine)&&TestAssemblyLine->CanSkipToNextProcess();}))];
    Top->AddSlot().Padding(3,0)[Button(TEXT("정지"),[this](){StopCycle();},TAttribute<bool>::CreateLambda([this](){return RunState>=EFactoryRunState::Approach&&RunState<=EFactoryRunState::Verify;}))];
    Top->AddSlot().Padding(3,0)[Button(TEXT("편집 복귀"),[this](){ResetCycle();},TAttribute<bool>::CreateLambda([this](){return !CanEdit();}))];
    Top->AddSlot().Padding(3,0)[Button(TEXT("실행 취소"),[this](){UndoEdit();},TAttribute<bool>::CreateLambda([this](){return CanUndo();}))];
    Top->AddSlot().Padding(3,0)[Button(TEXT("다시 실행"),[this](){RedoEdit();},TAttribute<bool>::CreateLambda([this](){return CanRedo();}))];
    Top->AddSlot().Padding(3,0)[Button(FixedProduction()?TEXT("공급·설정"):TEXT("공장·저장"),[this](){OpenDetails(EFactoryDetailTab::Layout);})];
    Top->AddSlot().Padding(3,0)[Button(TEXT("상황 시연"),[this](){OpenDetails(EFactoryDetailTab::Demo);})];
    if(ChaosSimulation&&!bDoorOnlyPreview)
        Top->AddSlot().Padding(3,0)[Button(TEXT("작업자 호출"),[this](){ChaosSimulation->CallSafetyWorker();},
            TAttribute<bool>::CreateLambda([this](){return ChaosSimulation&&ChaosSimulation->CanCallSafetyWorker();}))];
    if(bUseAssemblyIntegration)
    {
        auto OpenCloseup=[this](bool Door)
        {
            if(bWheelCloseupVisible&&IsDoorCloseup()==Door){ToggleWheelCloseup();return;}
            bCloseupDoorMode=Door;bWheelCloseupVisible=false;ToggleWheelCloseup();
        };
        if(!bDoorOnlyPreview)Top->AddSlot().Padding(3,0)[Button(TEXT("휠 근접 보기"),[OpenCloseup](){OpenCloseup(false);})];
        Top->AddSlot().Padding(3,0)[Button(TEXT("문 근접 보기"),[OpenCloseup](){OpenCloseup(true);})];
    }
    Top->AddSlot().Padding(3,0)[Button(TEXT("상세 정보"),[this](){Inspection().PanelOpen=!Inspection().PanelOpen;bNeedsPanel=true;})];

    if(Model.Tab==EFactoryDetailTab::Selection)
    {
        Label(TEXT("오브젝트"),true);
        auto Choices=MakeShared<TArray<TSharedPtr<FFactoryPanelChoice>>>();TSharedPtr<FFactoryPanelChoice> Initial;
        for(const auto& Id:InspectableObjects()){auto C=MakeShared<FFactoryPanelChoice>(Id,ObjectName(Id));Choices->Add(C);if(Id==CurrentObjectId())Initial=C;}
        Rows->AddSlot().AutoHeight().Padding(0,5)[SNew(SComboBox<TSharedPtr<FFactoryPanelChoice>>).OptionsSource(&Choices.Get()).InitiallySelectedItem(Initial).MaxListHeight(300)
            .OnGenerateWidget_Lambda([Choices,Font](TSharedPtr<FFactoryPanelChoice> C)->TSharedRef<SWidget>{return SNew(SBox).WidthOverride(300)[SNew(STextBlock).Font(Font).Text(FText::FromString(C->Label)).AutoWrapText(true)];})
            .OnSelectionChanged_Lambda([this,Choices,Generation](TSharedPtr<FFactoryPanelChoice> C,ESelectInfo::Type){if(C&&PanelGeneration==Generation)SelectObject(C->Id);})[
                SNew(STextBlock).Font(Font).AutoWrapText(true).Text(FText::FromString(CurrentObjectId().IsEmpty()?TEXT("이름으로 찾기…"):ObjectName(CurrentObjectId())))]];
        if(CurrentObjectId().IsEmpty())Label(TEXT("화면의 로봇·차체·부품을 클릭하거나 위 목록에서 선택하세요."));
        else
        {
            Label(ObjectName(CurrentObjectId()),true);
            Pair(Button(TEXT("선택 위치 보기 · F"),[this](){FocusSelected();}),Button(TEXT("선택 센서"),[this](){Inspection().ShowAllSensors=false;OpenDetails(EFactoryDetailTab::Sensors);}));
            if(const auto* Item=Selected())
            {
                const FString Id=Item->Id;
                if(Item->EffectiveTypeId().StartsWith(TEXT("assembly_")))
                {
                    if(bRobotPopup)Label(PendingTaskId.IsEmpty()?TEXT("① 차체의 초록색 작업 지점을 클릭하세요."):TEXT("② 연결할 실제 부품을 클릭하세요."));
                    else Rows->AddSlot().AutoHeight()[Button(TEXT("차체 지점 → 부품 연결"),[this,Id](){OpenRobotPopup(Id,FVector2D::ZeroVector);},Editing)];
                    for(const auto& T:Layout.Tasks)if(T.RobotId==Id){const FString TaskId=T.Id;const auto* S=FactoryTasks::Find(TaskId);Label((S?S->Label:TaskId)+TEXT(" ← ")+ObjectName(T.PartId));Rows->AddSlot().AutoHeight()[Button(TEXT("이 연결 해제"),[this,TaskId](){UnassignTask(TaskId);},Editing)];}
                    if(FixedProduction())
                    {
                        for(int32 Index=0;Index<Layout.Tasks.Num();++Index)
                        {
                            const auto& Task=Layout.Tasks[Index];if(Task.RobotId!=Id)continue;
                            const FString Key=Task.Id;
                            Rows->AddSlot().AutoHeight()[Button(Key+TEXT(" · 같은 로봇의 이전 작업보다 먼저"),[this,Id,Key](){
                                int32 Previous=INDEX_NONE;
                                for(int32 I=0;I<Layout.Tasks.Num();++I)if(Layout.Tasks[I].RobotId==Id){
                                    if(Layout.Tasks[I].Id==Key){if(Previous!=INDEX_NONE){BeginEdit();Layout.Tasks.Swap(Previous,I);FinishDiscreteEdit();bNeedsPanel=true;}break;}
                                    Previous=I;
                                }
                            },Editing)];
                        }
                    }
                    if(bRobotPopup)Dynamic([this](){return Status;});
                    if(bRobotPopup)Rows->AddSlot().AutoHeight().Padding(0,5)[Button(TEXT("연결 모드 종료 · Esc"),[this](){CloseRobotPopup();})];
                }
                if(FixedProduction()&&Item->Kind==EFactoryItemKind::ArticulatedRobot)
                {
                    Label(TEXT("부품별 고속 모드"),true);
                    TArray<FString> Sources;
                    if(AFactoryCabinArm::IsHandler(Item->TypeId))
                        Sources=Item->Robot.CabinPorts.IsSet()?Item->Robot.CabinPorts.GetValue():
                            CabinPortsFor(Item->TypeId);
                    else for(const auto& T:Layout.Tasks)if(T.RobotId==Id)Sources.AddUnique(T.PartId.IsEmpty()?TEXT("part_")+T.Id:T.PartId);
                    for(const FString& Source:Sources)
                    {
                        const bool Fast=Item->Robot.FastParts.Contains(Source);
                        Rows->AddSlot().AutoHeight().Padding(0,2)[Button(ObjectName(Source)+(Fast?TEXT(" · 고속 켜짐"):TEXT(" · 고속 꺼짐")),
                            [this,Id,Source](){
                                if(auto* I=Layout.Find(Id))
                                {
                                    if(CanEdit())BeginEdit();
                                    if(!I->Robot.FastParts.Remove(Source))I->Robot.FastParts.Add(Source);
                                    if(CanEdit())FinishDiscreteEdit();else RefreshDirty();
                                    bNeedsPanel=true;
                                }
                            })];
                    }
                    Label(TEXT("고속 모드는 경로와 하중 여유가 확인된 구간에서만 적용합니다. 파지와 장착 상태는 센서로 확인합니다."));
                    Label(TEXT("로봇 설정"),true);
                    auto Setting=[&](const TCHAR* Text,double FFactoryRobotSettings::*Member,double Min,double Max)
                    {
                        Number(Text,[this,Id,Member](){const auto* I=Layout.Find(Id);return I?(I->Robot.*Member):0.;},
                            [this,Id,Member,Min,Max](double Value){
                                if(auto* I=Layout.Find(Id);I && (CanEdit() || ChaosSimulation->CanRecover()) && FMath::IsFinite(Value))
                                {
                                    if(CanEdit())BeginEdit();
                                    I->Robot.*Member=FMath::Clamp(Value,Min,Max);
                                    if(CanEdit())FinishDiscreteEdit();else RefreshDirty();
                                }
                            },Min,Max,true);
                    };
                    Setting(TEXT("운반 속도 비율"),&FFactoryRobotSettings::Travel,0.1,1.0);
                    Setting(TEXT("접근 속도 비율"),&FFactoryRobotSettings::Approach,0.1,1.0);
                    Setting(TEXT("후퇴 속도 비율"),&FFactoryRobotSettings::Return,0.1,1.0);
                    Dynamic([this,Id](){
                        double Command,Observed,Fraction;FString Stage;bool Linear;
                        if(!ChaosSimulation || !ChaosSimulation->RobotTelemetry(Id,Command,Observed,Fraction,Stage,Linear))
                            return FString(TEXT("속도 관측 · 실행 중 표시"));
                        return FString::Printf(TEXT("%s · 적용 %.0f%%\n%s %.1f %s · 실측 %.1f %s"),*Stage,Fraction*100.,
                            Linear?TEXT("이송 속도 상한"):TEXT("관절 명령 최고"),Command,Linear?TEXT("cm/s"):TEXT("°/s"),
                            Observed,Linear?TEXT("cm/s"):TEXT("°/s"));
                    });
                    Setting(TEXT("위치 허용오차 (mm)"),&FFactoryRobotSettings::PositionMm,0.1,5.0);
                    Setting(TEXT("각도 허용오차 (°)"),&FFactoryRobotSettings::AngleDeg,0.05,1.0);
                    if(Item->TypeId==TEXT("glazing_robot")||Item->TypeId.Contains(TEXT("door")))
                        Setting(TEXT("흡착 차압 (Pa)"),&FFactoryRobotSettings::VacuumPa,0.,100000.);
                    else
                    {
                        Setting(TEXT("접촉 마찰계수"),&FFactoryRobotSettings::Friction,0.,2.);
                        Setting(TEXT("그리퍼 법선 파지력 (N)"),&FFactoryRobotSettings::GripN,0.,10000.);
                    }
                    Rows->AddSlot().AutoHeight()[Button(Item->Robot.SensorsConnected?TEXT("센서 연결됨 · 분리"):TEXT("센서 분리됨 · 연결"),
                        [this,Id](){if(auto* I=Layout.Find(Id)){if(CanEdit())BeginEdit();I->Robot.SensorsConnected=!I->Robot.SensorsConnected;
                            if(CanEdit())FinishDiscreteEdit();else RefreshDirty();bNeedsPanel=true;}},
                        TAttribute<bool>::CreateLambda([this](){return CanEdit()||ChaosSimulation->CanRecover();}))];
                    if(AFactoryCabinArm::IsHandler(Item->TypeId))
                    {
                        const auto Required=CabinPortsFor(Item->TypeId);
                        const auto Current=Item->Robot.CabinPorts.IsSet()?Item->Robot.CabinPorts.GetValue():Required;
                        Label(TEXT("부품 → 전용 장착점 · 실행 순서"),true);
                        for(const FString& P:Required)
                        {
                            const int32 Index=Current.IndexOfByKey(P);
                            const FString Caption=Index==INDEX_NONE?TEXT("미할당 · "):FString::Printf(TEXT("%d · "),Index+1);
                            Pair(Button(Caption+ObjectName(P),[this,Id,P,Current](){
                                if(auto* I=Layout.Find(Id)){auto Order=Current;if(!Order.Remove(P))Order.Add(P);
                                    BeginEdit();I->Robot.CabinPorts=MoveTemp(Order);FinishDiscreteEdit();bNeedsPanel=true;}
                            },Editing),Button(TEXT("순서 앞으로"),[this,Id,Index,Current](){
                                if(auto* I=Layout.Find(Id);I&&Index>0){auto Order=Current;
                                    if(Order[Index].Contains(TEXT("Seat_Front"))!=Order[Index-1].Contains(TEXT("Seat_Front")))return;
                                    BeginEdit();Order.Swap(Index,Index-1);I->Robot.CabinPorts=MoveTemp(Order);FinishDiscreteEdit();bNeedsPanel=true;}
                            },Editing));
                        }
                    }
                }
                if(!FixedProduction())
                {
                Label(TEXT("배치"),true);
                Number(TEXT("X 위치 (m)"),[this](){return Selected()?Selected()->Position.X/100:0.;},[this,Id](double V){if(SelectedId==Id&&Selected())SetSelectedPosition(V,Selected()->Position.Y/100);},-1000,1000);
                Number(TEXT("Y 위치 (m)"),[this](){return Selected()?Selected()->Position.Y/100:0.;},[this,Id](double V){if(SelectedId==Id&&Selected())SetSelectedPosition(Selected()->Position.X/100,V);},-1000,1000);
                Number(TEXT("방향 (°)"),[this](){return Selected()?Selected()->Yaw:0.;},[this,Id](double V){if(SelectedId==Id)SetSelectedYaw(V);},-360,360);
                if(Item->Kind==EFactoryItemKind::Zone)
                {
                    Number(TEXT("길이 (m)"),[this](){return Selected()?Selected()->Size.X/100:0.;},[this,Id](double V){if(SelectedId==Id&&Selected())SetSelectedSize(V,Selected()->Size.Y/100);},.2,200);
                    Number(TEXT("너비 (m)"),[this](){return Selected()?Selected()->Size.Y/100:0.;},[this,Id](double V){if(SelectedId==Id&&Selected())SetSelectedSize(Selected()->Size.X/100,V);},.2,200);
                    auto Roles=SNew(SWrapBox).UseAllottedSize(true);for(const TCHAR* RoleId:{TEXT("work"),TEXT("supply"),TEXT("buffer"),TEXT("walkway"),TEXT("rework"),TEXT("reserve")}){const FString R=RoleId;Roles->AddSlot().Padding(0,3,4,0)[Button(FactoryRoleLabel(R),[this,R](){SetSelectedRole(R);},Editing)];}Rows->AddSlot().AutoHeight()[Roles];
                }
                Label(TEXT("표시 이름"),true);auto Draft=MakeShared<FFactoryNameDraft>();Draft->ItemId=Id;Draft->Korean=Item->NameKo;Draft->English=Item->NameEn;
                Rows->AddSlot().AutoHeight().Padding(0,3)[SNew(SEditableTextBox).Font(Font).IsEnabled(Editing).Text(FText::FromString(Draft->Korean)).HintText(FText::FromString(TEXT("한국어 이름"))).OnTextChanged_Lambda([Draft](const FText& V){Draft->Korean=V.ToString();})];
                Rows->AddSlot().AutoHeight().Padding(0,3)[SNew(SEditableTextBox).Font(Font).IsEnabled(Editing).Text(FText::FromString(Draft->English)).HintText(FText::FromString(TEXT("영어 이름"))).OnTextChanged_Lambda([Draft](const FText& V){Draft->English=V.ToString();})];
                Pair(Button(TEXT("이름 적용"),[this,Draft,Generation](){if(Generation==PanelGeneration&&SelectedId==Draft->ItemId)SetSelectedName(Draft->Korean.TrimStartAndEnd(),Draft->English.TrimStartAndEnd());},Editing),Button(TEXT("오브젝트 삭제"),[this](){DeleteSelected();},Editing));
                }
                if(!bUseAssemblyIntegration)Rows->AddSlot().AutoHeight()[Button(TEXT("작업 연결"),[this](){BindSelected();},Editing)];
            }
            else
            {
                Dynamic([this](){const FBox B=ObjectBounds(CurrentObjectId());return B.IsValid?FString::Printf(TEXT("중심 위치\nX %.3fm   Y %.3fm   Z %.3fm"),B.GetCenter().X/100,B.GetCenter().Y/100,B.GetCenter().Z/100):TEXT("오브젝트를 찾을 수 없습니다.");});
                Label(CurrentObjectId().StartsWith(TEXT("part_"))?TEXT("편집 모드에서 직접 드래그하여 공급 위치를 옮길 수 있습니다."):TEXT("현재 이 오브젝트는 조회만 가능합니다."));
            }
        }
    }
    else if(Model.Tab==EFactoryDetailTab::Robots)
    {
        Label(TEXT("편집할 로봇"),true);
        for(const auto& Item:Layout.Items)
        {
            if(Item.Kind!=EFactoryItemKind::ArticulatedRobot)continue;
            const FString Id=Item.Id;
            Rows->AddSlot().AutoHeight().Padding(0,3)[Button(ObjectName(Id),[this,Id](){SelectObject(Id);FocusSelected();})];
        }
        if(!CanEdit())Label(FixedProduction() && ChaosSimulation->CanRecover()?TEXT("정지 중에는 담당 로봇의 공정 설정을 수정할 수 있습니다."):TEXT("생산 운전 중 · 고속 설정은 다음 부품에 적용됩니다."));
        Pair(Button(TEXT("로봇 설정 저장"),[this](){SaveLayout(TEXT("A"));},Editing),
            Button(TEXT("설정 불러오기"),[this](){LoadLayout(TEXT("A"));},Editing));
    }
    else if(Model.Tab==EFactoryDetailTab::Problems)
    {
        Label(TEXT("배치·실행 문제"),true);
        if(Model.Issues.IsEmpty())Label(TEXT("현재 감지된 문제 없음\n실행 시 도달·센서 조건을 추가로 확인합니다."));
        for(const auto& I:Model.Issues)
        {
            Label((I.Level==EFactoryIssueLevel::Error?TEXT("! "):TEXT("△ "))+I.Summary,true);
            Label(TEXT("로봇: ")+(I.RobotId.IsEmpty()?TEXT("미할당 또는 해당 없음"):ObjectName(I.RobotId))+TEXT("\n부품: ")+(I.PartId.IsEmpty()?TEXT("해당 없음"):ObjectName(I.PartId))+TEXT("\n공정: ")+(FactoryTasks::Find(I.TaskId)?FactoryTasks::Find(I.TaskId)->Label:TEXT("공통 라인")));
            Label(I.Detail);Label(I.Remedy);const FString Id=I.Id;Rows->AddSlot().AutoHeight().Padding(0,3,0,12)[Button(TEXT("문제 위치 보기"),[this,Id](){FocusIssue(Id);})];
        }

    }
    else if(Model.Tab==EFactoryDetailTab::Process){Label(TEXT("공정 진행"),true);Dynamic([this](){return ProcessDetails();});}
    else if(Model.Tab==EFactoryDetailTab::Results){Label(TEXT("작업 결과"),true);Dynamic([this](){return ResultDetails();});}
    else if(Model.Tab==EFactoryDetailTab::Demo)
    {
        Label(TEXT("상황 시연"),true);
        if(bUseAssemblyIntegration&&ChaosSimulation)
        {
            Label(TEXT("Chaos 물리 모드 · 이전 좌표 주입형 사고 시연은 사용하지 않습니다."));
            Label(TEXT("Play 중 로봇이 움직일 때 상단 '작업자 호출'을 누르면 해당 로봇의 안전 구역 경계를 지나갑니다."));
            Dynamic([this](){return ChaosSimulation->SafetyWorkerSummary();});
            Rows->AddSlot().AutoHeight()[Button(TEXT("정상 조건 준비"),[this](){if(IsValid(TestAssemblyLine)){TestAssemblyLine->ConfigureIncidentDemo(0);ResetCycle();}},Editing)];
            Label(TEXT("질량·힘·진공·센서 주기는 FactoryRuntime / ChaosSimulation에서 설정합니다. 기존 시연 프리셋은 재검증 전까지 미지원입니다."));
        }
        else if(bUseAssemblyIntegration)
        {
            Label(TEXT("상황 선택 후 실행 · 다음 공정은 앞 공정을 건너뛰고 바로 시작합니다."));
            Dynamic([this](){return IsValid(TestAssemblyLine)?TestAssemblyLine->SituationSummary():TEXT("라인 연결 없음");});
            Rows->AddSlot().AutoHeight().Padding(0,4)[Button(TEXT("무작위 상황"),[this](){
                if(IsValid(TestAssemblyLine)&&TestAssemblyLine->SelectRandomSituation())ResetCycle();},Editing)];
            Dynamic([this](){return IsValid(TestAssemblyLine)?FString::Printf(TEXT("정상 %.0f%% · 돌발상황 %.0f%%"),
                TestAssemblyLine->NormalSituationProbability*100,(1-TestAssemblyLine->NormalSituationProbability)*100):FString();});
            auto Cases=SNew(SWrapBox).UseAllottedSize(true);
            for(const auto& Case:AssemblySituations::Catalog())
            {
                const int32 Preset=Case.Preset;
                Cases->AddSlot().Padding(0,3,4,0)[Button(Case.Label,[this,Preset](){
                    if(IsValid(TestAssemblyLine)&&TestAssemblyLine->ConfigureIncidentDemo(Preset))ResetCycle();},Editing)];
            }
            Rows->AddSlot().AutoHeight()[Cases];
            Dynamic([this](){return IsValid(TestAssemblyLine)?TestAssemblyLine->SkippedProcessSummary():FString();});
            Label(TEXT("파지 사고 대상"),true);
            auto Targets=SNew(SWrapBox).UseAllottedSize(true);
            const TCHAR* Names[]={TEXT("왼쪽 앞"),TEXT("왼쪽 뒤"),TEXT("오른쪽 앞"),TEXT("오른쪽 뒤")};
            for(int Target=0;Target<4;++Target)
                Targets->AddSlot().Padding(0,3,4,0)[Button(Names[Target],[this,Target](){
                    if(TestAssemblyLine&&TestAssemblyLine->WheelCell)TestAssemblyLine->WheelCell->GripIncidentWheelIndex=Target;},Editing)];
            Rows->AddSlot().AutoHeight()[Targets];
            Dynamic([this](){const TCHAR* Names[]={TEXT("왼쪽 앞"),TEXT("왼쪽 뒤"),TEXT("오른쪽 앞"),TEXT("오른쪽 뒤")};
                return TestAssemblyLine&&TestAssemblyLine->WheelCell?FString(TEXT("대상: "))+Names[FMath::Clamp(TestAssemblyLine->WheelCell->GripIncidentWheelIndex,0,3)]:FString();});
            Label(TEXT("사건 기록"),true);
            Dynamic([this](){return IsValid(TestAssemblyLine)&&IsValid(TestAssemblyLine->WheelCell)?TestAssemblyLine->WheelCell->GetIncidentSummary(3):TEXT("대기");});
        }
        else
        {
            const TCHAR* Names[]={TEXT("센서 정상"),TEXT("부품 누락"),TEXT("통신 끊김"),TEXT("파지 실패"),TEXT("위치 변화"),TEXT("물리 파지 정상"),TEXT("저마찰")};
            for(int32 Kind=0;Kind<UE_ARRAY_COUNT(Names);++Kind)
                Rows->AddSlot().AutoHeight().Padding(0,3)[Button(Names[Kind],[this,Kind](){if(WheelProcess)WheelProcess->StartFeatureCheck(Kind);},Editing)];
            Rows->AddSlot().AutoHeight()[Button(TEXT("공급·통신·그리퍼 복원"),[this](){if(WheelProcess)WheelProcess->RestoreFeatureInputs();})];
            Rows->AddSlot().AutoHeight()[Button(TEXT("운반 중 위치 센서 차단"),[this](){if(WheelProcess)WheelProcess->InterruptFeaturePose();})];
            Rows->AddSlot().AutoHeight()[Button(TEXT("장착 중 허브 센서 차단"),[this](){if(WheelProcess)WheelProcess->InterruptHubSensor();})];
        }
    }
    else if(Model.Tab==EFactoryDetailTab::Sensors)
    {
        Label(TEXT("센서 모니터"),true);
        if(bUseAssemblyIntegration&&ChaosSimulation)
        {
            Rows->AddSlot().AutoHeight()[SNew(SCheckBox)
                .IsChecked_Lambda([this](){return bShowTravelDepth?ECheckBoxState::Checked:ECheckBoxState::Unchecked;})
                .OnCheckStateChanged_Lambda([this](ECheckBoxState State){bShowTravelDepth=State==ECheckBoxState::Checked;})
                [SNew(STextBlock).Font(Font).Text(FText::FromString(TEXT("전체 로봇 · 깊이 광선과 장애물 표시")))]];
            Dynamic([this](){return DepthMonitor();});
            Label(TEXT("손목 카메라는 픽업 부품과 차체 기준을 촬영합니다. 카메라 X는 깊이, Y는 오른쪽, Z는 위쪽입니다. 장착 오차와 파지 반력은 Chaos에서 별도로 측정합니다."));
            Label(TEXT("센서 이상 시연 · 실행 후 입력 변경"),true);
            auto SensorActions=SNew(SWrapBox).UseAllottedSize(true);
            const TCHAR* SensorModes[]={TEXT("입력 정상 복원"),TEXT("관측 끊김"),TEXT("전달 지연 300ms"),TEXT("보조 표시 오차 +10mm")};
            for(int32 Mode=0;Mode<4;++Mode)
                SensorActions->AddSlot().Padding(0,2,4,2)
                    [Button(SensorModes[Mode],[this,Mode](){ChaosSimulation->SetSensorDemo(Mode);},
                        TAttribute<bool>::CreateLambda([this](){return ChaosSimulation&&ChaosSimulation->IsPrepared();}))];
            Rows->AddSlot().AutoHeight()[SensorActions];
            Dynamic([this](){return ChaosSimulation->SensorDemoSummary();});
            Label(TEXT("끊김·지연은 마지막 유효 관측의 만료로 중단됩니다. 표시 오차는 다음 보조 기록에만 적용되며 조립 목표를 바꾸지 않습니다. 편집 복귀 시 시연 입력은 초기화됩니다."));
            Rows->AddSlot().AutoHeight().Padding(0,4)[SNew(SCheckBox)
                .IsChecked_Lambda([this](){return ChaosSimulation->bPublishMeasurements?ECheckBoxState::Checked:ECheckBoxState::Unchecked;})
                .OnCheckStateChanged_Lambda([this](ECheckBoxState V){ChaosSimulation->bPublishMeasurements=V==ECheckBoxState::Checked;})
                [SNew(STextBlock).Font(Font).Text(FText::FromString(TEXT("자세 센서 전달 (끄면 측정 만료로 공정 중단)")))]];
        }
        else if(bUseAssemblyIntegration)
        {
            Dynamic([this](){return DemoEvidenceText(IsValid(TestAssemblyLine)?TestAssemblyLine->WheelCell.Get():nullptr);});
            Rows->AddSlot().AutoHeight().Padding(0,4)[SNew(SCheckBox)
                .IsChecked_Lambda([this](){return IsValid(TestAssemblyLine)&&TestAssemblyLine->bShowSensorVisualization?ECheckBoxState::Checked:ECheckBoxState::Unchecked;})
                .OnCheckStateChanged_Lambda([this](ECheckBoxState V){if(IsValid(TestAssemblyLine))TestAssemblyLine->SetSensorVisualization(V==ECheckBoxState::Checked);})
                [SNew(STextBlock).Font(Font).Text(FText::FromString(TEXT("센서·접촉 위치 표시 (측정은 계속)")))]];
            Rows->AddSlot().AutoHeight().Padding(0,4)[SNew(SCheckBox)
                .IsEnabled(Editing)
                .IsChecked_Lambda([this](){return IsValid(TestAssemblyLine)&&IsValid(TestAssemblyLine->WheelCell)&&TestAssemblyLine->WheelCell->bLaserScanFrontLeftHub?ECheckBoxState::Checked:ECheckBoxState::Unchecked;})
                .OnCheckStateChanged_Lambda([this](ECheckBoxState V){if(IsValid(TestAssemblyLine)&&IsValid(TestAssemblyLine->WheelCell))TestAssemblyLine->WheelCell->bLaserScanFrontLeftHub=V==ECheckBoxState::Checked;})
                [SNew(STextBlock).Font(Font).Text(FText::FromString(TEXT("왼쪽 앞 휠 레이저 3단계 검사")))]];
            Dynamic([this](){return IsValid(TestAssemblyLine)&&IsValid(TestAssemblyLine->WheelCell)?TestAssemblyLine->WheelCell->GetLaserInspectionSummary():TEXT("휠 검사 연결 없음");});
        }
        else
        {
            Rows->AddSlot().AutoHeight()[SNew(SCheckBox).IsChecked_Lambda([this](){return WheelProcess&&WheelProcess->bShowSensors?ECheckBoxState::Checked:ECheckBoxState::Unchecked;})
                .OnCheckStateChanged_Lambda([this](ECheckBoxState V){if(WheelProcess)WheelProcess->bShowSensors=V==ECheckBoxState::Checked;})
                [SNew(STextBlock).Font(Font).Text(FText::FromString(TEXT("센서·휠 중심 표시")))]];
        }
        Pair(Button(TEXT("모든 센서"),[this](){Inspection().ShowAllSensors=true;bNeedsPanel=true;}),Button(TEXT("선택 대상만"),[this](){Inspection().ShowAllSensors=false;bNeedsPanel=true;}));
        auto ValueText=[this](const FString& Id){const auto* C=Inspection().Sensors.Find(Id);if(!C)return FString(TEXT("연결 정보 없음"));const auto& V=C->Latest;
            if(V.ExposureRecord && V.Connected && V.Valid)
                return FString::Printf(TEXT("%s · %.3f %s · 촬영 %.2f초"),*V.Label,V.Value,*V.Unit,V.SampleTime);
            const TCHAR* State=V.State()==EFactorySampleState::Disconnected?TEXT("미연결"):V.State()==EFactorySampleState::Invalid?TEXT("측정 무효"):V.State()==EFactorySampleState::Stale?TEXT("오래된 측정"):TEXT("측정 유효");
            return V.Label+TEXT(" · ")+State+(V.State()==EFactorySampleState::Valid?FString::Printf(TEXT("  %.3f %s"),V.Value,*V.Unit):TEXT("  —"));};
        Dynamic([this,ValueText](){const auto* C=Inspection().Sensors.Find(Inspection().SelectedChannel);return ValueText(Inspection().SelectedChannel)+(C?TEXT("\n출처: ")+C->Latest.Source+TEXT("\n대상: ")+ObjectName(C->Latest.ObjectId):FString());});
        Rows->AddSlot().AutoHeight().Padding(0,5)[SNew(SFactorySensorChart).Model(InspectionState)];
                Dynamic([this](){const auto* C=Inspection().Sensors.Find(Inspection().SelectedChannel);if(!C||C->History.IsEmpty())return FString(TEXT("측정 이력 없음"));double Min=DBL_MAX,Max=-DBL_MAX;for(const auto& P:C->History)if(P.Valid){Min=FMath::Min(Min,P.Value);Max=FMath::Max(Max,P.Value);}return Min>Max?FString(TEXT("유효 측정 이력 없음")):FString::Printf(TEXT("%.2f–%.2f초 · %.3f–%.3f %s\n세로축 자동 범위 · 최대 180회\n무효 측정은 선을 연결하지 않음"),C->History[0].Time,C->History.Last().Time,Min,Max,*C->Latest.Unit);});
        TArray<FString> Channels;Model.Sensors.GetKeys(Channels);Channels.Sort();int Shown=0;
        for(const FString& Id:Channels){const auto& C=Model.Sensors[Id];const auto* Task=Layout.Tasks.FindByPredicate([&](const auto& T){return T.Id==C.Latest.TaskId;});const bool PartChannel=Task&&(Task->PartId.IsEmpty()?TEXT("part_")+Task->Id:Task->PartId)==CurrentObjectId();if(!Model.ShowAllSensors&&C.Latest.ObjectId!=CurrentObjectId()&&!PartChannel&&!Id.StartsWith(TEXT("extension.")))continue;++Shown;
            Rows->AddSlot().AutoHeight().Padding(0,4)[SNew(SButton).IsFocusable(false).ContentPadding(7).OnClicked_Lambda([this,Id](){Inspection().SelectedChannel=Id;return FReply::Handled();})[
                SNew(STextBlock).Font(Font).AutoWrapText(true).Text_Lambda([this,ValueText,Id](){const auto* Channel=Inspection().Sensors.Find(Id);return FText::FromString(ValueText(Id)+(Channel&&!Channel->Latest.ObjectId.IsEmpty()?TEXT("\n")+ObjectName(Channel->Latest.ObjectId):FString()));})]];}
        if(!Shown)Label(TEXT("이 오브젝트에 연결된 센서가 없습니다."));
    }
    else if(!FixedProduction())
    {
        Label(TEXT("공장·보기"),true);
        Pair(Button(TEXT("전체 보기"),[this](){FitView();}),Button(TEXT("작업 구역 보기"),[this](){FocusWorkcell();}));
        Pair(Button(TEXT("평면 / 입체"),[this](){ToggleView();}),Button(TEXT("공장 테두리 선택"),[this](){SelectHall();FitView();},Editing));
        Number(TEXT("공장 길이 (m)"),[this](){return Layout.LengthCm/100;},[this](double V){SetHallSize(V,Layout.WidthCm/100);},12,200);
        Number(TEXT("공장 너비 (m)"),[this](){return Layout.WidthCm/100;},[this](double V){SetHallSize(Layout.LengthCm/100,V);},12,120);
        Rows->AddSlot().AutoHeight().Padding(0,5)[SNew(SCheckBox).IsChecked_Lambda([this](){return bRouteVisible?ECheckBoxState::Checked:ECheckBoxState::Unchecked;}).OnCheckStateChanged_Lambda([this](ECheckBoxState V){SetRouteVisible(V==ECheckBoxState::Checked);})[SNew(STextBlock).Font(Font).Text(FText::FromString(TEXT("공정 흐름 표시")))]];
        Label(TEXT("배치 저장"),true);Label(TEXT("A/B는 서로 다른 배치 저장 슬롯입니다. 같은 슬롯 저장 시 덮어씁니다."));
        Pair(Button(TEXT("A 저장"),[this](){SaveLayout(TEXT("A"));},Editing),Button(TEXT("A 불러오기"),[this](){LoadLayout(TEXT("A"));},Editing));
        Pair(Button(TEXT("B 저장"),[this](){SaveLayout(TEXT("B"));},Editing),Button(TEXT("B 불러오기"),[this](){LoadLayout(TEXT("B"));},Editing));
        Rows->AddSlot().AutoHeight()[Button(TEXT("기본 배치로 복원"),[this](){RestoreDefault();},Editing)];
        Label(TEXT("공정 흐름 편집"),true);Dynamic([this](){return RouteText();});
        Pair(Button(TEXT("선택 구역 추가"),[this](){RouteAppendSelected();},Editing),Button(TEXT("순서에서 제외"),[this](){RouteRemoveSelected();},Editing));
        Pair(Button(TEXT("앞 순서로"),[this](){RouteMoveSelected(-1);},Editing),Button(TEXT("뒤 순서로"),[this](){RouteMoveSelected(1);},Editing));
        Number(TEXT("곡선 굽힘 (m)"),[this](){return Layout.RouteBendCm/100;},[this](double V){SetRouteBend(V*100);},-20,20);
        Label(TEXT("흐름선은 순서 표시이며 실제 운반 경로가 아닙니다."));
    }

    else
    {
        if(ChaosSimulation)
        {
            Label(TEXT("Chaos 물리 조건"),true);
            Label(TEXT("편집 중 변경 · 다음 실행에 적용. 로봇별 속도·파지 설정은 로봇을 선택하세요."));
            for(const auto& P:FactoryExperimentParameters())
                Number(P.Label,[this,P](){return ChaosSimulation.Get()->*P.Member;},
                    [this,P](double V){if(CanEdit()&&FMath::IsFinite(V)){
                        ChaosSimulation.Get()->*P.Member=FMath::Clamp(V,P.Min,P.Max);
                        ChaosSimulation->ExperimentSettingsStatus=TEXT("조건 변경됨 · 다음 실행에 적용 / 저장 필요");}},P.Min,P.Max);
            Pair(Button(TEXT("조건 저장"),[this](){ChaosSimulation->SaveExperimentSettings();},Editing),
                Button(TEXT("불러오기"),[this](){ChaosSimulation->LoadExperimentSettings();},Editing));
            Dynamic([this](){return ChaosSimulation->ExperimentSettingsStatus;});
            Label(TEXT("접촉 마찰은 생성된 차체·부품·운반대에 적용됩니다. 그리퍼 유지용 마찰계수는 로봇별 설정입니다."));
        }
        auto ModeButton=[&](const TCHAR* Name,ESupplyMode Mode){Rows->AddSlot().AutoHeight()[Button(Name,[this,Mode](){SupplyMode=Mode;NextSupply=SupplyClock+SupplyPeriod;bNeedsPanel=true;})];};
        Label(TEXT("차체 공급"),true);
        ModeButton(TEXT("수동 공급"),ESupplyMode::Manual);
        ModeButton(TEXT("주기 자동 공급"),ESupplyMode::Periodic);
        ModeButton(TEXT("완성차 반출 후 공급"),ESupplyMode::OnCompletion);
        if(bAssembleRearSeatAsRow)
        {
            const bool Paced=Layout.P2PitchCm<=0. && FParse::Param(FCommandLine::Get(),TEXT("FactoryP2Performance")) &&
                !FParse::Param(FCommandLine::Get(),TEXT("FactoryImmediateSupply"));
            ModeButton(Paced?TEXT("연속 공급 · 앞차 시트 완료 후 투입"):TEXT("휠 공정이 비면 자동 공급"),ESupplyMode::WhenWheelFree);
        }
        Number(TEXT("자동 공급 주기 (초)"),[this](){return SupplyPeriod;},[this](double V){SupplyPeriod=FMath::Clamp(V,1.,3600.);NextSupply=SupplyClock+SupplyPeriod;},1,3600);
        Dynamic([this](){return FString::Printf(TEXT("%s · 대기 %d대 · 반출 %d대"),SupplyMode==ESupplyMode::Manual?TEXT("수동"):SupplyMode==ESupplyMode::Periodic?TEXT("주기 자동"):SupplyMode==ESupplyMode::WhenWheelFree?TEXT("연속 공급"):TEXT("완성 후 공급"),PendingVehicles,ExitedVehicles);});
        Label(TEXT("기본 생산라인"),true);
        Pair(Button(TEXT("로봇 설정 저장"),[this](){SaveLayout(TEXT("A"));},Editing),Button(TEXT("설정 불러오기"),[this](){LoadLayout(TEXT("A"));},Editing));
        Pair(Button(TEXT("전체 보기"),[this](){FitView();}),Button(TEXT("작업장 보기"),[this](){FocusWorkcell();}));
    }

    auto Palette=SNew(SVerticalBox);auto PaletteTop=SNew(SHorizontalBox);
    PaletteTop->AddSlot().AutoWidth()[Button(Model.PaletteOpen?TEXT("추가 도구 접기"):TEXT("설비·구역 추가"),[this](){Inspection().PaletteOpen=!Inspection().PaletteOpen;bNeedsPanel=true;})];
    PaletteTop->AddSlot().AutoWidth().Padding(8,0)[SNew(SCheckBox).IsEnabled(Editing).IsChecked_Lambda([this](){return bSnap?ECheckBoxState::Checked:ECheckBoxState::Unchecked;}).OnCheckStateChanged_Lambda([this](ECheckBoxState V){bSnap=V==ECheckBoxState::Checked;})[SNew(STextBlock).Font(Font).Text(FText::FromString(TEXT("25cm 격자 맞춤")))]];
    PaletteTop->AddSlot().FillWidth(1).VAlign(VAlign_Center).Padding(12,0)[SNew(STextBlock).Font(Small).ColorAndOpacity(Muted).AutoWrapText(true).Text_Lambda([this](){return FText::FromString(PendingTypeId.IsEmpty()?TEXT("선택·이동: 좌클릭   카메라: 휠클릭 / 우클릭   초점: F"):TEXT("바닥을 클릭해 배치 · 구역은 드래그 · Esc 취소"));})];
    Palette->AddSlot().AutoHeight()[PaletteTop];
    Palette->AddSlot().AutoHeight().Padding(0,5)[SNew(STextBlock).Font(Small).ColorAndOpacity(Muted).OverflowPolicy(ETextOverflowPolicy::Ellipsis).Text_Lambda([this](){return FText::FromString(Status);})];
    if(!FixedProduction()&&Model.PaletteOpen)
    {auto Cards=SNew(SHorizontalBox);EnsureRegistry();for(const auto& D:Registry->All())if(IsPaletteTypeAllowed(D->TypeId.ToString())&&D->TypeId!=TEXT("assembly_wheel_right"))
        {const FString Id=D->TypeId.ToString();Cards->AddSlot().AutoWidth().Padding(0,6,8,0)[Button(Id==TEXT("assembly_wheel_left")?TEXT("＋ 휠 작업 로봇"):TEXT("＋ ")+D->NameKo,[this,Id](){BeginPlacement(Id);},Editing)];}
        Palette->AddSlot().AutoHeight()[SNew(SScrollBox).Orientation(Orient_Horizontal)+SScrollBox::Slot()[Cards]];}
    auto Chip=SNew(SVerticalBox);
    if(ChaosSimulation)Chip->AddSlot().AutoHeight().Padding(0,3)
        [SNew(STextBlock).Font(Small).ColorAndOpacity(FLinearColor(1.f,.7f,.2f)).AutoWrapText(true)
            .Text_Lambda([this](){return FText::FromString(ChaosSimulation->WheelRecoverySummary());})];
    Chip->AddSlot().AutoHeight()[SNew(STextBlock).Font(Font).ColorAndOpacity(Blue).AutoWrapText(true).Text_Lambda([this](){return FText::FromString(CurrentObjectId().IsEmpty()?TEXT("오브젝트를 선택하세요"):TEXT("선택됨 · ")+ObjectName(CurrentObjectId()));})];
    Chip->AddSlot().AutoHeight().Padding(0,5)[SNew(STextBlock).Font(Small).ColorAndOpacity(Muted).Text(FText::FromString(TEXT("파랑: 선택  /  주황: 문제  /  빨강: 확인 중")))];
    Chip->AddSlot().AutoHeight()[SNew(SButton).IsFocusable(false).OnClicked_Lambda([this](){OpenDetails(EFactoryDetailTab::Problems);return FReply::Handled();})[
        SNew(STextBlock).Font(Font).ColorAndOpacity(Orange).Text_Lambda([this](){return FText::FromString(FString::Printf(TEXT("문제 %d건 · 상세 보기"),Inspection().Issues.Num()));})]];
    if(FixedProduction())
    {
        Chip->AddSlot().AutoHeight().Padding(0,9,0,4)[SNew(STextBlock).Font(HeadingFont).ColorAndOpacity(Blue).Text_Lambda([this](){
            return FText::FromString(FString::Printf(TEXT("반출 %d대 · 공급 대기 %d대"),ExitedVehicles,PendingVehicles));})];
        Chip->AddSlot().AutoHeight()[SNew(STextBlock).Font(Font).AutoWrapText(true).Text_Lambda([this](){
            if(!ChaosSimulation->Failure.IsEmpty())return FText::FromString(ChaosSimulation->Failure);
            if(bAssembleRearSeatAsRow && ChaosSimulation->HasActiveLine())return FText::FromString(ChaosSimulation->LineWorkText());
            if(ChaosSimulation->bRunning)return FText::FromString(FString::Printf(TEXT("%s · 작업 %d/%d"),
                *StateText(),ChaosSimulation->CompletedTasks,ChaosSimulation->OperationCount()));
            return FText::FromString(RecentOutfeeds.IsEmpty()?TEXT("차체 공급 대기"):TEXT("최종 검사 및 반출 완료"));})];
        Chip->AddSlot().AutoHeight()[SNew(STextBlock).Font(Small).AutoWrapText(true).Text_Lambda([this](){
            FString Lines=FString::Join(RecentOutfeeds,TEXT("\n"));
            if(CompletionInterval>=0.)Lines+=FString::Printf(TEXT("\n반출 간격 %.1f초"),CompletionInterval);
            return FText::FromString(Lines);})];
        if(ChaosSimulation->CanRecover())
        {
            Chip->AddSlot().AutoHeight().Padding(0,4)[SNew(STextBlock).Font(Font).AutoWrapText(true).ColorAndOpacity(Orange)
                .Text_Lambda([this](){return FText::FromString(ChaosSimulation->RecoveryTargetText());})];
            if(Inspection().InteractionIssue.IsSet() && !Inspection().InteractionIssue->RobotId.IsEmpty())
            {
                const FString RobotId=Inspection().InteractionIssue->RobotId;
                Chip->AddSlot().AutoHeight()[Button(TEXT("담당 로봇 설정 · ")+ObjectName(RobotId),[this,RobotId](){SelectObject(RobotId);})];
            }
            Chip->AddSlot().AutoHeight()[Button(TEXT("작업 재개 · 설정 반영"),[this](){ChaosSimulation->ResumeProduction();})];
            Chip->AddSlot().AutoHeight()[Button(TEXT("이 부품 교체·재공급 후 재개"),[this](){ChaosSimulation->ResumeProduction(true);},
                TAttribute<bool>::CreateLambda([this](){return ChaosSimulation->CanReplaceFaultPart();}))];
        }
        auto PathPlanning=Button(IsAutoPathPlanningEnabled()?TEXT("조립 자동 경로 탐색 · 켜짐"):TEXT("조립 자동 경로 탐색 · 꺼짐"),
            [this](){SetAutoPathPlanningEnabled(!IsAutoPathPlanningEnabled());});
        PathPlanning->SetToolTipText(FText::FromString(TEXT("휠·도어·시트·유리의 다음 작업부터 적용합니다. 켜면 담당 로봇이 경로를 탐색하고, 끄면 공정별 기준 경로를 우선 사용합니다.")));
        Chip->AddSlot().AutoHeight().Padding(0,5,0,0)[PathPlanning];
        if(bAssembleRearSeatAsRow && FixedProduction())
        {
            const auto Selection=FactoryFastCycle::Assigned(*this);
            if(Selection.Total>0)
            {
                auto FastToggle=Button(FString::Printf(TEXT("전체 고속 모드 · %d/%d 켜짐"),Selection.Enabled,Selection.Total),
                    [this](){
                        if(!CanEdit())return;
                        const bool Enable=!FactoryFastCycle::Assigned(*this).All();
                        BeginEdit();
                        FactoryFastCycle::Assigned(*this,Enable);
                        FinishDiscreteEdit();bNeedsPanel=true;
                    },TAttribute<bool>::CreateLambda([this](){return CanEdit();}));
                FastToggle->SetToolTipText(FText::FromString(TEXT("시작 전 배정된 부품의 고속 모드를 한 번에 켜거나 끕니다. 자동 경로와 배속은 그대로 유지됩니다.")));
                Chip->AddSlot().AutoHeight().Padding(0,4,0,0)[FastToggle];
            }
        }
        Chip->AddSlot().AutoHeight().Padding(0,5)[Button(TEXT("공정 상세"),[this](){OpenDetails(EFactoryDetailTab::Process);})];
    }
    else if(bUseAssemblyIntegration)
    {
        if(!ChaosSimulation)
        {
        Chip->AddSlot().AutoHeight().Padding(0,12,0,5)[SNew(STextBlock).Font(HeadingFont).ColorAndOpacity(Blue).Text(FText::FromString(TEXT("현재 작업 · 휠 공정")))];
        Chip->AddSlot().AutoHeight()[SNew(STextBlock).Font(Font).AutoWrapText(true).ColorAndOpacity(Orange).Text_Lambda([this](){return FText::FromString(DemoRecoveryText(IsValid(TestAssemblyLine)?TestAssemblyLine->WheelCell.Get():nullptr));})];
        Chip->AddSlot().AutoHeight().Padding(0,7)[SNew(STextBlock).Font(Font).AutoWrapText(true).Text_Lambda([this](){return FText::FromString(IsValid(TestAssemblyLine)&&IsValid(TestAssemblyLine->WheelCell)?(TestAssemblyLine->WheelCell->GetLeftStage()==EWheelStage::Idle?FString(TEXT("시연 항목을 선택하고 상단 실행을 누르세요.")):TestAssemblyLine->WheelCell->Status):TEXT("연결 대기"));})];
        Chip->AddSlot().AutoHeight()[Button(TEXT("판단 수치·시연 보기"),[this](){OpenDetails(EFactoryDetailTab::Demo);})];
        }
    }
    if(!ViewportSurface)ViewportSurface=SNew(SFactoryViewport).Runtime(this);const bool NewPanel=!Panel;
    if(NewPanel)Panel=SNew(SOverlay).Visibility(EVisibility::SelfHitTestInvisible)+SOverlay::Slot()[ViewportSurface.ToSharedRef()];
    auto PanelRoot=StaticCastSharedRef<SOverlay>(Panel.ToSharedRef());
    while(PanelRoot->GetNumWidgets()>1)PanelRoot->RemoveSlot(PanelRoot->GetChildren()->GetChildAt(1));
    auto Overlay=SNew(SOverlay).Visibility(EVisibility::SelfHitTestInvisible);
    PanelRoot->AddSlot()[SNew(SVerticalBox).Visibility(EVisibility::SelfHitTestInvisible)
        +SVerticalBox::Slot().AutoHeight().Padding(10,10,10,6)[Card(Top)]
        +SVerticalBox::Slot().FillHeight(1)[Overlay]];
    Overlay->AddSlot().HAlign(HAlign_Left).VAlign(VAlign_Top).Padding(10,0,0,0)[SNew(SBox).WidthOverride(330)[Card(Chip)]];
    if(!FixedProduction())Overlay->AddSlot().HAlign(HAlign_Fill).VAlign(VAlign_Bottom).Padding(10)[Card(Palette)];
    if(bWheelCloseupVisible&&WheelCloseupBrush.IsValid())
    {
        auto Closeup=SNew(SVerticalBox);
        Closeup->AddSlot().AutoHeight().Padding(0,0,0,5)
            [SAssignNew(WheelCloseupDragHandle,SBorder).Padding(4).Cursor(EMouseCursor::GrabHand)
                .OnMouseButtonDown_Lambda([this](const FGeometry&,const FPointerEvent& E)
                {if(E.GetEffectingButton()!=EKeys::LeftMouseButton)return FReply::Unhandled();
                 bWheelCloseupDragging=true;return FReply::Handled().CaptureMouse(WheelCloseupDragHandle.ToSharedRef());})
                .OnMouseMove_Lambda([this](const FGeometry& G,const FPointerEvent& E)
                {if(!bWheelCloseupDragging)return FReply::Unhandled();
                 WheelCloseupWindowOffset+=E.GetCursorDelta()/G.Scale;
                 return FReply::Handled();})
                .OnMouseButtonUp_Lambda([this](const FGeometry&,const FPointerEvent& E)
                {if(E.GetEffectingButton()!=EKeys::LeftMouseButton)return FReply::Unhandled();
                 bWheelCloseupDragging=false;return FReply::Handled().ReleaseMouseCapture();})
                [SNew(STextBlock).Font(HeadingFont).ColorAndOpacity(Blue)
                    .Text_Lambda([this](){return FText::FromString(IsDoorCloseup()?TEXT("문 근접 영상 · 끌어 이동"):IsValid(ChaosSimulation)&&ChaosSimulation->IsPrepared()
                        ?TEXT("휠 근접 영상 · 끌어 이동")
                        :TEXT("휠 근접 · 끌어 이동"));})]];
        Closeup->AddSlot().AutoHeight().Padding(0,0,0,6)
            [SNew(STextBlock).Font(Small).ColorAndOpacity(Text).AutoWrapText(true)
                .Text_Lambda([this](){return FText::FromString(WheelCloseupStatus());})];
        Closeup->AddSlot().AutoHeight()
            [SNew(SBox).WidthOverride(bWheelCloseupCompact?336.f:480.f).HeightOverride(bWheelCloseupCompact?189.f:270.f)
                [SNew(SFactoryOpaqueCapture).Image(WheelCloseupBrush.Get()).Runtime(this)]];
        if(!IsDoorCloseup())
        {
        Closeup->AddSlot().AutoHeight().Padding(0,5,0,2)
            [SNew(STextBlock).Font(Small).ColorAndOpacity(Blue).Text(FText::FromString(TEXT("왼쪽 앞 휠 · 손목 관측/장착 유지")))];
        if(bWheelCloseupEvidence)Closeup->AddSlot().AutoHeight()[SNew(STextBlock).Font(Small).AutoWrapText(true)
            .Text(FText::FromString(TEXT("붉은 면: 관측 단계 시각화 · 아래 수치: 손목 관측/물리 유지 결과\n별도 레이저 정밀 계측이나 구체 판정으로 표시하지 않습니다.")))];
        auto ScanSteps=SNew(SVerticalBox);
        const TCHAR* ScanLabels[]={TEXT("① 차체 도착 · 허브"),TEXT("② 삽입 직전 · 허브"),TEXT("③ 장착 후 · 휠")};
        for(int32 Step=0;Step<3;++Step)
        {
            auto Row=SNew(SVerticalBox);
            Row->AddSlot().AutoHeight()[SNew(STextBlock).Font(Small)
                .ColorAndOpacity_Lambda([this,Step](){return FSlateColor(WheelCloseupInspection(Step).Color);})
                .Text_Lambda([this,Step,Label=FString(ScanLabels[Step])](){return FText::FromString(Label+TEXT(" · ")+WheelCloseupInspection(Step).State);})];
            if(bWheelCloseupEvidence)Row->AddSlot().AutoHeight()[SNew(STextBlock).Font(Small).AutoWrapText(true)
                .Text_Lambda([this,Step](){return FText::FromString(WheelCloseupInspection(Step).Evidence);})];
            ScanSteps->AddSlot().AutoHeight().Padding(0,2)
                [SNew(SBorder).Padding(3).ToolTipText_Lambda([this,Step](){return FText::FromString(WheelCloseupInspection(Step).Detail);})[Row]];
        }
        Closeup->AddSlot().AutoHeight()[SNew(SBox).MaxDesiredHeight(150)
            [SNew(SScrollBox)+SScrollBox::Slot()[ScanSteps]]];
        }
        else
        {
            Closeup->AddSlot().AutoHeight().Padding(0,5)
                [SNew(SBox).MaxDesiredHeight(110)[SNew(SScrollBox)+SScrollBox::Slot()
                    [SNew(STextBlock).Font(Font).AutoWrapText(true)
                        .ColorAndOpacity_Lambda([this](){return FSlateColor(ChaosSimulation&&!ChaosSimulation->Failure.IsEmpty()
                            ?FLinearColor(1.f,.45f,.2f):FLinearColor(.8f,.9f,1.f));})
                        .Text_Lambda([this](){return FText::FromString(ChaosSimulation
                            ?ChaosSimulation->DoorProgressSummary(WheelCloseupIndex):TEXT("문 공정 연결 대기"));})]]];
            Closeup->AddSlot().AutoHeight()[SNew(SCheckBox)
                .IsChecked_Lambda([this](){return bDoorInspectionMarkers?ECheckBoxState::Checked:ECheckBoxState::Unchecked;})
                .OnCheckStateChanged_Lambda([this](ECheckBoxState State){bDoorInspectionMarkers=State==ECheckBoxState::Checked;})
                [SNew(STextBlock).Font(Small).Text(FText::FromString(TEXT("힌지 표시 · 청록: 목표 / 노랑: 관측")))]];
            Closeup->AddSlot().AutoHeight().Padding(0,3)
                [Button(TEXT("선택한 문 표면 다시 스캔"),[this](){if(ChaosSimulation)ChaosSimulation->StartDoorLaserScan(WheelCloseupIndex);})];
            Closeup->AddSlot().AutoHeight()[SNew(STextBlock).Font(Small).AutoWrapText(true)
                .Text_Lambda([this](){return FText::FromString(ChaosSimulation?ChaosSimulation->DoorLaserSummary():TEXT("문 스캔 연결 대기"));})];
            if(bWheelCloseupEvidence)Closeup->AddSlot().AutoHeight()[SNew(SBox).MaxDesiredHeight(110)
                [SNew(SScrollBox)+SScrollBox::Slot()[SNew(STextBlock).Font(Font).AutoWrapText(true)
                    .Text_Lambda([this](){return FText::FromString(ChaosSimulation?ChaosSimulation->DoorInspectionSummary(WheelCloseupIndex)
                        +TEXT("\n")+ChaosSimulation->DoorLaserSummary(true):TEXT("문 관측 대기"));})]]];
        }
        auto Toggles=SNew(SHorizontalBox);
        Toggles->AddSlot().FillWidth(1)[Button(bWheelCloseupControls?TEXT("카메라 조절 접기"):TEXT("카메라 조절"),[this](){bWheelCloseupControls=!bWheelCloseupControls;bNeedsPanel=true;})];
        Toggles->AddSlot().FillWidth(1)[Button(bWheelCloseupEvidence?TEXT("검사 수치 접기"):TEXT("검사 수치 보기"),[this](){bWheelCloseupEvidence=!bWheelCloseupEvidence;bNeedsPanel=true;})];
        Closeup->AddSlot().AutoHeight().Padding(0,4)[Toggles];
        if(bWheelCloseupControls)
        {
        Closeup->AddSlot().AutoHeight()[Button(IsDoorCloseup()?TEXT("작업 문 자동 추적"):TEXT("작업 휠 자동 추적"),[this](){WheelCloseupIndex=INDEX_NONE;WheelCloseupCaptureDelay=0;})];
        auto Targets=SNew(SWrapBox).UseAllottedSize(true);
        const TCHAR* WheelLabels[]={TEXT("왼쪽 앞바퀴"),TEXT("왼쪽 뒷바퀴"),TEXT("오른쪽 앞바퀴"),TEXT("오른쪽 뒷바퀴")};
        const TCHAR* DoorLabels[]={TEXT("왼쪽 앞문"),TEXT("왼쪽 뒷문"),TEXT("오른쪽 앞문"),TEXT("오른쪽 뒷문")};
        for(int32 Index=0;Index<4;++Index)
            Targets->AddSlot().Padding(2)
                [Button(IsDoorCloseup()?DoorLabels[Index]:WheelLabels[Index],[this,Index](){WheelCloseupIndex=Index;WheelCloseupCaptureDelay=0;})];
        Closeup->AddSlot().AutoHeight()[Targets];
        auto CameraControls=SNew(SWrapBox).UseAllottedSize(true);
        CameraControls->AddSlot().Padding(2)[Button(TEXT("왼쪽 회전"),[this](){WheelCloseupYawDeg-=12;WheelCloseupCaptureDelay=0;})];
        CameraControls->AddSlot().Padding(2)[Button(TEXT("오른쪽 회전"),[this](){WheelCloseupYawDeg+=12;WheelCloseupCaptureDelay=0;})];
        CameraControls->AddSlot().Padding(2)[Button(TEXT("위로 보기"),[this](){WheelCloseupPitchDeg=FMath::Clamp(WheelCloseupPitchDeg+10,-50.f,50.f);WheelCloseupCaptureDelay=0;})];
        CameraControls->AddSlot().Padding(2)[Button(TEXT("아래로 보기"),[this](){WheelCloseupPitchDeg=FMath::Clamp(WheelCloseupPitchDeg-10,-50.f,50.f);WheelCloseupCaptureDelay=0;})];
        Closeup->AddSlot().AutoHeight().Padding(0,5,0,0)[CameraControls];
        auto ViewControls=SNew(SWrapBox).UseAllottedSize(true);
        ViewControls->AddSlot().Padding(2)[Button(TEXT("확대"),[this](){WheelCloseupDistanceCm=FMath::Max(70.f,WheelCloseupDistanceCm-20);WheelCloseupCaptureDelay=0;})];
        ViewControls->AddSlot().Padding(2)[Button(TEXT("축소"),[this](){WheelCloseupDistanceCm=FMath::Min(350.f,WheelCloseupDistanceCm+20);WheelCloseupCaptureDelay=0;})];
        ViewControls->AddSlot().Padding(2)[Button(TEXT("시점 초기화"),[this](){WheelCloseupYawDeg=WheelCloseupPitchDeg=0;WheelCloseupDistanceCm=165;WheelCloseupCaptureDelay=0;})];
        ViewControls->AddSlot().Padding(2)[Button(TEXT("창 중앙으로"),[this](){WheelCloseupWindowOffset=FVector2D::ZeroVector;})];
        Closeup->AddSlot().AutoHeight().Padding(0,3,0,0)[ViewControls];
        auto QualityControls=SNew(SHorizontalBox);
        QualityControls->AddSlot().FillWidth(1)[Button(TEXT("절약 촬영"),[this](){SetCloseupQuality(0);})];
        QualityControls->AddSlot().FillWidth(1)[Button(TEXT("표준 촬영"),[this](){SetCloseupQuality(1);})];
        QualityControls->AddSlot().FillWidth(1)[Button(TEXT("영상 일시정지"),[this](){SetCloseupQuality(2);})];
        Closeup->AddSlot().AutoHeight()[QualityControls];
        Closeup->AddSlot().AutoHeight()[SNew(STextBlock).Font(Small).AutoWrapText(true)
            .Text_Lambda([this](){return FText::FromString(CloseupPerformanceSummary());})];
        }
        auto WindowControls=SNew(SHorizontalBox);
        WindowControls->AddSlot().FillWidth(1)[Button(bWheelCloseupCompact?TEXT("창 크게"):TEXT("창 작게"),[this](){bWheelCloseupCompact=!bWheelCloseupCompact;bNeedsPanel=true;})];
        WindowControls->AddSlot().FillWidth(1)[Button(TEXT("근접창 닫기"),[this](){ToggleWheelCloseup();})];
        Closeup->AddSlot().AutoHeight()[WindowControls];
        Overlay->AddSlot().HAlign(HAlign_Fill).VAlign(VAlign_Fill)
            [SNew(SConstraintCanvas)
                +SConstraintCanvas::Slot().Anchors(FAnchors(.5f,.5f)).Alignment(FVector2D(.5f,.5f)).AutoSize(true)
                .Offset_Lambda([this,WorkArea=TWeakPtr<SOverlay>(Overlay)](){
                    if(const auto Area=WorkArea.Pin())
                    {
                        const FVector2D ViewSize=Area->GetCachedGeometry().GetLocalSize();
                        const double Width=bWheelCloseupCompact?360.:504.;
                        const double Height=(bWheelCloseupCompact?365.:455.)+(bWheelCloseupControls?160.:0.)+(bWheelCloseupEvidence?95.:0.);
                        if(ViewSize.X>Width)WheelCloseupWindowOffset.X=FMath::Clamp(WheelCloseupWindowOffset.X,
                            -(ViewSize.X-Width)*.5+8.,(ViewSize.X-Width)*.5-8.);
                        if(ViewSize.Y>Height)WheelCloseupWindowOffset.Y=FMath::Clamp(WheelCloseupWindowOffset.Y,
                            -(ViewSize.Y-Height)*.5+8.,(ViewSize.Y-Height)*.5-8.);
                    }
                    return FMargin(WheelCloseupWindowOffset.X,WheelCloseupWindowOffset.Y,0,0);})
                [SNew(SBox).WidthOverride(bWheelCloseupCompact?360.f:504.f)[Card(Closeup)]]];
    }
    if(Model.PanelOpen)
    {
        auto PanelBody=SNew(SVerticalBox);auto Tabs=SNew(SWrapBox).UseAllottedSize(true);
        const TCHAR* Names[]={TEXT("선택"),TEXT("문제"),TEXT("공정"),TEXT("센서"),TEXT("결과"),TEXT("시연")};
        for(int I=0;I<6;++I){const auto Tab=EFactoryDetailTab(I);Tabs->AddSlot().Padding(0,0,4,5)[Button((Model.Tab==Tab?TEXT("● "):TEXT(""))+FString(Names[I]),[this,Tab](){OpenDetails(Tab);})];}
        Tabs->AddSlot().Padding(0,0,0,5)[Button(TEXT("닫기"),[this](){Inspection().PanelOpen=false;bNeedsPanel=true;})];
        PanelBody->AddSlot().AutoHeight()[Tabs];PanelBody->AddSlot().FillHeight(1)[SAssignNew(PanelScroll,SScrollBox).ScrollBarAlwaysVisible(true)+SScrollBox::Slot()[Rows]];
        Overlay->AddSlot().HAlign(HAlign_Right).VAlign(VAlign_Fill).Padding(0,0,10,
            (Model.PaletteOpen?140:115)+(bProgressDetailsOpen?110:0))[SNew(SBox).WidthOverride(420)[Card(PanelBody)]];
    }
    if(bExperimentPanelOpen&&ChaosSimulation)
        Overlay->AddSlot().HAlign(HAlign_Fill).VAlign(VAlign_Fill).Padding(10,0,10,16)[CreateExperimentPanel()];
    if(NewPanel)GEngine->GameViewport->AddViewportWidgetContent(Panel.ToSharedRef(),30);
    if(RestoreFocus||NewPanel)FSlateApplication::Get().SetKeyboardFocus(ViewportSurface.ToSharedRef(),EFocusCause::SetDirectly);
    if(NewPanel)FSlateApplication::Get().RegisterInputPreProcessor(MakeShared<FFactoryShortcutInput>(this,Panel.ToSharedRef(),ViewportSurface.ToSharedRef(),true),0);
    bNeedsPanel=false;
}

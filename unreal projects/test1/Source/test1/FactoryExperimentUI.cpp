#include "FactoryRuntime.h"
#include "FactoryChaosSimulation.h"
#include "FactoryRobotSpeedChart.h"
#include "Fonts/CompositeFont.h"
#include "Misc/Paths.h"
#include "Styling/CoreStyle.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SNumericEntryBox.h"
#include "Widgets/Input/SSlider.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"

TSharedRef<SWidget> AFactoryRuntime::CreateExperimentPanel()
{
    if(!Layout.Find(ExperimentRobotId))for(const auto& Item:Layout.Items)
        if(Item.Kind==EFactoryItemKind::ArticulatedRobot){ExperimentRobotId=Item.Id;break;}
    const FString Id=ExperimentRobotId;
    const auto Composite=MakeShared<FCompositeFont>(FName(TEXT("NanumGothic")),FPaths::ProjectContentDir()/TEXT("DigitalTwin/Fonts/NanumGothic.ttf"),EFontHinting::Default,EFontLoadingPolicy::LazyLoad);
    const FSlateFontInfo Font(Composite,13),Small(Composite,11),Heading(Composite,18),Metric(Composite,23);
    const FLinearColor Text(.9f,.94f,1.f),Muted(.56f,.66f,.78f),Blue(.22f,.72f,1.f),Amber(1.f,.66f,.27f);
    const TAttribute<bool> Editing=TAttribute<bool>::CreateLambda([this](){return CanEdit();});
    auto Label=[&](const FString& Value,const FSlateFontInfo& F,FLinearColor Color)->TSharedRef<SWidget>
    {return SNew(STextBlock).Font(F).ColorAndOpacity(Color).AutoWrapText(true).Text(FText::FromString(Value));};
    auto Dynamic=[&](TFunction<FString()> Get,const FSlateFontInfo& F,FLinearColor Color)->TSharedRef<SWidget>
    {return SNew(STextBlock).Font(F).ColorAndOpacity(Color).AutoWrapText(true).Text_Lambda([Get](){return FText::FromString(Get());});};
    auto Button=[&](const FString& Title,TFunction<void()> Action,TAttribute<bool> Enabled=true)->TSharedRef<SWidget>
    {return SNew(SButton).IsFocusable(false).ContentPadding(FMargin(10,8)).IsEnabled(Enabled)
        .OnClicked_Lambda([Action](){Action();return FReply::Handled();})[Label(Title,Font,Text)];};
    auto Card=[](TSharedRef<SWidget> Child)->TSharedRef<SWidget>
    {return SNew(SBorder).BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush")).BorderBackgroundColor(FLinearColor(.035f,.052f,.078f)).Padding(16)[Child];};
    auto Root=SNew(SVerticalBox);
    auto Header=SNew(SHorizontalBox);
    Header->AddSlot().FillWidth(1)[SNew(SVerticalBox)
        +SVerticalBox::Slot().AutoHeight()[Label(TEXT("ROBOT CONTROL  /  로봇별 속도·설정"),Heading,Text)]
        +SVerticalBox::Slot().AutoHeight().Padding(0,5)[Label(TEXT("로봇 선택 → 단계별 속도 조절 → 실제 움직임 확인"),Font,Muted)]];
    Header->AddSlot().AutoWidth()[Button(TEXT("선택 로봇 보기"),[this,Id](){SelectObject(Id);FocusObject(Id);bExperimentPanelOpen=false;bNeedsPanel=true;})];
    Header->AddSlot().AutoWidth().Padding(8,0)[Button(TEXT("닫기"),[this](){bExperimentPanelOpen=false;bNeedsPanel=true;})];
    Root->AddSlot().AutoHeight().Padding(0,0,0,14)[Header];
    auto Columns=SNew(SHorizontalBox);
    auto Robots=SNew(SVerticalBox);
    Robots->AddSlot().AutoHeight()[Label(TEXT("01  로봇 선택"),Heading,Text)];
    auto List=SNew(SVerticalBox);
    for(const auto& Item:Layout.Items)if(Item.Kind==EFactoryItemKind::ArticulatedRobot)
    {
        const FString RobotId=Item.Id;
        auto Content=SNew(SVerticalBox);
        Content->AddSlot().AutoHeight()[Label((Id==RobotId?TEXT("● "):TEXT(""))+Item.NameKo,Font,Id==RobotId?Blue:Text)];
        Content->AddSlot().AutoHeight().Padding(0,5)[Dynamic([this,RobotId](){const auto* I=Layout.Find(RobotId);return I?FString::Printf(TEXT("운반 %.0f%% / 접근 %.0f%% / 후퇴 %.0f%%"),I->Robot.Travel*100,I->Robot.Approach*100,I->Robot.Return*100):FString();},Small,Muted)];
        List->AddSlot().AutoHeight().Padding(0,6)[SNew(SButton).IsFocusable(false).ContentPadding(12)
            .OnClicked_Lambda([this,RobotId](){ExperimentRobotId=RobotId;SelectObject(RobotId);bNeedsPanel=true;return FReply::Handled();})[Content]];
    }
    Robots->AddSlot().FillHeight(1).Padding(0,8)[SNew(SScrollBox)+SScrollBox::Slot()[List]];
    Robots->AddSlot().AutoHeight()[Label(TEXT("설정은 선택한 로봇에만 적용됩니다.\n배속 ×1/×2/×4는 전체 재생 속도로 별개입니다."),Small,Muted)];
    Robots->AddSlot().AutoHeight().Padding(0,10)[Button(TEXT("현재 설정을 비교 기준으로"),[this](){PinRobotBaseline();},Editing)];
    for(const FString Slot:{FString(TEXT("A")),FString(TEXT("B"))})
    {
        auto Buttons=SNew(SHorizontalBox);
        Buttons->AddSlot().FillWidth(1).Padding(0,0,4,0)[Button(Slot+TEXT(" 배치 저장"),[this,Slot](){SaveLayout(Slot);},Editing)];
        Buttons->AddSlot().FillWidth(1)[Button(Slot+TEXT(" 불러오기"),[this,Slot](){LoadLayout(Slot);bNeedsPanel=true;},Editing)];
        Robots->AddSlot().AutoHeight().Padding(0,4)[Buttons];
    }
    Robots->AddSlot().AutoHeight()[Label(TEXT("기존 A/B와 동일합니다. 전체 배치·작업 연결·로봇 설정을 함께 저장/복원합니다."),Small,Muted)];
    Columns->AddSlot().FillWidth(.85f).Padding(0,0,10,0)[Card(Robots)];
    auto Settings=SNew(SVerticalBox);
    Settings->AddSlot().AutoHeight()[Dynamic([this,Id](){const auto* I=Layout.Find(Id);return TEXT("02  ")+(I?I->NameKo:FString(TEXT("미선택")));},Heading,Text)];
    Settings->AddSlot().AutoHeight().Padding(0,8)[Label(TEXT("100%는 기준 궤적 속도입니다. 편집 중 변경하며 다음 실행에 적용됩니다."),Small,Muted)];
    auto Fields=SNew(SVerticalBox);
    auto Speed=[&](const FString& Caption,const FString& Help,double FFactoryRobotSettings::*Member)
    {
        auto Row=SNew(SVerticalBox);auto Line=SNew(SHorizontalBox);
        Line->AddSlot().FillWidth(1).VAlign(VAlign_Center)[Label(Caption,Heading,Text)];
        Line->AddSlot().AutoWidth()[SNew(SBox).WidthOverride(100)[SNew(SNumericEntryBox<double>).Font(Heading).IsEnabled(Editing)
            .MinValue(10).MaxValue(100).MaxFractionalDigits(0).AllowSpin(false)
            .Value_Lambda([this,Id,Member]()->TOptional<double>{const auto* I=Layout.Find(Id);return I?I->Robot.*Member*100:100.;})
            .OnValueCommitted_Lambda([this,Id,Member](double V,ETextCommit::Type C){if(C!=ETextCommit::OnCleared)SetExperimentRobotValue(Id,Member,V/100.,.1,1.);})]];
        Line->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(6,0)[Label(TEXT("%"),Font,Muted)];
        Row->AddSlot().AutoHeight()[Line];
        Row->AddSlot().AutoHeight().Padding(0,10)[SNew(SSlider).IsEnabled(Editing).MinValue(.1f).MaxValue(1.f).StepSize(.05f)
            .Value_Lambda([this,Id,Member](){const auto* I=Layout.Find(Id);return I?float(I->Robot.*Member):1.f;})
            .OnMouseCaptureBegin_Lambda([this](){if(CanEdit())BeginEdit();})
            .OnMouseCaptureEnd_Lambda([this](){FinishDiscreteEdit();})
            .OnValueChanged_Lambda([this,Id,Member](float V){if(CanEdit())if(auto* I=Layout.Find(Id)){I->Robot.*Member=FMath::Clamp(double(V),.1,1.);Status=I->NameKo+TEXT(" 속도 변경 · 다음 실행에 적용 / 저장 필요");}})];
        Row->AddSlot().AutoHeight()[Label(Help,Small,Muted)];
        Fields->AddSlot().AutoHeight().Padding(0,0,0,10)[Card(Row)];
    };
    Speed(TEXT("운반 속도"),TEXT("공급대 이동·부품 이송 구간"),&FFactoryRobotSettings::Travel);
    Speed(TEXT("접근 속도"),TEXT("파지 접근·장착 접근·정렬 구간"),&FFactoryRobotSettings::Approach);
    Speed(TEXT("후퇴 속도"),TEXT("장착 후 공구 퇴피·복귀 구간"),&FFactoryRobotSettings::Return);
    auto Number=[&](const TCHAR* Caption,double FFactoryRobotSettings::*Member,double Min,double Max){
        Fields->AddSlot().AutoHeight().Padding(0,5)[SNew(SHorizontalBox)
            +SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[Label(Caption,Font,Text)]
            +SHorizontalBox::Slot().AutoWidth()[SNew(SBox).WidthOverride(110)[SNew(SNumericEntryBox<double>).Font(Font).IsEnabled(Editing).AllowSpin(false).MinValue(Min).MaxValue(Max).MaxFractionalDigits(2)
                .Value_Lambda([this,Id,Member]()->TOptional<double>{const auto* I=Layout.Find(Id);return I?I->Robot.*Member:0.;})
                .OnValueCommitted_Lambda([this,Id,Member,Min,Max](double V,ETextCommit::Type C){if(C!=ETextCommit::OnCleared)SetExperimentRobotValue(Id,Member,V,Min,Max);})]]];};
    Fields->AddSlot().AutoHeight().Padding(0,8)[Label(TEXT("파지·검사 조건"),Font,Blue)];
    const auto* SelectedRobot=Layout.Find(Id);
    if(SelectedRobot&&(SelectedRobot->TypeId.Contains(TEXT("door"))||SelectedRobot->TypeId==TEXT("glazing_robot")))
        Number(TEXT("흡착 차압 (Pa)"),&FFactoryRobotSettings::VacuumPa,0,100000);
    else {Number(TEXT("그리퍼 마찰계수"),&FFactoryRobotSettings::Friction,0,2);Number(TEXT("법선 파지력 (N)"),&FFactoryRobotSettings::GripN,0,10000);}
    if(SelectedRobot&&SelectedRobot->TypeId.Contains(TEXT("wheel")))
    {
        Fields->AddSlot().AutoHeight().Padding(0,8)[Label(TEXT("휠 파지 실험"),Font,Blue)];
        Fields->AddSlot().AutoHeight()[Dynamic([this,Id](){
            const auto* I=Layout.Find(Id);if(!I)return FString();
            const double Capacity=I->Robot.GripN*I->Robot.Friction*(ChaosSimulation->MechanicalGripCapacityN/1500.);
            return FString::Printf(TEXT("현재 파지 구속 한계 %.0f N\n로봇 법선력 %.0f N × 마찰 %.2f × 공통 용량 비율 %.2f"),
                Capacity,I->Robot.GripN,I->Robot.Friction,ChaosSimulation->MechanicalGripCapacityN/1500.);
        },Small,Amber)];
        auto Presets=SNew(SHorizontalBox);
        Presets->AddSlot().FillWidth(1).Padding(0,0,5,0)[Button(TEXT("기준 파지"),[this,Id](){
            if(!CanEdit())return;BeginEdit();if(auto* I=Layout.Find(Id)){I->Robot.GripN=2000.;I->Robot.Friction=.75;}FinishDiscreteEdit();
            Status=TEXT("선택 휠 로봇 · 기준 파지 조건 2000 N / 마찰 0.75");},Editing)];
        Presets->AddSlot().FillWidth(1).Padding(0,0,5,0)[Button(TEXT("약한 파지"),[this,Id](){
            if(!CanEdit())return;BeginEdit();if(auto* I=Layout.Find(Id)){I->Robot.GripN=80.;I->Robot.Friction=.15;}FinishDiscreteEdit();
            Status=TEXT("선택 휠 로봇 · 약한 파지 조건 80 N / 마찰 0.15 · 이탈 여부는 실행 결과로 확인");},Editing)];
        Presets->AddSlot().FillWidth(1)[Button(TEXT("파지 불가"),[this,Id](){
            SetExperimentRobotValue(Id,&FFactoryRobotSettings::GripN,0.,0.,10000.);
            Status=TEXT("선택 휠 로봇 · 파지력 0 N · 픽업 차단 예상");},Editing)];
        Fields->AddSlot().AutoHeight().Padding(0,7)[Presets];
        Fields->AddSlot().AutoHeight().Padding(0,4)[Label(TEXT("약한 파지는 물리 구속 강도를 낮춥니다. 떨어짐은 충돌·가속도·하중에 따라 달라집니다. 0 N은 휠을 들기 전에 차단합니다."),Small,Muted)];
    }
    Number(TEXT("위치 허용오차 (mm)"),&FFactoryRobotSettings::PositionMm,.1,5);
    Number(TEXT("각도 허용오차 (°)"),&FFactoryRobotSettings::AngleDeg,.05,1);
    Settings->AddSlot().FillHeight(1)[SNew(SScrollBox)+SScrollBox::Slot()[Fields]];
    Settings->AddSlot().AutoHeight().Padding(0,8)[Dynamic([this,Id](){return RobotDifferenceText(Id);},Small,Amber)];
    Settings->AddSlot().AutoHeight()[Button(TEXT("선택 로봇만 기준으로 복원"),[this,Id](){RestoreRobotBaseline(Id);},Editing)];
    Columns->AddSlot().FillWidth(1.2f).Padding(0,0,10,0)[Card(Settings)];
    auto Monitor=SNew(SVerticalBox);
    Monitor->AddSlot().AutoHeight()[Label(TEXT("03  선택 로봇 관측"),Heading,Text)];
    Monitor->AddSlot().AutoHeight().Padding(0,10)[Dynamic([this,Id](){double C,O,F;FString Stage;bool Linear;ChaosSimulation->RobotTelemetry(Id,C,O,F,Stage,Linear);return Stage;},Font,Blue)];
    Monitor->AddSlot().AutoHeight()[Dynamic([this,Id](){double C,O,F;FString Stage;bool Linear;
        if(!ChaosSimulation->RobotTelemetry(Id,C,O,F,Stage,Linear))return FString(TEXT("측정 대기"));
        return FString::Printf(TEXT("%.1f %s"),O,Linear?TEXT("cm/s"):TEXT("°/s"));},Metric,Text)];
    Monitor->AddSlot().AutoHeight().Padding(0,7)[Dynamic([this,Id](){double C,O,F;FString Stage;bool Linear;
        if(!ChaosSimulation->RobotTelemetry(Id,C,O,F,Stage,Linear))return FString(TEXT("공정 실행 후 물리 바디가 준비되면 표시됩니다."));
        return FString::Printf(TEXT("%s %.1f %s · 적용 %.0f%%"),Linear?TEXT("이송 속도 상한"):TEXT("명령 관절 속도"),C,Linear?TEXT("cm/s"):TEXT("°/s"),F*100);},Small,Muted)];
    Monitor->AddSlot().AutoHeight()[SNew(SBox).HeightOverride(120)[SNew(SFactoryRobotSpeedChart).Runtime(this).RobotId(Id)]];
    Monitor->AddSlot().AutoHeight().Padding(0,6)[Label(TEXT("파랑: 명령/상한 · 주황: 실제 측정\n휠·문: 6축 최대 각속도 / 시트·유리: 공구 선속도"),Small,Muted)];
    Monitor->AddSlot().AutoHeight()[Dynamic([this,Id](){const auto* H=RobotSpeedHistory.Find(Id);if(!H||H->IsEmpty())return FString(TEXT("시간·속도 범위: 표본 대기"));double Max=1;for(const auto& P:*H)Max=FMath::Max(Max,FMath::Max(P.Y,P.Z));return FString::Printf(TEXT("%.1f–%.1f초 | 세로 0–%.1f"),(*H)[0].X,H->Last().X,Max);},Small,Muted)];
    Monitor->AddSlot().AutoHeight().Padding(0,12)[Dynamic([this](){
        if(!ChaosSimulation->Failure.IsEmpty())return ChaosSimulation->Failure;
        if(CanEdit())return Status;
        return FString::Printf(TEXT("라인: %s\n%.2f초 · 완료 %d / %d"),*StateText(),ChaosSimulation->Clock,ChaosSimulation->CompletedTasks,ChaosSimulation->RequiredOperations());
    },Font,Amber)];
    Monitor->AddSlot().FillHeight(1)[SNew(SScrollBox)+SScrollBox::Slot()[Dynamic([this](){return ChaosSimulation->ExperimentHistoryText();},Small,Text)]];
    Monitor->AddSlot().AutoHeight().Padding(0,8)[Button(TEXT("라인 실행 기록 내보내기"),[this](){ChaosSimulation->ExportExperimentRuns();Status=ChaosSimulation->ExperimentSettingsStatus;},TAttribute<bool>::CreateLambda([this](){return !ChaosSimulation->bRunning&&!ChaosSimulation->ExperimentRuns.IsEmpty();}))];
    Monitor->AddSlot().AutoHeight()[Label(TEXT("라인 전체 결과 / 현재 Play 최근 12회\nSaved/FactoryExperimentRuns.json"),Small,Muted)];
    Columns->AddSlot().FillWidth(1.05f)[Card(Monitor)];
    Root->AddSlot().FillHeight(1)[Columns];
    return SNew(SBorder).BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush")).BorderBackgroundColor(FLinearColor(.012f,.021f,.035f)).Padding(20)[Root];
}

#include "FactoryRuntime.h"
#include "FactoryViewport.h"
#include "FactoryChaosSimulation.h"
#include "FactoryPhysicsBody.h"
#include "Components/StaticMeshComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Framework/Application/SlateApplication.h"
#include "Layout/WidgetPath.h"
#include "Widgets/SWindow.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Text/STextBlock.h"
#include "GameFramework/PlayerController.h"
#include "Kismet/GameplayStatics.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

bool AFactoryRuntime::RunUIChecks()
{
    if(!ViewportSurface.IsValid())return false;
    auto& App=FSlateApplication::Get();const auto Window=App.FindWidgetWindow(ViewportSurface.ToSharedRef());if(!Window)return false;
    bool Pass=true;TArray<TSharedPtr<FJsonValue>> Checks;
    double ProductionDispatchSeconds=-1.;
    auto Check=[&](const FString& Name,bool OK){auto C=MakeShared<FJsonObject>();C->SetStringField(TEXT("check"),Name);C->SetBoolField(TEXT("passed"),OK);Checks.Add(MakeShared<FJsonValueObject>(C));Pass&=OK;};
    const auto Geometry=ViewportSurface->GetCachedGeometry();const FVector2D Size(Geometry.GetLocalSize());
    auto Absolute=[&](FVector2D Local){return FVector2D(Geometry.LocalToAbsolute(Local));};
    auto IsSurface=[&](FVector2D Local){return App.LocateWindowUnderMouse(Absolute(Local),{Window.ToSharedRef()}).ContainsWidget(ViewportSurface.Get());};
    Check(TEXT("viewport_surface_receives_empty_canvas_hits"),IsSurface({Size.X*.65,Size.Y*.4}));
    Check(TEXT("toolbar_blocks_background_hit"),!IsSurface({50,50}));
    const bool BottomIsViewport=IsSurface({Size.X*.6,Size.Y-40});
    if(FixedProduction())Check(TEXT("fixed_layout_leaves_bottom_viewport_active"),BottomIsViewport);
    else Check(TEXT("bottom_palette_blocks_background_hit"),!BottomIsViewport);
    auto Mouse=[&](FVector2D From,FVector2D To,FKey Button)
    {
        const FVector2D A=Absolute(From),B=Absolute(To);const TSet<FKey> Held={Button};
        const auto PathA=App.LocateWindowUnderMouse(A,{Window.ToSharedRef()});
        const auto PathB=App.LocateWindowUnderMouse(B,{Window.ToSharedRef()});
        App.RoutePointerDownEvent(PathA,FPointerEvent(0,A,A,Held,Button,0,FModifierKeysState()));
        App.RoutePointerMoveEvent(PathB,FPointerEvent(0,B,A,Held,EKeys::Invalid,0,FModifierKeysState()),false);
        App.RoutePointerUpEvent(PathB,FPointerEvent(0,B,B,TSet<FKey>(),Button,0,FModifierKeysState()));
    };
    const auto Centre=CameraCentre;const auto OldYaw=CameraYaw;const auto OldPitch=CameraPitch;
    const FVector2D Canvas(Size.X*.65,Size.Y*.4);
    Mouse(Canvas,Canvas+FVector2D(60,35),EKeys::MiddleMouseButton);
    Check(TEXT("middle_mouse_drag_pans_camera"),!CameraCentre.Equals(Centre,.001));
    Mouse(Canvas,Canvas+FVector2D(40,20),EKeys::RightMouseButton);
    Check(TEXT("right_mouse_drag_orbits_camera"),!FMath::IsNearlyEqual(CameraYaw,OldYaw)||!FMath::IsNearlyEqual(CameraPitch,OldPitch));
    Check(TEXT("right_drag_down_looks_down"),CameraPitch<OldPitch);
    const auto BeforeW=CameraCentre;
    App.SetKeyboardFocus(ViewportSurface.ToSharedRef(),EFocusCause::SetDirectly);
    App.ProcessKeyDownEvent(FKeyEvent(EKeys::W,FModifierKeysState(),0,false,0,0));
    ViewportSurface->Tick(Geometry,0,.02f);
    App.ProcessKeyUpEvent(FKeyEvent(EKeys::W,FModifierKeysState(),0,false,0,0));
    const FVector Forward=FRotator(0,CameraYaw,0).Vector();
    Check(TEXT("W_moves_forward_in_camera_heading"),FVector2D::DotProduct(CameraCentre-BeforeW,FVector2D(Forward))>0);
    CameraCentre=Centre;CameraYaw=OldYaw;CameraPitch=OldPitch;UpdateCamera();
    const FString Initial=Layout.ToJson();SelectedId=bUseAssemblyIntegration?Layout.Items[0].Id:Layout.SupplyId;bSnap=false;
    App.SetKeyboardFocus(ViewportSurface.ToSharedRef(),EFocusCause::SetDirectly);
    SetSelectedPosition(Selected()->Position.X/100+.5,Selected()->Position.Y/100);
    OpenDetails(EFactoryDetailTab::Selection);CreatePanel(); // Real inspector reconstruction must not silently lose shortcut focus.
    Check(TEXT("panel_rebuild_preserves_viewport_keyboard_focus"),ViewportSurface->HasKeyboardFocus());
    const FModifierKeysState Ctrl(false,false,true,false,false,false,false,false,false);
    App.ProcessKeyDownEvent(FKeyEvent(EKeys::Z,Ctrl,0,false,0,0));
    Check(TEXT("ctrl_z_routes_to_canvas_history"),Layout.ToJson()==Initial);
    App.ProcessKeyDownEvent(FKeyEvent(EKeys::Y,Ctrl,0,false,0,0));
    Check(TEXT("ctrl_y_routes_to_canvas_history"),Layout.ToJson()!=Initial);
    // A text input owns Ctrl+Z while focused; it must not bubble into layout history.
    TSharedPtr<SWidget> TextInput;TFunction<void(TSharedRef<SWidget>)> FindInput;
    FindInput=[&](TSharedRef<SWidget> W){if(TextInput)return;if(W->GetTypeAsString()==TEXT("SEditableText")){TextInput=W;return;}
        if(auto* Children=W->GetChildren())for(int32 I=0;I<Children->Num();++I)FindInput(Children->GetChildAt(I));};
    FindInput(Panel.ToSharedRef());const FString BeforeText=Layout.ToJson();
    if(TextInput){App.SetKeyboardFocus(TextInput.ToSharedRef(),EFocusCause::SetDirectly);App.ProcessKeyDownEvent(FKeyEvent(EKeys::Z,Ctrl,0,false,0,0));}
    Check(TEXT("text_input_ctrl_z_does_not_undo_layout"),TextInput.IsValid()&&Layout.ToJson()==BeforeText);
    UndoEdit();bSnap=true;SelectedId.Empty();History.Clear();SavedSnapshot=Layout.ToJson();RefreshDirty();
#if !UE_BUILD_SHIPPING
    if(FixedProduction())
    {
        auto Click=[this](const FString& Caption)
        {
            TFunction<TSharedPtr<SButton>(TSharedRef<SWidget>)> Find;
            Find=[&](TSharedRef<SWidget> Widget)->TSharedPtr<SButton>
            {
                if(Widget->GetTypeAsString()==TEXT("SButton"))
                {
                    auto Button=StaticCastSharedRef<SButton>(Widget);
                    auto Content=Button->GetContent();
                    if(Content->GetTypeAsString()==TEXT("STextBlock") &&
                        StaticCastSharedRef<STextBlock>(Content)->GetText().ToString()==Caption)return Button;
                }
                auto* Children=Widget->GetChildren();
                for(int32 I=0;Children && I<Children->Num();++I)if(auto Found=Find(Children->GetChildAt(I)))return Found;
                return nullptr;
            };
            auto Button=Find(Panel.ToSharedRef());
            if(!Button || !Button->IsEnabled())return false;
            Button->SimulateClick();
            CreatePanel();
            return true;
        };
        const bool DefaultOff=!IsAutoPathPlanningEnabled();
        const bool TurnedOn=Click(TEXT("조립 자동 경로 탐색 · 꺼짐"))&&IsAutoPathPlanningEnabled();
        const bool TurnedOff=Click(TEXT("조립 자동 경로 탐색 · 켜짐"))&&!IsAutoPathPlanningEnabled();
        Check(TEXT("wheel_planning_toggle_defaults_off_and_switches_both_ways"),DefaultOff&&TurnedOn&&TurnedOff);
        const TArray<FString> SeatIds=bAssembleRearSeatAsRow?TArray<FString>{TEXT("default_seat_robot"),TEXT("default_seat_robot_right")}:TArray<FString>{TEXT("default_seat_robot")};
        for(const auto& SeatId:SeatIds)
        {
            const auto* Seat=Layout.Find(SeatId);
            const FString Other=SeatId==TEXT("default_seat_robot")?TEXT("default_seat_robot_right"):TEXT("default_seat_robot");
            const bool OtherConnected=Layout.Find(Other) && Layout.Find(Other)->Robot.SensorsConnected;
            const FString Id=Seat?Seat->Id:FString();
            const bool Listed=Click(TEXT("로봇 편집")) && Inspection().Tab==EFactoryDetailTab::Robots;
            Check(TEXT("production_robot_list_opens_seat_inspector_")+Id,Listed && Seat && Click(ObjectName(Id)) &&
                SelectedId==Id && Inspection().Tab==EFactoryDetailTab::Selection);
            // Select from the scene and edit the inspector that this click actually opened.
            auto* PC=UGameplayStatics::GetPlayerController(this,0);
            int32 Width=0,Height=0;
            if(PC)PC->GetViewportSize(Width,Height);
            SelectedId.Empty();OpenDetails(EFactoryDetailTab::Robots);CreatePanel();
            bool PickedSeat=false;
            const auto OriginalCentre=CameraCentre;
            const double OriginalWidth=CameraWidth;
            for(auto* Link:ObjectMeshes(Id))
            {
                if(!Link->ComponentHasTag(TEXT("전완")) && !Link->ComponentHasTag(TEXT("상완")))continue;
                if(!PC || !PC->PlayerCameraManager || Width<=0 || Height<=0)break;
                CameraCentre=FVector2D(Link->Bounds.Origin);CameraWidth=1800.;UpdateCamera();
                PC->PlayerCameraManager->UpdateCamera(0.f);
                FVector2D Pixel;
                if(!PC->ProjectWorldLocationToScreen(Link->Bounds.Origin,Pixel))continue;
                const FVector2D Local=Pixel*Size/FVector2D(Width,Height);
                if(!IsSurface(Local))continue;
                Mouse(Local,Local,EKeys::LeftMouseButton);
                PickedSeat=SelectedId==Id && Inspection().Tab==EFactoryDetailTab::Selection;
                if(PickedSeat)break;
            }
            CameraCentre=OriginalCentre;CameraWidth=OriginalWidth;UpdateCamera();CreatePanel();
            Check(TEXT("viewport_click_on_seat_arm_opens_editable_inspector_")+Id,PickedSeat);
            const auto Before=Layout.ToJson();
            const bool Connected=Seat && Seat->Robot.SensorsConnected;
            const bool Changed=Click(Connected?TEXT("센서 연결됨 · 분리"):TEXT("센서 분리됨 · 연결"));
            const bool Applied=Changed && Layout.Find(Id) && Layout.Find(Id)->Robot.SensorsConnected!=Connected;
            const bool Independent=!Layout.Find(Other)||Layout.Find(Other)->Robot.SensorsConnected==OtherConnected;
            if(Applied)UndoEdit();
            Check(TEXT("robot_edit_is_applied_and_undoable_")+Id,Applied && Independent && Layout.ToJson()==Before);
        }
        const bool Queued=Click(TEXT("2대 연속 생산"));
        const bool TwoQueued=Queued && SupplyEnabled && PendingVehicles==2 && SupplyMode==ESupplyMode::Manual;
        Click(TEXT("2대 연속 생산"));
        Check(TEXT("two_vehicle_button_queues_exactly_two"),TwoQueued && PendingVehicles==2);
        ResetCycle();
        if(bAssembleRearSeatAsRow)
        {
            const bool Enabled=Click(TEXT("연속 생산")) && SupplyEnabled && PendingVehicles==1 && SupplyMode==ESupplyMode::WhenWheelFree;
            Click(TEXT("연속 생산"));
            Check(TEXT("continuous_button_starts_one_order_and_enables_free_dock_supply"),
                Enabled && PendingVehicles==1 && SupplyMode==ESupplyMode::WhenWheelFree);
            const bool Manual=Click(TEXT("공급·설정")) && Click(TEXT("수동 공급"));
            Check(TEXT("manual_mode_stops_automatic_orders_and_keeps_existing_demand"),Manual && SupplyMode==ESupplyMode::Manual && PendingVehicles==1);
            ResetCycle();
            if(ChaosSimulation->StageFirstProduct())
            {
                const auto Chassis=ChaosSimulation->Vehicle;
                const bool Ordered=Click(TEXT("연속 생산"));
                const double PressedAt=FPlatformTime::Seconds();
                TickSupply(0.);
                ProductionDispatchSeconds=FPlatformTime::Seconds()-PressedAt;
                Check(TEXT("production_button_dispatches_staged_vehicle_to_real_pipeline"),
                    Ordered && !ChaosSimulation->IsStockStaged() && ChaosSimulation->bRunning &&
                    ChaosSimulation->HasActiveLine() && ChaosSimulation->Vehicle==Chassis && PendingVehicles==0);
            }
            else Check(TEXT("production_button_dispatches_staged_vehicle_to_real_pipeline"),false);
            ResetCycle();
        }
    }
#endif
    auto Report=MakeShared<FJsonObject>();Report->SetBoolField(TEXT("success"),Pass);Report->SetArrayField(TEXT("checks"),Checks);
    if(ProductionDispatchSeconds>=0.)Report->SetNumberField(TEXT("production_dispatch_wall_s"),ProductionDispatchSeconds);
    Report->SetStringField(TEXT("scope"),TEXT("Synthetic Slate events and real rendered widget hit paths. No external mouse/OS input injection."));
    FString Json;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json));
    FFileHelper::SaveStringToFile(Json,*(FPaths::ProjectSavedDir()/(bAssembleRearSeatAsRow?TEXT("FactoryEditorUIReport_P2.json"):TEXT("FactoryEditorUIReport.json"))));return Pass;
}

#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "VehicleProcessTest.h"
#include "FactoryLayoutModel.h"
#include "FactoryEditHistory.h"
#include "FactoryInspection.h"
#include "FactoryRobotCalibration.h"
#include "FactoryCycleProgram.h"
#include "FactoryRuntime.generated.h"
class UFactoryChaosSimulation;
class AFactoryEquipment;
class AFactoryCabinArm;
class ARobotArm;
class ADoorAssemblyCell;
class AAutonomousAssemblyLine;
class UFactoryAssemblyProcessRunner;
class UFactoryWheelProcessRunner;
class UFactoryEquipmentRegistry;
class UFactoryEquipmentDefinition;
class SFactoryViewport;
class ACameraActor;
class SWidget;
class SScrollBox;
class SBorder;
class USceneComponent;
class UStaticMeshComponent;
class USceneCaptureComponent2D;
class UTextureRenderTarget2D;
struct FSlateBrush;

USTRUCT()
struct FFactoryVisualOverride
{
    GENERATED_BODY()
    // vehicle_station, wheel_supply, cartesian_handler or conveyor.
    UPROPERTY(EditAnywhere, Category="Visual") FName EquipmentKind;
    UPROPERTY(EditAnywhere, Category="Visual") TObjectPtr<UStaticMesh> Mesh;
};

enum class EFactoryRunState : uint8 { Editing, Approach, Pickup, Lift, Transfer, Align, Verify, Complete, Stopped, Fault };

// Read-only presentation snapshot; the cell owns the inspection decision.
struct FFactoryWheelScanView
{
    FString State=TEXT("대기"),Evidence=TEXT("미측정"),Detail;
    FLinearColor Color=FLinearColor(.55f,.60f,.65f);
};

/** Play-mode layout editing and one wheel transfer. Native C++ only. */
UCLASS(NotBlueprintable)
class TEST1_API AFactoryRuntime : public AActor
{
    GENERATED_BODY()
public:
    AFactoryRuntime();
    // Explicit test-cell binding. Does not search the world or replace standalone demos.
    UPROPERTY(EditAnywhere, Category="Factory|Integration") bool bUseAssemblyIntegration = false;
    UPROPERTY(EditAnywhere, Category="Factory|Integration") bool bDoorOnlyPreview = false;
    bool bDoorPreviewStarted=false;
    bool bCloseupDoorMode=false;
    bool IsDoorCloseup() const {return bDoorOnlyPreview||bCloseupDoorMode;}
    UPROPERTY(EditInstanceOnly, Category="Factory|Production") bool bAssembleRearSeatAsRow = false;
    UPROPERTY(EditInstanceOnly, Category="Factory|Integration") TObjectPtr<AAutonomousAssemblyLine> TestAssemblyLine;
    UFUNCTION() bool RunAssemblyIntegrationChecks();
    FString AssemblyMetrics() const;
    const FFactoryRobotCalibration* AssemblyCalibration(const FString& TypeId) const;
    FName AssemblyRuntimeTag() const;
    bool bShowTravelDepth=false;
    FString DepthMonitor() const;
    bool RunRobotLifecycleChecks();
    void RecoverAssemblyAfterReload();
    void QueueAssemblyReloadRecovery() { bAssemblyReloadPending=true; }
    UPROPERTY() FGuid AssemblyRuntimeId;
    // Native default, not an editable saved-map opt-out: factory_p1 production uses Chaos.
    UPROPERTY(VisibleAnywhere, Category="Factory|Physics") TObjectPtr<UFactoryChaosSimulation> ChaosSimulation;
    friend class UFactoryChaosSimulation;
    UPROPERTY(VisibleInstanceOnly, Category="Factory|Calibration") TArray<FFactoryRobotCalibration> RobotCalibrations;
    UPROPERTY(Transient) bool bAssemblyReloadPending=false;
    bool InitializeAssemblyCatalog();
    void BindAssemblyRobots();
    bool ValidateAssemblyBindings(FString& Error) const;
    bool IsPaletteTypeAllowed(const FString& Id) const;
    // Legacy map input only: consumed and cleared after value migration.
    UPROPERTY() TArray<TObjectPtr<ARobotArm>> AssemblyTemplates;
    UPROPERTY() TArray<double> CalibratedLeftRear;
    UPROPERTY() TArray<double> CalibratedRightRear;
    UFUNCTION() bool RunModularEditorChecks();
    UPROPERTY(EditAnywhere, Category="Factory|Layout") FString InitialLayoutJson;
    UPROPERTY(EditAnywhere, Category="Factory|Vehicle") TArray<FVehicleModuleMesh> BodyMeshes;
    UPROPERTY(EditAnywhere, Category="Factory|Vehicle") TArray<FVehicleModuleMesh> WheelMeshes;
    UPROPERTY(EditAnywhere, Category="Factory|Vehicle") FVector WheelPivotCm = FVector(-94.52773, -80.64976, 33.70584);
    UPROPERTY(EditAnywhere, Category="Factory|Visuals") TArray<FFactoryVisualOverride> VisualOverrides;
    UPROPERTY(EditAnywhere, Category="Factory|Catalog") TArray<TObjectPtr<UFactoryEquipmentDefinition>> ExtraEquipment;
    void BuildTransportTrack();
    UFUNCTION(CallInEditor,Category="Factory") bool RefreshAssemblyHardware();
    UFUNCTION(CallInEditor, Category="Factory") void BuildPreview();
    UFUNCTION() bool VerifySetup() const;
    virtual void Tick(float DeltaSeconds) override;
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

    // UI interface; edits are rejected outside Editing, including after Stop.
    bool FixedProduction() const {return bUseAssemblyIntegration && ChaosSimulation!=nullptr;}
    bool CanEdit() const { return RunState == EFactoryRunState::Editing; }
    void SelectItem(const FString& Id);
    void SetHallSize(double LengthM, double WidthM);
    void SetSelectedPosition(double XMetres, double YMetres);
    void SetSelectedYaw(double Degrees);
    void SetSelectedSize(double XMetres, double YMetres);
    void SetSelectedRole(const FString& Role);
    void SetSelectedName(const FString& NameKo, const FString& NameEn);
    void AddItem(EFactoryItemKind Kind);
    void DeleteSelected();
    void BindSelected();
    void BeginTaskAssignment();
    bool AssignTask(const FString& TaskId);
    void UnassignTask(const FString& TaskId);
    void SetTaskPartMode(const FString& TaskId,bool Explicit);
    bool TaskTargetWorld(const FString& TaskId,FVector& Out) const;
    bool HitTaskTarget(FVector2D Pixel);
    void DrawTaskTargets();
    bool bAssigningTask=false;
    bool bRobotPopup=false, bDraggingPart=false;
    FString PendingTaskId, SelectedPartId;
    FVector2D RobotPopupPixel=FVector2D(500,140);
    FVector PartDragStart, PartOffsetStart;
    UPROPERTY(Transient) TObjectPtr<ADoorAssemblyCell> RightDoorCell;
    FVector DefaultDoorPickup;
    bool bDoorPickupCaptured=false;
    void EnsureRightDoor();
    void ConfigurePartPlacement();
    bool PartWorld(const FString& Id,FTransform& Pose) const;
    FBox PartBounds(const FString& Id) const;
    bool SetPartWorld(const FString& Id,const FTransform& Pose);
    FString HitPart(FVector2D Pixel) const;
    FString HitRobot(FVector2D Pixel) const;
    bool DragPlane(FVector2D Pixel,double Z,FVector& Out) const;
    bool ChoosePart(const FString& Id);
    void OpenRobotPopup(const FString& RobotId,FVector2D Pixel);
    void CloseRobotPopup();
    UFUNCTION() bool RunDirectEditChecks();
    UFUNCTION() bool RunTaskAssignmentChecks();
    bool SaveLayout(const FString& Slot = TEXT("A"));
    bool LoadLayout(const FString& Slot = TEXT("A"));
    void RestoreDefault();
    enum class ESupplyMode : uint8 { Manual, Periodic, OnCompletion, WhenWheelFree };
    ESupplyMode SupplyMode=ESupplyMode::Manual;
    double SupplyPeriod=120.,SupplyClock=0,NextSupply=0,PreviousExit=-1,CompletionInterval=-1;
    int32 PendingVehicles=0,ExitedVehicles=0;
    TArray<FString> RecentOutfeeds;
    bool SupplyEnabled=false;
    bool IsAutoPathPlanningEnabled() const { return bAutoPlanAssemblyPaths; }
    void SetAutoPathPlanningEnabled(bool Enabled) { bAutoPlanAssemblyPaths=Enabled; bNeedsPanel=true; }
    void RequestVehicle(int32 Count=1);
    void StartTwoVehicleBatch();
    void TickSupply(double Dt);
    bool StartCycle();
    bool SkipToNextProcess();
    UFUNCTION() bool RunProcessEntryChecks();
    void StopCycle();
    void ResetCycle();
    bool bStockPlacementPending=false;
    void CyclePlaybackRate();
    AFactoryCabinArm* CabinArmFor(const FString& PartId) const;
    TArray<FString> CabinPortsFor(const FString& Type) const;
    UPROPERTY(Transient) TObjectPtr<AFactoryCabinArm> RightSeatArm;
    UPROPERTY(Transient) TObjectPtr<AFactoryCabinArm> SeatArm;
    UPROPERTY(Transient) TObjectPtr<AFactoryCabinArm> GlassArm;
    int32 PlaybackRate=1;
    float OriginalMaxFrameTime=0,OriginalDilation=1;
    void ApplyPlaybackRate(int32 Rate);
    void BuildProductionFloor();
    void FitView();
    void FocusWorkcell();
    void ToggleView();
    void ZoomIn();
    void ZoomOut();
    FString StateText() const;
    FString BindingText() const;
    FString ValidationText() const;
    FFactoryLayoutItem* Selected() { return Layout.Find(SelectedId); }
    const FFactoryLayoutItem* Selected() const { return Layout.Find(SelectedId); }
    FFactoryLayout Layout;
    FString SelectedId;
    FString Status;
    bool bSnap = true;
    double SnapCm = 25;
    bool bCreateZone = false;
    bool bDirty = false;
    bool bTopView = true;
    bool bProgressDetailsOpen=false;
    EFactoryRunState RunState = EFactoryRunState::Editing;
    double SimulationSeconds = 0;
    double TravelCm = 0;
    double AlignmentMm = 0;
    double LastCycleSeconds = 0;
    bool bNeedsPanel = false;
    uint64 PanelGeneration = 0;
    void CreatePanel();
    void ToggleWheelCloseup();
    void UpdateWheelCloseup(float DeltaSeconds);
    int32 WheelCloseupActiveIndex() const;
    FString WheelCloseupStatus() const;
    FFactoryWheelScanView WheelCloseupInspection(int32 Step) const;
    float WheelCloseupScanProgress() const;
    bool WheelCloseupScanFrame(FVector2D& Center,FVector2D& Across,FVector2D& Up,int32& Samples) const;
    int32 WheelCloseupScanStep() const;
    bool bExperimentPanelOpen=false;
    int32 ExperimentCategory=0;
    TSharedRef<SWidget> CreateExperimentPanel();
    FString ExperimentRobotId;
    TMap<FString,FFactoryRobotSettings> RobotExperimentBaseline;
    TMap<FString,TArray<FVector>> RobotSpeedHistory;
    bool SetExperimentRobotValue(const FString& Id,double FFactoryRobotSettings::*Member,double Value,double Min,double Max);
    void PinRobotBaseline();
    bool RestoreRobotBaseline(const FString& Id);
    FString RobotDifferenceText(const FString& Id) const;
    void SampleRobotSpeeds();
    FFactoryInspectionModel& Inspection();
    FString CurrentObjectId() const;
    FString ObjectName(const FString& Id) const;
    TArray<FString> InspectableObjects() const;
    TArray<UStaticMeshComponent*> ObjectMeshes(const FString& Id) const;
    FBox ObjectBounds(const FString& Id) const;
    FString HitInspectable(FVector2D Pixel) const;
    void SelectObject(const FString& Id);
    void FocusObject(const FString& Id);
    void OpenDetails(EFactoryDetailTab Tab);
    void FocusIssue(const FString& IssueId);
    void RefreshInspection();
    void UpdateObjectHighlights();
    FString ProcessDetails() const;
    FString ResultDetails() const;
    UFUNCTION() bool RunInspectionChecks();
    UFactoryEquipmentRegistry* GetRegistry() const { return Registry; }
    void BeginPlacement(const FString& TypeId);
    void SelectHall();
    void UndoEdit();
    void RedoEdit();
    bool CanUndo() const { return CanEdit() && History.CanUndo(); }
    bool CanRedo() const { return CanEdit() && History.CanRedo(); }
    void CancelEdit();
    void SetZoneLabels(bool Visible);
    void SetEquipmentLabels(bool Visible);
    void SetRouteVisible(bool Visible);
    void RouteAppendSelected();
    void RouteRemoveSelected();
    void RouteMoveSelected(int32 Delta);
    void SetRouteBend(double Cm);
    FString RouteText() const;
    void ViewportPointer(FVector2D Pixel, FKey Button, bool Pressed);
    void ViewportMove(FVector2D Pixel);
    void ViewportCaptureLost(){bPanning=bOrbiting=false;if(bDragging||bDraggingPart)CancelEdit();}
    void ViewportKey(FKey Key, bool Control, bool Shift);
    void PanCamera(FVector2D Delta);
    void OrbitCamera(FVector2D Delta);
    void FocusSelected();
    bool bZoneLabels = false;
    bool bEquipmentLabels = false;
    bool bRouteVisible = true;
    bool bHallSelected = false;
    FString PendingTypeId;
    FString PaletteCategory = TEXT("전체");


private:
    bool bAutoPlanAssemblyPaths=false;
    TMap<FString,TSharedPtr<const FFactoryCycleProgram>> VerifiedCycles;
    friend class UFactoryWheelProcessRunner;
    friend class UFactoryAssemblyProcessRunner;
    UPROPERTY() TObjectPtr<UFactoryAssemblyProcessRunner> AssemblyProcess;
    UPROPERTY() TObjectPtr<UFactoryWheelProcessRunner> WheelProcess;
    uint64 RunEpoch=0, NextRequestSequence=0;
    void EnsureRegistry();
    void BeginEdit();
    void EndEdit();
    void FinishDiscreteEdit();
    void RefreshDirty();
    void LoadViewSettings();
    void SaveViewSettings();
    void EditorTick();
    FFactoryLayoutItem ResizeBox() const;
    int32 HitResizeHandle(const FVector2D& Pixel) const;
    void PreviewResize(const FVector& Point);
    FFactoryLayoutItem ClampZoneChange(const FFactoryLayoutItem& Before,const FFactoryLayoutItem& Desired) const;
    void DrawEditorGuides();
    void AddRegisteredItem(const FString& TypeId, const FVector2D& Point);
    void Rebuild(bool bRefreshPanel = true);
    void BuildShell();
    void BuildVehicle();
    void ClearGenerated();
    void ApplyEditedItem();
    void RefreshHighlights();
    void RefreshPreviewWheel();
    UStaticMeshComponent* MakeMesh(USceneComponent* Parent, UStaticMesh* Mesh, FTransform Transform, bool Visible = true);
    void UpdateCamera();
    void OnPointerDown();
    void OnPointerUp();
    void OnWheelZoomIn();
    void OnWheelZoomOut();
    bool PointerOnFloor(FVector& Point) const;
    bool PointerOverPanel() const;
    void StepSimulation(double Seconds);
    void SetMotionTarget(const FVector& World, double Yaw);
    void UpdateMechanism();
    bool ValidateRun(FString& Error) const;
    FVector HubWorld() const;
    double VehicleYaw() const;
    FVector SupplyWorld() const;
    double SupplyYaw() const;
    void ChangeState(EFactoryRunState State);
    bool Obstructed(const FVector& Start, const FVector& End, FString& Obstacle) const;
    FString SlotPath(const FString& Slot) const;
    void RunChecks();
    bool RunUIChecks();
    void CaptureRuntime(float DeltaSeconds);
    UPROPERTY() TObjectPtr<UFactoryEquipmentRegistry> Registry;
    UPROPERTY() TObjectPtr<USceneComponent> HallRoot;
    UPROPERTY() TMap<FString, TObjectPtr<AFactoryEquipment>> Equipment;
    UPROPERTY() TArray<TObjectPtr<USceneComponent>> GeneratedComponents;
    UPROPERTY() TObjectPtr<USceneComponent> VehicleRoot;
    UPROPERTY() TObjectPtr<USceneComponent> WheelRoot;
    UPROPERTY() TObjectPtr<ACameraActor> ViewCamera;
    UPROPERTY(Transient) TObjectPtr<USceneCaptureComponent2D> WheelCloseupCapture;
    UPROPERTY(Transient) TObjectPtr<UTextureRenderTarget2D> WheelCloseupTarget;
    TSharedPtr<FSlateBrush> WheelCloseupBrush;
    bool bWheelCloseupVisible=false;
    bool bWheelCloseupCompact=true;
    bool bWheelCloseupControls=false,bWheelCloseupEvidence=false;
    int32 WheelCloseupIndex=INDEX_NONE; // INDEX_NONE follows the active wheel task.
    float WheelCloseupCaptureDelay=0;
    FVector2D WheelCloseupWindowOffset=FVector2D::ZeroVector;
    bool bWheelCloseupDragging=false;
    TSharedPtr<SBorder> WheelCloseupDragHandle;
    float WheelCloseupYawDeg=0;
    float WheelCloseupPitchDeg=0;
    float WheelCloseupDistanceCm=165;
    FVector WheelCloseupFocus=FVector::ZeroVector;
    int32 WheelCloseupFocusIndex=INDEX_NONE;
    bool bWheelCloseupFocusReady=false;
    FString WheelCloseupFocusLabel;
    int32 DoorCloseupViewSlot=0;
    bool bDoorInspectionMarkers=true;
    int32 CloseupQuality=1;
    double CloseupNextCaptureReal=0,CloseupStatsWall=0,CloseupStatsSim=0;
    int32 CloseupStatsFrames=0,CloseupStatsCaptures=0;
    double CloseupMeasuredFps=0,CloseupMeasuredRate=0,CloseupMeasuredCaptures=0;
    void SetCloseupQuality(int32 Quality);
    FString CloseupPerformanceSummary() const;
    TSharedPtr<SWidget> Panel;
    TSharedPtr<FFactoryInspectionModel> InspectionState;
    TSharedPtr<SScrollBox> PanelScroll;
    TSharedPtr<SFactoryViewport> ViewportSurface;
    FFactoryEditHistory History;
    FString SavedSnapshot;
    mutable FString ValidationKey,ValidationMessage;
    FVector2D PointerPixel=FVector2D::ZeroVector;
    FVector2D LastPointerPixel=FVector2D::ZeroVector;
    bool bHasViewportPointer=false;
    bool bPanning=false, bOrbiting=false;
    int32 ResizeHandle=-1;
    FFactoryLayoutItem ResizeStartBox;
    double CameraYaw=-90, CameraPitch=-46;
    bool bInputConfigured = false;
    bool bDragging = false;
    FVector DragStart = FVector::ZeroVector;
    FVector2D DragOffset = FVector2D::ZeroVector;
    FVector2D CameraCentre = FVector2D(4200, -150);
    double CameraWidth = 2400;
    double SimRemainder = 0;
    double StateSeconds = 0;
    FVector JointPosition = FVector::ZeroVector;
    FVector JointVelocity = FVector::ZeroVector;
    FVector JointIntegral = FVector::ZeroVector;
    FVector JointTarget = FVector::ZeroVector;
    double ToolYaw = 0;
    double TargetYaw = 0;
    double YawVelocity = 0;
    double YawIntegral = 0;
    bool bHoldingWheel = false;
    bool bWheelInstalled = false;
    bool bCapturing = false;
    bool bUIProbeDone=false, bUIProbePassed=false;
    int32 CaptureStage = 0;
    double CaptureClock = 0;
};

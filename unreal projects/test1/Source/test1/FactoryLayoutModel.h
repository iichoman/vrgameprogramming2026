#pragma once
#include "CoreMinimal.h"
#include "FactoryTaskModel.h"

// Plain layout data, independent of rendered meshes and actors. All lengths are cm.
enum class EFactoryItemKind : uint8 { Zone, VehicleStation, WheelSupply, CartesianHandler, Conveyor, ArticulatedRobot };

struct FFactoryRobotSettings
{
    double Travel=1.0;
    double Approach=1.0;
    double Return=1.0;
    double PositionMm=5.0;
    double AngleDeg=1.0;
    double Friction=0.75;
    double GripN=2000.0;
    double VacuumPa=60000.0;
    // Unset imports the stock cabin recipe. An explicit empty list is unassigned.
    TOptional<TArray<FString>> CabinPorts;
    TSet<FString> FastParts; // Per robot and source part. Empty in older layouts.
    bool SensorsConnected=true;
};

struct FFactoryLayoutItem
{
    FString Id;
    FFactoryRobotSettings Robot;
    FString TypeId; // Registry ID; empty legacy values resolve from Kind.
    FString NameKo;
    FString NameEn;
    FString Role = TEXT("work");
    EFactoryItemKind Kind = EFactoryItemKind::Zone;
    FVector2D Position = FVector2D::ZeroVector;
    FVector2D Size = FVector2D(600, 400);
    double Yaw = 0;
    FString EffectiveTypeId() const;
    FString DisplayName() const { return NameKo + TEXT(" (") + NameEn + TEXT(")"); }
    FTransform Transform(double Z = 0) const { return FTransform(FRotator(0, Yaw, 0), FVector(Position.X, Position.Y, Z)); }
};

struct FFactoryLayout
{
    FVector2D HallOrigin = FVector2D::ZeroVector; // left edge X, centre Y
    TArray<FString> ProcessOrder; // Explicit IDs, never inferred from positions
    double RouteBendCm = 120;
    double LengthCm = 7200;
    double WidthCm = 4000;
    TArray<FFactoryLayoutItem> Items;
    FString StationId = TEXT("station_1");
    FString SupplyId = TEXT("supply_1");
    FString HandlerId = TEXT("handler_1");
    TMap<FString,FString> AssemblyBindings; // Legacy migration only
    bool bTasksInitialized=false;
    int32 LayoutVersion=5;
    bool bCabinCellsInitialized=false;
    double P2PitchCm=0.; // zero identifies the original non-uniform P2 template
    TMap<FString,FVector> PartOffsetsCm; // Supply offsets in world axes; editable only while stopped.
    TArray<FFactoryTask> Tasks;
    static FFactoryLayout Default();
    static FFactoryLayout LegacyDefault();
    static FString KindName(EFactoryItemKind Kind);
    static bool ParseKind(const FString& Name, EFactoryItemKind& Out);
    bool Validate(FString& Error) const;
    FString ToJson() const;
    static bool FromJson(const FString& Json, FFactoryLayout& Out, FString& Error);
    FFactoryLayoutItem* Find(const FString& Id);
    const FFactoryLayoutItem* Find(const FString& Id) const;
    bool Contains(const FFactoryLayoutItem& Item) const;
    static bool Overlaps(const FFactoryLayoutItem& A, const FFactoryLayoutItem& B, double MarginCm = 0);
    static bool SegmentHits(const FVector& A, const FVector& B, const FFactoryLayoutItem& Obstacle, double InflateCm);
};

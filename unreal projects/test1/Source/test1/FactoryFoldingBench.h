#pragma once

#include "VehicleProcessTest.h"
#include "FactoryFoldingBench.generated.h"

class AFactoryPhysicsBody;
class FJsonObject;
class UPhysicsConstraintComponent;
struct FFactoryChaosPart;
struct FFactorySeatMountPoint;
enum class EFactoryModuleStep : uint8;

/** P2's rear-seat cassette travels with the backrest mechanically locked at its transport angle.
 * The docking jig unfolds it on a transverse hinge after the empty wrist clears. */
UCLASS(NotBlueprintable)
class TEST1_API AFactoryFoldingBench : public AVehicleProcessModule
{
    GENERATED_BODY()
public:
    static constexpr const TCHAR* PartId=TEXT("module:Seat_Folding_Bench");
    static constexpr const TCHAR* JigId=TEXT("RearSeat_InstallJig");
    // P2 design estimate: 13 kg cushion/carrier and 9 kg paired backs/hinge.
    static constexpr double TransportMassKg=22.;
    static AFactoryFoldingBench* Build(AActor* Car,FString& Error);
    static AFactoryFoldingBench* BuildAt(AActor* Car,const FTransform& InCar,FString& Error);
    UFUNCTION(CallInEditor,Category="Factory|Stock") bool PrepareFoldedStock();
    void ReturnSupply(bool Shipped);
    FTransform SupplyResetPose() const {return InletPose.Get(GetActorTransform());}
    AVehicleProcessModule* Receiver() const { return Jig; }
    static void AppendDatums(TArray<FFactorySeatMountPoint>& Out);
    void BindJig(AFactoryPhysicsBody* Body,UPhysicsConstraintComponent* CarMount);
    AFactoryPhysicsBody* DockSupport(const AFactoryPhysicsBody* Car) const;
    bool PrepareDeploymentShapes(const FFactoryChaosPart& Part);
    bool AlignedToJig(const FFactoryChaosPart& Part) const;
    EFactoryModuleStep Deploy(FFactoryChaosPart& Part,double Dt,FString& Status);
    bool IsLatched() const;
    void SampleGrip(bool Gripped);
    FGuid TransportGeometry(FGuid Current) const {return FoldedGeometry.IsValid()?FoldedGeometry:Current;}
    void ReplaceUninstalledStock(){Pickups=0;bHeld=false;TransportAngles.Reset();}
    void Record(FJsonObject& Report) const;
    virtual void PostRegisterAllComponents() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
private:
    UPROPERTY() TObjectPtr<USceneComponent> BackVisual;
    TOptional<FTransform> InletPose;
    static AFactoryFoldingBench* BindAt(AActor* Car,const FTransform& InCar,AFactoryFoldingBench* Stock,FString& Error);
    UPROPERTY(Transient) TObjectPtr<AVehicleProcessModule> Jig;
    UPROPERTY(Transient) TObjectPtr<AFactoryPhysicsBody> JigBody;
    UPROPERTY(Transient) TObjectPtr<UPhysicsConstraintComponent> JigMount;
    UPROPERTY(Transient) TObjectPtr<AFactoryPhysicsBody> BackBody;
    UPROPERTY(Transient) TObjectPtr<AFactoryPhysicsBody> BaseBody;
    UPROPERTY(Transient) TObjectPtr<UPhysicsConstraintComponent> Hinge;
    UPROPERTY(Transient) TObjectPtr<UPhysicsConstraintComponent> Latch;
    bool StartHinge(FFactoryChaosPart& Part);
    double AngleDegrees() const;
    double Elapsed=0.,Settled=0.,Hold=0.,HingeIntegral=0.;
    TOptional<FVector2D> TransportAngles;
    FGuid FoldedGeometry;
    int32 Pickups=0;
    bool bHeld=false;
};

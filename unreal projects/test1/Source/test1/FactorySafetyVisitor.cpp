#include "FactorySafetyVisitor.h"
#include "Components/StaticMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "DrawDebugHelpers.h"

AFactorySafetyVisitor::AFactorySafetyVisitor()
{
    PrimaryActorTick.bCanEverTick=true;
    SetRootComponent(CreateDefaultSubobject<USceneComponent>(TEXT("VisitorRoot")));
    Tags.Add(TEXT("FactorySafetyPerson"));
}

UStaticMeshComponent* AFactorySafetyVisitor::Shape(USceneComponent* Parent,const TCHAR* Asset,FVector Size,FVector Offset,FLinearColor Color)
{
    auto* C=NewObject<UStaticMeshComponent>(this,NAME_None,RF_Transient);AddInstanceComponent(C);
    C->SetupAttachment(Parent);C->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,Asset));
    C->SetRelativeScale3D(Size/100.);C->SetRelativeLocation(Offset);
    C->SetCollisionEnabled(ECollisionEnabled::NoCollision);C->SetCastShadow(false);C->RegisterComponent();
    auto* Base=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/DigitalTwin/Factory/Runtime/M_FactoryTint"));
    if(!Base)Base=LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/BasicShapes/BasicShapeMaterial"));
    if(Base){auto* M=UMaterialInstanceDynamic::Create(Base,C);M->SetVectorParameterValue(TEXT("Tint"),Color);C->SetMaterial(0,M);}
    return C;
}

bool AFactorySafetyVisitor::BeginVisit(AActor* Arm,double SafetyRadiusCm,const FBox& VehicleBounds,TConstArrayView<FBox> OtherVehicles)
{
    if(!IsValid(Arm)||SafetyRadiusCm<=0)return false;
    TargetArm=Arm;Radius=SafetyRadiusCm;
    const FVector Base=Arm->GetActorLocation();
    const FVector Away=VehicleBounds.IsValid?(Base-VehicleBounds.GetCenter()).GetSafeNormal2D():Arm->GetActorRightVector().GetSafeNormal2D();
    if(Away.IsNearlyZero())return false;
    bool Found=false;
    for(double Angle:{0.,45.,-45.,90.,-90.,180.})
    {
        const FVector Side=FRotator(0,Angle,0).RotateVector(Away);
        const FVector Along=FVector(-Side.Y,Side.X,0);
        const FVector Mid=Base+Side*(SafetyRadiusCm+40.);
        const FVector CandidateStart=Mid-Along*(SafetyRadiusCm+190.);
        const FVector CandidateEnd=Mid+Along*(SafetyRadiusCm+190.);
        const auto Crosses=[&](FBox Bounds)
        {
            if(!Bounds.IsValid)return false;
            Bounds=Bounds.ExpandBy(FVector(50,50,0));Bounds.Min.Z=-BIG_NUMBER;Bounds.Max.Z=BIG_NUMBER;
            return Bounds.IsInsideOrOn(CandidateStart)||Bounds.IsInsideOrOn(CandidateEnd)
                ||FMath::LineBoxIntersection(Bounds,CandidateStart,CandidateEnd,CandidateEnd-CandidateStart);
        };
        if(Crosses(VehicleBounds))continue;
        bool Blocked=false;
        for(const auto& Bounds:OtherVehicles)if(Crosses(Bounds)){Blocked=true;break;}
        if(Blocked)continue;
        Start=CandidateStart;End=CandidateEnd;Found=true;break;
    }
    if(!Found)return false;
    Duration=FVector::Distance(Start,End)/65.;
    SetActorLocation(Start);SetActorRotation((End-Start).Rotation());
    VisualRoot=NewObject<USceneComponent>(this,TEXT("OperatorVisual"),RF_Transient);
    AddInstanceComponent(VisualRoot);VisualRoot->SetupAttachment(GetRootComponent());VisualRoot->RegisterComponent();
    const TCHAR* Cube=TEXT("/Engine/BasicShapes/Cube.Cube");
    const TCHAR* Sphere=TEXT("/Engine/BasicShapes/Sphere.Sphere");
    const FLinearColor Orange(1.,.32,.025),Yellow(1.,.82,.05),Dark(.08,.12,.17),Skin(.68,.45,.3);
    Shape(VisualRoot,Cube,FVector(36,23,54),FVector(0,0,109),Orange);
    Shape(VisualRoot,Cube,FVector(38,25,6),FVector(0,0,125),Yellow);
    Shape(VisualRoot,Sphere,FVector(25,25,25),FVector(0,0,153),Skin);
    Shape(VisualRoot,Sphere,FVector(31,31,10),FVector(0,0,169),Yellow);
    Shape(VisualRoot,Cube,FVector(13,15,47),FVector(0,-27,101),Orange);
    Shape(VisualRoot,Cube,FVector(13,15,47),FVector(0,27,101),Orange);
    LeftLeg=Shape(VisualRoot,Cube,FVector(15,17,68),FVector(0,-10,40),Dark);
    RightLeg=Shape(VisualRoot,Cube,FVector(15,17,68),FVector(0,10,40),Dark);
    return true;
}

void AFactorySafetyVisitor::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);
    auto* Arm=TargetArm.Get();if(!Arm){Destroy();return;}
    // Do not jump across the monitored zone during a long editor frame.
    Elapsed+=FMath::Clamp(DeltaSeconds,0.f,.05f);
    const double Alpha=FMath::Clamp(Elapsed/Duration,0.,1.);
    SetActorLocation(FMath::Lerp(Start,End,Alpha));
    const double Distance=FVector::Dist2D(GetActorLocation(),Arm->GetActorLocation());
    const bool Inside=Distance<Radius+50.;
    if(Inside!=bInside)
        UE_LOG(LogTemp,Display,TEXT("FACTORY_SAFETY_WORKER_%s robot=%s distance_cm=%.1f"),
            Inside?TEXT("ENTER"):TEXT("EXIT"),*Arm->GetName(),Distance);
    bInside=Inside;bEntered|=Inside;
    if(LeftLeg&&RightLeg)
    {const double Walk=FMath::Sin(Elapsed*9.)*18.;LeftLeg->SetRelativeRotation(FRotator(Walk,0,0));RightLeg->SetRelativeRotation(FRotator(-Walk,0,0));}
    const FVector Centre=Arm->GetActorLocation()+FVector(0,0,3);
    DrawDebugCircle(GetWorld(),Centre,Radius+50.,48,Distance<Radius+50.?FColor::Red:FColor::Yellow,false,0,0,2.,FVector::ForwardVector,FVector::RightVector,false);
    if(Elapsed>Duration+1.)Destroy();
}

FString AFactorySafetyVisitor::Status() const
{
    if(!TargetArm.IsValid())return TEXT("작업자 호출 종료");
    if(!bEntered)return TEXT("작업자 접근 중 · 로봇 안전 구역 감시");
    if(bInside)return TEXT("작업자 구역 진입 · 로봇 안전 정지");
    return TEXT("작업자 퇴장 · 안전 구역 비움 확인");
}

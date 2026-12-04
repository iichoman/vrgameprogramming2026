#include "FactoryCabinArm.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Engine/OverlapResult.h"
#include "FactoryPhysicsBody.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace
{
constexpr double LinkLength=220.;
void Link(UStaticMeshComponent* Mesh,const FVector& Start,const FVector& End,double Width)
{
    Mesh->SetRelativeLocationAndRotation((Start+End)*.5,(End-Start).Rotation());
    Mesh->SetRelativeScale3D(FVector((End-Start).Size(),Width,Width)/100.);
}
}

UStaticMeshComponent* AFactoryCabinArm::Block(FVector Position,FVector Size,FLinearColor Color)
{
    auto* C=NewObject<UStaticMeshComponent>(this);
    AddInstanceComponent(C);
    C->SetupAttachment(VisualRoot);
    C->SetMobility(EComponentMobility::Movable);
    C->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube")));
    C->SetRelativeLocation(Position);
    C->SetRelativeScale3D(Size/100.);
    C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    C->SetGenerateOverlapEvents(false);
    // Source-mesh planners see this equipment as an obstacle. The bridge
    // and arm links have an IK solution; the wrist has its own Chaos body.
    C->SetCastShadow(false);
    if(auto* M=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/DigitalTwin/Factory/Runtime/M_FactoryTint")))
    {
        auto* Tint=UMaterialInstanceDynamic::Create(M,C);
        Tint->SetVectorParameterValue(TEXT("Tint"),Color);
        C->SetMaterial(0,Tint);
    }
    C->RegisterComponent();
    Parts.Add(C);
    return C;
}
void AFactoryCabinArm::Configure(const FFactoryLayoutItem& Item,UStaticMesh* Replacement)
{
    Super::Configure(Item);
    bGlass=Item.TypeId==TEXT("glazing_robot");
    for(UStaticMeshComponent* Part:Parts)if(Part->ComponentHasTag(TEXT("EquipmentFootprint")))Part->SetVisibility(false);
    const double RailHalfWidth=bGlass?705.:810.,BridgeHeight=bGlass?395.:350.;
    const FLinearColor Steel(.18f,.23f,.27f),Accent=bGlass?FLinearColor(.035f,.52f,.67f):FLinearColor(.95f,.40f,.06f);
    for(double Y:{-RailHalfWidth,RailHalfWidth})
    {
        Block(FVector(0,Y,BridgeHeight+20),FVector(650,16,20),Steel);
        for(double X:{-312.,312.})
            Block(FVector(X,Y,BridgeHeight/2),FVector(18,18,BridgeHeight+20),Steel);
    }
    Bridge=Block({},FVector(22,2*RailHalfWidth+18,20),Steel);
    Carriage=Block({},FVector(42,55,28),Accent);
    Upper=Block({},FVector(100,18,18),Accent);
    Forearm=Block({},FVector(100,12,12),Accent);
    Elbow=Block({},FVector(24,26,24),Steel);
    Flange=Block({},FVector(12,12,8),Steel);
    DisplayPose(Home());
}
FTransform AFactoryCabinArm::Home() const
{
    return FTransform(FVector(0,bGlass?420.:-420.,230.))*GetActorTransform();
}
void AFactoryCabinArm::GuideForearmThrough(const FVector& WorldCentre,double Side)
{
    ApertureLocal=GetActorTransform().InverseTransformPosition(WorldCentre);
    ApertureSide=FMath::Sign(Side);
}
bool AFactoryCabinArm::Solve(const FTransform& Shoe,FVector& A,FVector& B,FVector& C) const
{
    C=GetActorTransform().InverseTransformPosition(Shoe.TransformPosition(FVector(0,0,27)));
    const double RailHalfWidth=bGlass?705.:810.,BridgeHeight=bGlass?395.:350.;
    if(ApertureSide!=0. && !bGlass)
    {
        // Choose the redundant gantry axes so the forearm enters through the
        // rear opening. Both links keep their actual 220 cm lengths.
        const FVector ToOpening=ApertureLocal-C;
        const double Inside=ToOpening.Y*ApertureSide;
        const double Blend=FMath::SmoothStep(0.,25.,Inside);
        const double Across=FMath::Max(25.,Inside);
        const FVector Horizontal=FVector(ToOpening.X*Blend,ApertureSide*Across,0.).GetSafeNormal();
        const double DZ=ToOpening.Z*Blend/Across;
        const double WristToElbowZ=FMath::Clamp(LinkLength*DZ/FMath::Sqrt(1.+DZ*DZ),
            FMath::Clamp(BridgeHeight-LinkLength+3.-C.Z,-LinkLength+1.,LinkLength-1.),LinkLength-1.);
        B=C+Horizontal*FMath::Sqrt(LinkLength*LinkLength-WristToElbowZ*WristToElbowZ)+FVector::UpVector*WristToElbowZ;
        A=FVector(FMath::Clamp(B.X,-310.,310.),B.Y,BridgeHeight);
        const double Slide2=LinkLength*LinkLength-FMath::Square(A.Z-B.Z)-FMath::Square(A.X-B.X);
        if(Slide2<0. || C.ContainsNaN())return false;
        A.Y+=ApertureSide*FMath::Sqrt(Slide2);
        if(FMath::Abs(A.Y)>RailHalfWidth-20.)
        {
            A.Y=FMath::Clamp(A.Y,-RailHalfWidth+20.,RailHalfWidth-20.);
            const double Reach2=LinkLength*LinkLength-FMath::Square(A.Z-B.Z)-FMath::Square(A.Y-B.Y);
            if(Reach2<0.)return false;
            const double Along=FMath::Sqrt(Reach2);
            A.X=B.X+Along<=310.?B.X+Along:B.X-Along;
        }
        return FMath::Abs(A.X)<=310.;
    }
    // Fold across the rail, away from the neighboring wheel/door stations.
    // Offset the carriage towards the opposite side so the elbow folds up.
    // Seat loads enter through either opening. Turn the elbow towards the
    // occupied side aisle, with a continuous swivel across the centre aisle.
    const double Swivel=HALF_PI*FMath::Clamp(C.Y/35.,-1.,1.);
    const FVector Outward=bGlass?FVector::ForwardVector:FVector(FMath::Cos(Swivel),FMath::Sin(Swivel),0.);
    const FVector Guide=C+(bGlass?75.:-75.)*Outward;
    A=FVector(FMath::Clamp(Guide.X,-310.,310.),
              FMath::Clamp(Guide.Y,-RailHalfWidth+20,RailHalfWidth-20),BridgeHeight);
    FVector Delta=C-A;
    const double D=Delta.Size();
    if(D<1. || D>2*LinkLength || C.ContainsNaN())return false;
    FVector Normal=FVector::VectorPlaneProject(Outward,Delta/D).GetSafeNormal();
    if(Normal.IsNearlyZero())Normal=FVector::UpVector;
    B=(A+C)*.5+Normal*FMath::Sqrt(FMath::Max(0.,LinkLength*LinkLength-D*D*.25));
    return true;
}
bool AFactoryCabinArm::Tracks(const FTransform& Pose) const
{
    FVector A,B,C;
    return Solve(Pose,A,B,C);
}
bool AFactoryCabinArm::LoadPathClear(const FTransform& Pose,const AActor* Wrist,FString& Blocker,
    const AFactoryPhysicsBody* ProjectedPart,const FTransform* ProjectedPose) const
{
    FVector A,B,C;
    if(!Solve(Pose,A,B,C)){Blocker=TEXT("링크 도달 범위");return false;}
    FCollisionQueryParams Query(SCENE_QUERY_STAT(CabinArmLinks),false,this);
    Query.AddIgnoredActor(Wrist);
    if(ProjectedPart)Query.AddIgnoredActor(ProjectedPart);
    auto Clear=[&](FVector Start,FVector End,double Width,const TCHAR* Name)
    {
        Start=GetActorTransform().TransformPosition(Start);
        End=GetActorTransform().TransformPosition(End);
        const FVector Delta=End-Start;
        const FTransform LinkWorld(Delta.Rotation().Quaternion(),(Start+End)*.5);
        const auto Shape=FCollisionShape::MakeBox(FVector(Delta.Size(),Width,Width)*.5);
        if(ProjectedPart && ProjectedPose)
        {
            // Query the real cooked workpiece in its current rack frame using
            // the link pose relative to the proposed carried/installed pose.
            const FTransform AtRack=LinkWorld.GetRelativeTransform(*ProjectedPose)*ProjectedPart->VisualPose();
            if(ProjectedPart->Body->OverlapComponent(AtRack.GetLocation(),AtRack.GetRotation(),Shape))
            {Blocker=FString(Name)+TEXT(" · ")+ProjectedPart->PartId;return false;}
        }
        TArray<FOverlapResult> Hits;
        GetWorld()->OverlapMultiByObjectType(Hits,LinkWorld.GetLocation(),LinkWorld.GetRotation(),
            FCollisionObjectQueryParams::AllObjects,Shape,Query);
        for(const auto& Hit:Hits)
        {
            const auto* Comp=Hit.GetComponent();
            if(!Comp||!Comp->IsPhysicsCollisionEnabled()||Comp->GetCollisionResponseToChannel(ECC_PhysicsBody)!=ECR_Block)continue;
            const auto* Rigid=Cast<AFactoryPhysicsBody>(Hit.GetActor());
            Blocker=FString(Name)+TEXT(" · ")+(Rigid?Rigid->PartId:GetNameSafe(Hit.GetActor()));
            return false;
        }
        return true;
    };
    return Clear(A,B,18.,TEXT("상완")) && Clear(B,C,12.,TEXT("전완"));
}
void AFactoryCabinArm::DisplayPose(const FTransform& Pose)
{
    FVector A,B,C;
    if(!Solve(Pose,A,B,C))return;
    Bridge->SetRelativeLocation(FVector(A.X,0,A.Z+10));
    Carriage->SetRelativeLocation(A);
    Link(Upper,A,B,18.);
    Link(Forearm,B,C,12.);
    Elbow->SetRelativeLocation(B);
    Flange->SetWorldLocationAndRotation(GetActorTransform().TransformPosition(C),Pose.GetRotation());
}

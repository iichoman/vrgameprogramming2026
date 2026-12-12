#include "FactoryP2Line.h"
#include "FactoryLayoutModel.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "ProceduralMeshComponent.h"
#include "Materials/MaterialInterface.h"

namespace FactoryP2Line
{
bool IsMap(const UWorld* World)
{
    return World && World->GetMapName().EndsWith(TEXT("factory_p2"),ESearchCase::IgnoreCase);
}

void AlignEquipment(FFactoryLayout& Layout, FVector& DoorOffset)
{
    const FVector Axis=DoorOffset.GetSafeNormal();
    if(Axis.IsNearlyZero())return;
    // Old P2 saves used 50% and 73% of the door offset. Preserve each
    // robot's local installation offset, tooling, tuning and assignments.
    for(auto& I:Layout.Items)
    {
        const auto Type=I.EffectiveTypeId();
        const int32 Bay=Type==TEXT("assembly_door")?Door:Type==TEXT("glazing_robot")?Glass:
            (Type==TEXT("seat_robot") || Type==TEXT("seat_robot_left") || Type==TEXT("seat_robot_right"))?Seat:0;
        if(!Bay)continue;
        const double Fraction=Bay==Door?1.:Bay==Glass?.73:.50;
        const double Old=Layout.P2PitchCm>0.?Bay*Layout.P2PitchCm:Fraction*DoorOffset.Size();
        I.Position+=FVector2D(Axis)*(Bay*PitchCm-Old);
    }
    DoorOffset=Axis*(Door*PitchCm);
    Layout.P2PitchCm=PitchCm;
}

namespace
{
    // The original CAD belt is a closed loop. Stretching that mesh also
    // stretches both pulley arcs. Extrude the two straight runs between
    // circular ends of the original radius instead. One mesh per belt.
    void FitBelt(AStaticMeshActor& Part,double Span,double Unit,const FTransform& Datum)
    {
        auto* Source=Part.GetStaticMeshComponent();
        auto* Belt=NewObject<UProceduralMeshComponent>(&Part,NAME_None,RF_Transactional);
        Part.AddInstanceComponent(Belt);
        Belt->SetMobility(EComponentMobility::Movable);
        Belt->SetupAttachment(Part.GetRootComponent());
        Belt->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Belt->SetGenerateOverlapEvents(false);
        Belt->SetCastShadow(false);
        Belt->SetWorldTransform(Datum);
        auto* Rubber=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/DigitalTwin/Camry/FullVehicleTest/Materials/M_FullVehicle_Rubber"));
        Belt->SetMaterial(0,Rubber?Rubber:Source->GetMaterial(0));
        TArray<FVector> V;
        TArray<int32> Faces;
        TArray<FVector> Normals;
        TArray<FVector2D> UV;
        constexpr int32 Cuts=16,Count=2*(Cuts+1);
        // Local X runs from the infeed to the drive. The section is 40 mm wide.
        for(int32 I=0;I<Count;++I)
        {
            const bool Drive=I<=Cuts;
            const double A=PI*((Drive?-.5:.5)+double(I%(Cuts+1))/Cuts);
            const FVector N(FMath::Cos(A),0,FMath::Sin(A));
            const FVector P(Drive?Span:0.,0,0);
            for(int32 K=0;K<4;++K)
            {
                const double Sign=(K==0||K==3)?-1.:1.;
                const FVector Point=P+Unit*(N*(K<2?4.47:4.17)+FVector(0,Sign*2.,0));
                V.Add(Point);Normals.Add(K<2?N:-N);UV.Add(FVector2D(I,Sign*.5+.5));
                const int32 A0=4*I+K,B0=4*I+(K+1)%4,A1=(A0+4)%(4*Count),B1=(B0+4)%(4*Count);
                Faces.Append({A0,A1,B0,B0,A1,B1});
            }
        }
        Belt->CreateMeshSection(0,V,Faces,Normals,UV,TArray<FColor>(),TArray<FProcMeshTangent>(),false);
        Source->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Source->SetVisibility(false,false);Source->SetHiddenInGame(true,false);
        Belt->RegisterComponent();
    }
}

bool FitTraverse(AActor& Carrier,const FTransform& Deck,const FVector& Size,
    const FVector& InletCentre,const FVector& ExitCentre)
{
    static const FName Calibrated(TEXT("P2Traverse187Fitted"));
    if(Carrier.ActorHasTag(Calibrated))return true;
    TArray<AStaticMeshActor*> Pieces;
    AActor* Fixed=nullptr;
    int32 Plates=0,Guides=0,Belts=0,Slides=0;
    for(TActorIterator<AStaticMeshActor> It(Carrier.GetWorld());It;++It)
    {
        auto* Parent=It->GetAttachParentActor();
        if(!Parent || !It->ActorHasTag(TEXT("WheelTransport187")))continue;
        UStaticMesh* Mesh=It->GetStaticMeshComponent()->GetStaticMesh();
        if(!Mesh || !Mesh->GetPathName().StartsWith(TEXT("/Game/DigitalTwin/Traverse187/")))continue;
        if(Parent!=&Carrier)Fixed=Parent;
        Pieces.Add(*It);
        const FString Name=Mesh->GetName();
        Plates+=Name.StartsWith(TEXT("0187_201_"));
        Guides+=Mesh->GetBounds().BoxExtent.X>55.f && Mesh->GetBounds().BoxExtent.X<57.f;
        Belts+=Name.StartsWith(TEXT("0187_103_"));
        Slides+=Name.StartsWith(TEXT("0187_202_"));
    }
    if(!Fixed || Plates!=1 || Guides!=2 || Belts!=2 || Slides!=1)
    {
        UE_LOG(LogTemp,Warning,TEXT("P2_TRAVERSE_MISSING parts=%d plate=%d guide=%d belt=%d slide=%d"),Pieces.Num(),Plates,Guides,Belts,Slides);
        return false;
    }

    const FQuat Q=Deck.GetRotation();
    const FVector X=Q.GetAxisX(),Y=Q.GetAxisY(),Z=FVector::UpVector;
    // Use the actual deck underside. 18 mm base plate and 174 mm slide
    // share one uniform CAD unit. No scale changes to the transport datum,
    // the physical skid, lift support constraints or the car's encoder.
    const double Unit=(Deck.GetLocation().Z-Size.Z*.5)/(1.8+17.4);
    if(Unit<=0.)return false;
    const double Overrun=Size.X*.5+55.;
    const FVector Lead=FVector(InletCentre.X,InletCentre.Y,1.8*Unit)-X*Overrun;
    const FVector Drive=FVector(ExitCentre.X,ExitCentre.Y,1.8*Unit)+X*Overrun;
    const FVector Middle=(Lead+Drive)*.5;
    const FVector Slide(Deck.GetLocation().X,Deck.GetLocation().Y,Lead.Z);
    const double Span=FVector::DotProduct(Drive-Lead,X);
    if(Span<=Size.X)return false;
    // Store the source world transforms before normalising the fixed parent.
    TArray<FTransform> Source;
    for(const auto* Part:Pieces)Source.Add(Part->GetActorTransform());
    Fixed->Modify();
    Fixed->GetRootComponent()->SetMobility(EComponentMobility::Movable);
    Fixed->SetActorTransform(FTransform(Q,Middle),false,nullptr,ETeleportType::TeleportPhysics);
    for(int32 I=0;I<Pieces.Num();++I)
    {
        auto* Part=Pieces[I];
        auto* C=Part->GetStaticMeshComponent();
        UStaticMesh* Mesh=C->GetStaticMesh();
        const auto Bounds=Mesh->GetBounds();
        const FString Name=Mesh->GetName(),Path=Mesh->GetPathName();
        const bool Moving=Part->GetAttachParentActor()==&Carrier;
        const bool Block=Path.Contains(TEXT("_SA02_"));
        const double Side=Path.Contains(TEXT("_SA02_1/"))?-1.:1.;
        const FQuat Rotation=Q*Source[I].GetRotation();
        const FVector P=Source[I].GetLocation();
        const bool Far=P.X>0.;
        const FVector Endpoint=Far?Drive:Lead;
        FVector Scale(Unit),Origin;
        auto Centred=[&](const FVector& Centre){return Centre-Rotation.RotateVector(Scale*FVector(Bounds.Origin));};
        Part->Modify();C->Modify();C->SetMobility(EComponentMobility::Movable);
        if(Name.StartsWith(TEXT("0187_201_")))
        {
            // Plate runs along CAD Y. Only the longitudinal dimension changes.
            Scale.Y=(Span+84.*Unit)/(2.*Bounds.BoxExtent.Y);
            Origin=Centred(Middle-Z*(.9*Unit));
        }
        else if(Block && Bounds.BoxExtent.X>55.f && Bounds.BoxExtent.X<57.f)
        {
            // Ground guides and the four carriage shoes share one centre line.
            Scale.X=(Span-42.*Unit)/(2.*Bounds.BoxExtent.X);
            Origin=Centred(Middle+Unit*(Y*(Side*18.5)+Z*1.1));
        }
        else if(Name.StartsWith(TEXT("0187_103_")))
        {
            const FVector Pulley=Lead+Unit*(Y*(Side*27.)+Z*9.57);
            Origin=Centred(Pulley+X*(Span*.5));
        }
        else if(Moving && Block)
        {
            const double DX=Bounds.Origin.X<0.?-18.:18.;
            Origin=Centred(Slide+Unit*(X*DX+Y*(Side*18.5)+Z*2.15));
        }
        else if(Moving)
        {
            // Undo the inherited 8x longitudinal and 2x lateral CAD offsets.
            const FVector Local=P-Carrier.GetActorLocation();
            Origin=Slide+Unit*Q.RotateVector(FVector((Local.X+480.)/8.,(Local.Y+70.)/2.,Local.Z));
        }
        else if(Path.Contains(TEXT("_Assy/")))
        {
            const double Anchor=Far?827.:-228.;
            const double DX=Name.StartsWith(TEXT("Object_SCB8-50"))?0.:(P.X-Anchor)/2.;
            Origin=Endpoint+Unit*Q.RotateVector(FVector((Far?-39.:39.)+DX,P.Y/2.,P.Z-2.));
        }
        else if(Block && Name.StartsWith(TEXT("Object_SCB6-20")))
        {
            Origin=Lead+Unit*(X*26.+Y*(Side*18.5)+Z*1.3);
        }
        else
        {
            // Retain each compact assembly around its own drive centre. This
            // includes the servo and its short secondary belt and cross shaft.
            const double Anchor=Block?(Far?1375.:-515.):1386.;
            FVector Local((P.X-Anchor)/2.,P.Y/2.,P.Z-2.);
            if(Path.Contains(TEXT("_SA04/")))
            {
                // The short belt has 214 mm of horizontal pulley spacing.
                // Match its driven end to the centre of pulley 213 (SA03).
                Local.X=(P.X-1387.)/2.+21.4;
                Local.Y=(P.Y+83.95)/2.+2.89;
            }
            Origin=Endpoint+Unit*Q.RotateVector(Local);
        }
        Part->SetActorTransform(FTransform(Rotation,Origin,Scale),false,nullptr,ETeleportType::TeleportPhysics);
        if(Name.StartsWith(TEXT("0187_103_")))
            FitBelt(*Part,Span,Unit,FTransform(Q,Lead+Unit*(Y*(Side*27.)+Z*9.57)));
    }
    Carrier.Modify();Carrier.Tags.AddUnique(Calibrated);
    UE_LOG(LogTemp,Display,TEXT("P2_TRAVERSE_FIT parts=%d span_cm=%.2f uniform=%.5f guides=%d belts=%d"),
        Pieces.Num(),Span,Unit,Guides,Belts);
    return true;
}
}

#include "FactoryChaosSimulation.h"
#include "ProceduralMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"

void UFactoryChaosSimulation::ClearWheelLaserVisual()
{
    if(WheelLaserSheet)WheelLaserSheet->ClearAllMeshSections();
    if(WheelLaserContour)WheelLaserContour->ClearAllMeshSections();
    if(WheelLaserContact)WheelLaserContact->SetVisibility(false);
}

void UFactoryChaosSimulation::UpdateWheelLaserVisual()
{
    FVector Origin,Center;FQuat Rotation;float Progress=0;
    if(!ActiveWheelLaserVisual(Origin,Center,Rotation,Progress))
    {WheelLaserVisualSeconds=0;ClearWheelLaserVisual();return;}
    WheelLaserVisualSeconds+=GetWorld()?GetWorld()->GetDeltaSeconds():.05;
    if(WheelLaserSheet&&WheelLaserVisualSeconds<.05)return;
    WheelLaserVisualSeconds=0;
    AActor* Owner=GetOwner();
    if(!IsValid(Owner)||!Owner->GetRootComponent())return;
    if(!WheelLaserSheet)
    {
        WheelLaserSheet=NewObject<UProceduralMeshComponent>(Owner,TEXT("ChaosWheelLaserSheet"),RF_Transient);
        WheelLaserContour=NewObject<UProceduralMeshComponent>(Owner,TEXT("ChaosWheelLaserContour"),RF_Transient);
        WheelLaserContact=NewObject<UStaticMeshComponent>(Owner,TEXT("ChaosWheelLaserContact"),RF_Transient);
        for(UProceduralMeshComponent* Mesh:{WheelLaserSheet.Get(),WheelLaserContour.Get()})
        {
            Owner->AddInstanceComponent(Mesh);Mesh->SetupAttachment(Owner->GetRootComponent());
            Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);Mesh->SetCastShadow(false);Mesh->RegisterComponent();
        }
        Owner->AddInstanceComponent(WheelLaserContact);
        WheelLaserContact->SetupAttachment(Owner->GetRootComponent());
        WheelLaserContact->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        WheelLaserContact->SetCastShadow(false);
        if(UStaticMesh* Sphere=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Sphere.Sphere")))
            WheelLaserContact->SetStaticMesh(Sphere);
        WheelLaserContact->SetRelativeScale3D(FVector(.026));
        WheelLaserContact->RegisterComponent();
        UMaterialInterface* Outer=LoadObject<UMaterialInterface>(nullptr,
            TEXT("/Engine/VREditor/LaserPointer/M_LaserPointer-Outer.M_LaserPointer-Outer"));
        UMaterialInterface* Core=LoadObject<UMaterialInterface>(nullptr,
            TEXT("/Engine/VREditor/LaserPointer/M_LaserPointer-Core.M_LaserPointer-Core"));
        if(!Outer)Outer=LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
        if(!Core)Core=Outer;
        if(Outer)
        {
            WheelLaserRed=UMaterialInstanceDynamic::Create(Outer,this);
            WheelLaserRed->SetVectorParameterValue(TEXT("UserColor"),FLinearColor(1.f,.01f,.005f,.20f));
            WheelLaserRed->SetVectorParameterValue(TEXT("Tint"),FLinearColor(1.f,.01f,.005f));
            WheelLaserRed->SetScalarParameterValue(TEXT("Glow"),.5f);
            WheelLaserSheet->SetMaterial(0,WheelLaserRed);
            WheelLaserTrail=UMaterialInstanceDynamic::Create(Outer,this);
            WheelLaserTrail->SetVectorParameterValue(TEXT("UserColor"),FLinearColor(1.f,.01f,.005f,.045f));
            WheelLaserTrail->SetScalarParameterValue(TEXT("Glow"),.15f);
            WheelLaserSheet->SetMaterial(1,WheelLaserTrail);
        }
        if(Core)
        {
            WheelLaserWhite=UMaterialInstanceDynamic::Create(Core,this);
            WheelLaserWhite->SetVectorParameterValue(TEXT("UserColor"),FLinearColor(1.f,.92f,.82f,1.f));
            WheelLaserWhite->SetVectorParameterValue(TEXT("Tint"),FLinearColor(1.f,.92f,.82f));
            WheelLaserWhite->SetScalarParameterValue(TEXT("Glow"),2.f);
            WheelLaserContour->SetMaterial(0,WheelLaserWhite);
            WheelLaserContact->SetMaterial(0,WheelLaserWhite);
        }
    }
    const FTransform Root=WheelLaserSheet->GetComponentTransform();
    auto Local=[&](const FVector& P){return Root.InverseTransformPosition(P);};
    const FVector Across=Rotation.RotateVector(FVector(1,0,0));
    const FVector Up=Rotation.RotateVector(FVector(0,0,1));
    const FVector Out=Rotation.RotateVector(FVector(0,-1,0));
    // This 33 cm sweep is a coverage illustration. The five central 8 cm
    // proxy rays, not these render vertices, decide the inspection result.
    const double X=-30.+60.*Progress;
    const double HalfHeight=FMath::Sqrt(33.*33.-X*X);
    const FVector LineCenter=Center+Across*X+Out*8.;
    TArray<FVector> SheetVertices,ContourVertices;
    TArray<int32> SheetTriangles,ContourTriangles;
    SheetVertices.Add(Local(Origin));
    for(int32 I=0;I<41;++I)
    {
        const double T=-1.+2.*I/40.;
        const FVector Point=LineCenter+Up*(HalfHeight*T);
        SheetVertices.Add(Local(Point));
        ContourVertices.Add(Local(Point-Across*.45));
        ContourVertices.Add(Local(Point+Across*.45));
        if(I==0)continue;
        SheetTriangles.Append({0,I,I+1,0,I+1,I});
        const int32 A=(I-1)*2,B=I*2;
        ContourTriangles.Append({A,A+1,B,B,A+1,B+1,B,A+1,A,B+1,A+1,B});
    }
    const TArray<FVector> Normals;
    const TArray<FVector2D> UVs;
    const TArray<FLinearColor> Colors;
    const TArray<FProcMeshTangent> Tangents;
    WheelLaserSheet->ClearAllMeshSections();WheelLaserContour->ClearAllMeshSections();
    WheelLaserSheet->CreateMeshSection_LinearColor(0,SheetVertices,SheetTriangles,Normals,UVs,Colors,Tangents,false);
    TArray<FVector> Trail=SheetVertices;
    for(int32 I=1;I<Trail.Num();++I)Trail[I]-=Root.InverseTransformVectorNoScale(Across*3.);
    WheelLaserSheet->CreateMeshSection_LinearColor(1,Trail,SheetTriangles,Normals,UVs,Colors,Tangents,false);
    WheelLaserContour->CreateMeshSection_LinearColor(0,ContourVertices,ContourTriangles,Normals,UVs,Colors,Tangents,false);
    WheelLaserContact->SetWorldLocation(LineCenter);
    WheelLaserContact->SetVisibility(true);
}

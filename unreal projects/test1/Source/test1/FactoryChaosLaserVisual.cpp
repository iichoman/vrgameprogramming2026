#include "FactoryChaosSimulation.h"
#include "FactoryPhysicsBody.h"
#include "ProceduralMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"

void UFactoryChaosSimulation::ReleaseObservationVisuals()
{
    ClearWheelLaserVisual();ClearDoorLaserScan();
    for(UActorComponent* C:TArray<UActorComponent*>{WheelLaserSheet.Get(),WheelLaserContour.Get(),WheelLaserContact.Get(),DoorLaserSurface.Get()})
        if(IsValid(C))C->DestroyComponent();
    WheelLaserSheet=nullptr;WheelLaserContour=nullptr;WheelLaserContact=nullptr;DoorLaserSurface=nullptr;
    WheelLaserRed=nullptr;WheelLaserWhite=nullptr;WheelLaserTrail=nullptr;DoorLaserGlow=nullptr;DoorLaserCore=nullptr;
}

void UFactoryChaosSimulation::ClearWheelLaserVisual()
{
    if(WheelLaserSheet)WheelLaserSheet->ClearAllMeshSections();
    if(WheelLaserContour)WheelLaserContour->ClearAllMeshSections();
    if(WheelLaserContact)WheelLaserContact->SetVisibility(false);
}

void UFactoryChaosSimulation::UpdateWheelLaserVisual()
{
    // Each product renders only its own evidence. UI lookup may delegate, rendering must not.
    if(ObservationProduct(false)!=this){ClearWheelLaserVisual();return;}
    FVector Origin,Center;FQuat Rotation;float Progress=0;
    const bool Sweeping=ActiveWheelLaserVisual(Origin,Center,Rotation,Progress);
    const FFactoryChaosLaserReading* Evidence=nullptr;
    for(const auto& J:Jobs)if(J.Task.Id==TEXT("wheel_fl"))
    {
        if(Sweeping)Evidence=&J.Laser[J.ActiveLaserStep];
        else for(int32 Step=2;Step>=0;--Step)
            if(J.Laser[Step].SampleTime>=0&&Clock-J.Laser[Step].SampleTime<=2.)
            {Evidence=&J.Laser[Step];break;}
    }
    if(!Sweeping&&!Evidence)
    {WheelLaserVisualSeconds=0;ClearWheelLaserVisual();return;}
    if(!Sweeping){Origin=Evidence->Origin;Center=Evidence->MeasuredCenter;
        Rotation=Vehicle.IsValid()?Vehicle->VisualPose().GetRotation():FQuat::Identity;Progress=1;}
    WheelLaserVisualSeconds+=GetWorld()?GetWorld()->GetDeltaSeconds():.05;
    if(WheelLaserSheet&&WheelLaserVisualSeconds<.05)return;
    WheelLaserVisualSeconds=0;
    AActor* Owner=GetOwner();
    if(!IsValid(Owner)||!Owner->GetRootComponent())return;
    if(!WheelLaserSheet)
    {
        WheelLaserSheet=NewObject<UProceduralMeshComponent>(Owner,NAME_None,RF_Transient);
        WheelLaserContour=NewObject<UProceduralMeshComponent>(Owner,NAME_None,RF_Transient);
        WheelLaserContact=NewObject<UStaticMeshComponent>(Owner,NAME_None,RF_Transient);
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
            WheelLaserContour->SetMaterial(1,WheelLaserWhite);
            WheelLaserSheet->SetMaterial(2,WheelLaserRed);
            WheelLaserContact->SetMaterial(0,WheelLaserWhite);
        }
    }
    const FTransform Root=WheelLaserSheet->GetComponentTransform();
    auto Local=[&](const FVector& P){return Root.InverseTransformPosition(P);};
    const FVector Across=Rotation.RotateVector(FVector(1,0,0));
    const FVector Up=Rotation.RotateVector(FVector(0,0,1));
    const FVector Out=Rotation.RotateVector(FVector(0,-1,0));
    // This is a coverage illustration linked to an accepted wrist observation or
    // retained-mount measurement. Render vertices never decide production acceptance.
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
    // The broad sweep is illustrative; only recorded rays/points are evidence.
    // Do not place a fake measurement dot at the illustration's moving center.
    WheelLaserContact->SetVisibility(false);
    if(!Sweeping){WheelLaserSheet->ClearAllMeshSections();WheelLaserContour->ClearAllMeshSections();}
    TArray<FVector> Rays,Points;TArray<int32> RayTriangles,PointTriangles;
    auto Ribbon=[&](TArray<FVector>& Vertices,TArray<int32>& Triangles,
        const FVector& A,const FVector& B,const FVector& Side)
    {
        const int32 Base=Vertices.Num();
        Vertices.Append({Local(A-Side),Local(A+Side),Local(B-Side),Local(B+Side)});
        Triangles.Append({Base,Base+1,Base+2,Base+2,Base+1,Base+3,
            Base+2,Base+1,Base,Base+3,Base+1,Base+2});
    };
    if(Evidence)
    {
        for(int32 I=0;I<Evidence->RayEnds.Num();++I)
        {
            const FVector A=Evidence->RayOrigins[I],B=Evidence->RayEnds[I];
            // A miss is not drawn as a surface hit. Limit the visible ray to 80 cm.
            const bool Hit=Evidence->RayHits[I];
            const FVector End=Hit?B:A+(B-A).GetSafeNormal()*80.;
            Ribbon(Rays,RayTriangles,A,End,Up*.035);
            if(Hit)
            {
                Ribbon(Points,PointTriangles,B-Across*.55,B+Across*.55,Up*.09);
                Ribbon(Points,PointTriangles,B-Up*.55,B+Up*.55,Across*.09);
            }
        }
    }
    if(!Rays.IsEmpty())WheelLaserSheet->CreateMeshSection_LinearColor(2,Rays,RayTriangles,Normals,UVs,Colors,Tangents,false);
    if(!Points.IsEmpty())WheelLaserContour->CreateMeshSection_LinearColor(1,Points,PointTriangles,Normals,UVs,Colors,Tangents,false);
}

#pragma once

#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "FactoryCollisionShape.h"
#include "DoorGripperGeometry.h"
#include "StaticMeshResources.h"

// Fit the existing square suction head to the painted skin in the controlled
// part's own coordinates. Front door control roots and rear module pivots differ.
namespace FactoryDoorPort
{
struct FTriangle
{
    FVector A, B, C;
};

// Triangles are projected into (panel horizontal, vertical, outward depth).
// Keep the outermost hit so an inner skin cannot supply a false contact port.
inline bool OuterDepth(const TArray<FTriangle>& Triangles, FVector Point, double& Depth)
{
    bool Hit=false;
    Depth=-TNumericLimits<double>::Max();
    for(const FTriangle& T:Triangles)
    {
        const FVector U=T.B-T.A, V=T.C-T.A, W=Point-T.A;
        const double Det=U.X*V.Y-U.Y*V.X;
        if(FMath::Abs(Det)<1.e-8)continue;
        const double S=(W.X*V.Y-W.Y*V.X)/Det;
        const double R=(U.X*W.Y-U.Y*W.X)/Det;
        if(S<0 || R<0 || S+R>1)continue;
        Depth=FMath::Max(Depth,T.A.Z+S*U.Z+R*V.Z); Hit=true;
    }
    return Hit;
}

inline bool Build(USceneComponent* Root,const FTransform& MountWorld,const FTransform& VehicleWorld,
    const FQuat& NominalToolWorld,bool bRight,FTransform& OutTCPInPart)
{
    if(!Root||!MountWorld.IsValid()||!VehicleWorld.IsValid()||NominalToolWorld.ContainsNaN())return false;
    const FQuat VehicleInPart=MountWorld.GetRotation().Inverse()*VehicleWorld.GetRotation();
    const FVector Outward=VehicleInPart.RotateVector(bRight?FVector::RightVector:-FVector::RightVector);
    const FVector Up=VehicleInPart.RotateVector(FVector::UpVector);
    const FVector Across=FVector::CrossProduct(Up,Outward);
    auto Project=[&](const FVector& P){return FVector(FVector::DotProduct(P,Across),FVector::DotProduct(P,Up),FVector::DotProduct(P,Outward));};
    auto Unproject=[&](const FVector& P){return P.X*Across+P.Y*Up+P.Z*Outward;};

    TArray<USceneComponent*> Children;Root->GetChildrenComponents(true,Children);Children.Add(Root);
    TArray<FTriangle> Triangles;
    FBox Bounds(ForceInit);
    for(auto* Child:Children)
    {
        auto* Mesh=Cast<UStaticMeshComponent>(Child);
        if(!Mesh||!Mesh->IsVisible()||Mesh->bHiddenInGame||!Mesh->GetStaticMesh())continue;
        const FString Name=Mesh->GetStaticMesh()->GetName();
        if(!Name.Contains(TEXT("_Paint_"))&&!Name.Contains(TEXT("doorouter")))continue;
        auto AvailableLOD=UFactoryCollisionShape::ReadableLOD0(Mesh->GetStaticMesh());
        if(!AvailableLOD)return false;
        const auto& LOD=*AvailableLOD.GetReference();
        const auto Indices=LOD.IndexBuffer.GetArrayView();
        const auto& Buffer=LOD.VertexBuffers.PositionVertexBuffer;
        if(Indices.Num()==0||Buffer.GetNumVertices()==0)return false;
        const FMatrix ToRoot=Mesh->GetComponentTransform().ToMatrixWithScale()*Root->GetComponentTransform().ToInverseMatrixWithScale();
        TArray<FVector> Points; Points.Reserve(Buffer.GetNumVertices());
        for(uint32 I=0;I<Buffer.GetNumVertices();++I)
        {
            const FVector P=Project(ToRoot.TransformPosition(FVector(Buffer.VertexPosition(I))));
            Points.Add(P);Bounds+=P;
        }
        for(int32 I=0;I+2<Indices.Num();I+=3)Triangles.Add({Points[Indices[I]],Points[Indices[I+1]],Points[Indices[I+2]]});
    }
    if(!Bounds.IsValid||Triangles.IsEmpty())return false;
    const FVector NominalX=MountWorld.InverseTransformVectorNoScale(NominalToolWorld.RotateVector(FVector::ForwardVector));
    const FVector NominalAxisX=FVector::VectorPlaneProject(NominalX,Outward).GetSafeNormal();
    if(NominalAxisX.IsNearlyZero())return false;
    constexpr double PadPitchCm=DoorGripperGeometry::PadOffsetCm;
    constexpr double TipToTcpCm=4; // 8 cm cylinders centered at TCP Z=0
    constexpr double MaxTipGapCm=1; // assumed compliance range, not measured seal integrity
    double BestScore=TNumericLimits<double>::Max();
    for(double TwistDegrees:{0.,-45.,45.})
    {
      const FVector AxisX=NominalAxisX.RotateAngleAxis(TwistDegrees,Outward);
      const FVector AxisY=FVector::CrossProduct(Outward,AxisX);
      for(double DX:{0.,-10.,10.})for(double DZ:{-12.,-22.,-2.})
      {
        const FVector Mid=Bounds.GetCenter()+FVector(DX,DZ,0);
        FVector Hits[4];bool Covered=true;
        for(int I=0;I<4;++I)
        {
            Hits[I]=Mid+Project(((I&1)?1.:-1.)*AxisX*PadPitchCm+((I&2)?1.:-1.)*AxisY*PadPitchCm);
            if(!OuterDepth(Triangles,Hits[I],Hits[I].Z)){Covered=false;break;}
        }
        if(!Covered)continue;
        const FVector AlongX=Unproject((Hits[1]-Hits[0])+(Hits[3]-Hits[2]));
        const FVector AlongY=Unproject((Hits[2]-Hits[0])+(Hits[3]-Hits[1]));
        const FVector Normal=FVector::CrossProduct(AlongX,AlongY).GetSafeNormal();
        if(FVector::DotProduct(Normal,Outward)<.9)continue;
        const FQuat Attitude=FRotationMatrix::MakeFromZX(Normal,AxisX).ToQuat();
        // Re-sample the actual fitted pad positions. The numerical assembly
        // origin is placed on the outside of the most protruding pad contact.
        double MaxProjection=-TNumericLimits<double>::Max(),MinProjection=-MaxProjection;
        FVector Center=Unproject(FVector(Mid.X,Mid.Y,(Hits[0].Z+Hits[1].Z+Hits[2].Z+Hits[3].Z)*.25));
        for(int I=0;I<4;++I)
        {
            const FVector Pad=Center+Attitude.RotateVector(FVector((I&1)?PadPitchCm:-PadPitchCm,(I&2)?PadPitchCm:-PadPitchCm,0));
            FVector Point=Project(Pad);
            if(!OuterDepth(Triangles,Point,Point.Z)){Covered=false;break;}
            const double Excess=FVector::DotProduct(Unproject(Point)-Pad,Normal);
            MinProjection=FMath::Min(MinProjection,Excess);MaxProjection=FMath::Max(MaxProjection,Excess);
        }
        if(!Covered||MaxProjection-MinProjection>MaxTipGapCm)continue;
        const double Score=MaxProjection-MinProjection+.002*(FMath::Abs(DX)+FMath::Abs(DZ+12));
        if(Score>=BestScore)continue;
        BestScore=Score;OutTCPInPart=FTransform(Attitude,Center+Normal*(TipToTcpCm+MaxProjection));
      }
      // Preserve the existing wrist branch whenever that twist admits a head
      // pose. Opposite diagonal orientations can land on a stiffer panel area.
      if(BestScore<TNumericLimits<double>::Max())return true;
    }
    return false;
}
}

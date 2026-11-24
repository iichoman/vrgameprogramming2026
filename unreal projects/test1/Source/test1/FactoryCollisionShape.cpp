#include "FactoryCollisionShape.h"
#include "PhysicsEngine/BodySetup.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "StaticMeshResources.h"

void UFactoryCollisionShape::UseWheelCylinder(FVector E,double OutwardSign)
{
    ConvexHulls.Reset();
    // Hollow tire/rim envelope: the brake rotor occupies the inner cavity.
    // Inner radius 55% and outboard web offset 70% are documented assumptions.
    for(int I=0;I<48;++I)
    {
        auto& Wedge=ConvexHulls.AddDefaulted_GetRef();
        for(int End:{0,1})for(double Radius:{.55,1.})for(double Side:{-1.,1.})
        {const double A=2*PI*(I+End)/48.;Wedge.Add(FVector(E.X*Radius*FMath::Cos(A),Side*E.Y,E.Z*Radius*FMath::Sin(A)));}
    }
    auto& Web=ConvexHulls.AddDefaulted_GetRef();
    for(int I=0;I<24;++I)for(double Side:{-1.,1.})
    {const double A=2*PI*I/24.;Web.Add(FVector(E.X*.55*FMath::Cos(A),OutwardSign*E.Y*.7+Side*.5,E.Z*.55*FMath::Sin(A)));}
    bHullDirty=true;UpdateBodySetup();RecreatePhysicsState();
}
void UFactoryCollisionShape::UpdateBodySetup()
{
    if(ConvexHulls.IsEmpty()){Super::UpdateBodySetup();return;}
    if(!bHullDirty&&ShapeBodySetup)return;
    ShapeBodySetup=NewObject<UBodySetup>(this,NAME_None,RF_Transient);
    bUseArchetypeBodySetup=false;
    ShapeBodySetup->CollisionTraceFlag=CTF_UseSimpleAsComplex;
    for(const auto& Vertices:ConvexHulls)
    {FKConvexElem Hull;Hull.VertexData=Vertices;Hull.UpdateElemBox();ShapeBodySetup->AggGeom.ConvexElems.Add(MoveTemp(Hull));}
    ShapeBodySetup->CreatePhysicsMeshes();bHullDirty=false;
}

bool UFactoryCollisionShape::UseComponentHulls(USceneComponent* Visual,const FBox& LocalBounds)
{
    if(!Visual||!LocalBounds.IsValid)return false;
    // For an end effector made from separate convex pads/plate/flange, retain
    // each visible component's volume. A union AABB fills the empty space
    // between fingers and spuriously traps a mounted part during withdrawal.
    TArray<TArray<FVector>> Hulls;
    TArray<USceneComponent*> Components;Visual->GetChildrenComponents(true,Components);Components.Add(Visual);
    for(auto* Component:Components)if(auto* Mesh=Cast<UStaticMeshComponent>(Component))
    {
        if(!Mesh->GetStaticMesh()||!Mesh->IsVisible()||Mesh->bHiddenInGame)continue;
        const auto* Render=Mesh->GetStaticMesh()->GetRenderData();if(!Render||Render->LODResources.IsEmpty())return false;
        const auto& Positions=Render->LODResources[0].VertexBuffers.PositionVertexBuffer;
        if(Positions.GetNumVertices()<4)return false;
        const FMatrix IntoVisual=Mesh->GetComponentTransform().ToMatrixWithScale()*Visual->GetComponentTransform().ToInverseMatrixWithScale();
        TMap<FIntVector,FVector> Unique;
        for(uint32 I=0;I<Positions.GetNumVertices();++I)
        {
            const FVector P=IntoVisual.TransformPosition(FVector(Positions.VertexPosition(I)))-LocalBounds.GetCenter();
            Unique.FindOrAdd(FIntVector(FMath::RoundToInt(P.X*100),FMath::RoundToInt(P.Y*100),FMath::RoundToInt(P.Z*100)))=P;
        }
        if(Unique.Num()>=4)Unique.GenerateValueArray(Hulls.AddDefaulted_GetRef());
    }
    if(Hulls.IsEmpty())return false;
    ConvexHulls=MoveTemp(Hulls);bHullDirty=true;UpdateBodySetup();RecreatePhysicsState();return true;
}

bool UFactoryCollisionShape::UseSurfaceSections(USceneComponent* Visual,const FBox& LocalBounds,double Cell,bool SplitX,double HalfThickness)
{
    if(!Visual||!LocalBounds.IsValid||!FMath::IsFinite(Cell)||Cell<=0||!FMath::IsFinite(HalfThickness)||HalfThickness<=0)return false;
    // A wrapped bumper / running gear is concave. Clip triangles into spatial
    // cells before convex cooking; running gear also subdivides X to avoid
    // spanning empty wheel-arch space. The two-sided numerical skin is a
    // collision approximation, never material thickness or a shell stress model.
    TMap<FIntVector,TMap<FIntVector,FVector>> Sections;
    auto Clip=[](const TArray<FVector>& Polygon,int Axis,double Limit,bool KeepAbove)
    {
        TArray<FVector> Result;if(Polygon.IsEmpty())return Result;
        FVector Previous=Polygon.Last();double DP=(Previous[Axis]-Limit)*(KeepAbove?1:-1);
        for(FVector Point:Polygon)
        {
            const double D=(Point[Axis]-Limit)*(KeepAbove?1:-1);
            if((D>=0)!=(DP>=0))Result.Add(FMath::Lerp(Previous,Point,DP/(DP-D)));
            if(D>=0)Result.Add(Point);Previous=Point;DP=D;
        }
        return Result;
    };
    TArray<USceneComponent*> Components;Visual->GetChildrenComponents(true,Components);Components.Add(Visual);
    for(auto* Component:Components)if(auto* Mesh=Cast<UStaticMeshComponent>(Component))
    {
        if(!Mesh->GetStaticMesh()||!Mesh->IsVisible()||Mesh->bHiddenInGame)continue;
        const auto* Render=Mesh->GetStaticMesh()->GetRenderData();if(!Render||Render->LODResources.IsEmpty())return false;
        const auto& LOD=Render->LODResources[0];const auto& Positions=LOD.VertexBuffers.PositionVertexBuffer;
        const auto Indices=LOD.IndexBuffer.GetArrayView();if(!Positions.GetNumVertices()||Indices.Num()==0)return false;
        const FMatrix IntoVisual=Mesh->GetComponentTransform().ToMatrixWithScale()*Visual->GetComponentTransform().ToInverseMatrixWithScale();
        for(int T=0;T+2<Indices.Num();T+=3)
        {
            TArray<FVector> Triangle;FBox TriangleBounds(ForceInit);
            for(int K=0;K<3;++K){FVector V=IntoVisual.TransformPosition(FVector(Positions.VertexPosition(Indices[T+K])));Triangle.Add(V);TriangleBounds+=V;}
            const FVector Normal=FVector::CrossProduct(Triangle[1]-Triangle[0],Triangle[2]-Triangle[0]).GetSafeNormal();if(Normal.IsNearlyZero())continue;
            const int Y0=FMath::FloorToInt((TriangleBounds.Min.Y-LocalBounds.Min.Y)/Cell),Y1=FMath::FloorToInt((TriangleBounds.Max.Y-LocalBounds.Min.Y)/Cell);
            const int Z0=FMath::FloorToInt((TriangleBounds.Min.Z-LocalBounds.Min.Z)/Cell),Z1=FMath::FloorToInt((TriangleBounds.Max.Z-LocalBounds.Min.Z)/Cell);
            const int X0=SplitX?FMath::FloorToInt((TriangleBounds.Min.X-LocalBounds.Min.X)/Cell):0;
            const int X1=SplitX?FMath::FloorToInt((TriangleBounds.Max.X-LocalBounds.Min.X)/Cell):0;
            for(int X=X0;X<=X1;++X)for(int Y=Y0;Y<=Y1;++Y)for(int Z=Z0;Z<=Z1;++Z)
            {
                auto Polygon=Triangle;
                if(SplitX){Polygon=Clip(Polygon,0,LocalBounds.Min.X+X*Cell,true);Polygon=Clip(Polygon,0,LocalBounds.Min.X+(X+1)*Cell,false);}
                Polygon=Clip(Polygon,1,LocalBounds.Min.Y+Y*Cell,true);Polygon=Clip(Polygon,1,LocalBounds.Min.Y+(Y+1)*Cell,false);
                Polygon=Clip(Polygon,2,LocalBounds.Min.Z+Z*Cell,true);Polygon=Clip(Polygon,2,LocalBounds.Min.Z+(Z+1)*Cell,false);
                if(Polygon.Num()<3)continue;
                auto& Points=Sections.FindOrAdd(FIntVector(X,Y,Z));
                for(FVector P:Polygon)for(double Sign:{-1.,1.})
                {const FVector V=P-LocalBounds.GetCenter()+Normal*(Sign*HalfThickness);Points.FindOrAdd(FIntVector(FMath::RoundToInt(V.X*1000),FMath::RoundToInt(V.Y*1000),FMath::RoundToInt(V.Z*1000)))=V;}
            }
        }
    }
    ConvexHulls.Reset();
    for(auto& Section:Sections)if(Section.Value.Num()>=4){auto& Hull=ConvexHulls.AddDefaulted_GetRef();Section.Value.GenerateValueArray(Hull);}
    if(ConvexHulls.IsEmpty())return false;
    UE_LOG(LogTemp,Display,TEXT("CHAOS_SURFACE_PROXY %s hulls=%d"),*Visual->GetOwner()->GetName(),ConvexHulls.Num());
    bHullDirty=true;UpdateBodySetup();RecreatePhysicsState();return true;
}

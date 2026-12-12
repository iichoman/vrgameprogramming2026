#include "RobotMotionPlanner.h"
#include <algorithm>
#include "Async/ParallelFor.h"
#include "Components/BoxComponent.h"
#include "FactoryPhysicsBody.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"
#include "FactoryWristCamera.h"
#include "FactoryCollisionShape.h"
#include "FactorySeatClearance.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "StaticMeshResources.h"
#include "EngineUtils.h"
#include "Engine/World.h"
#include "Engine/OverlapResult.h"
#include "HAL/PlatformTime.h"
#include "Misc/ScopeExit.h"
#include "Misc/App.h"
#include "Async/Async.h"
#include "CoreGlobals.h"

bool FRobotMotionPlanner::ClosestEquivalent(const FRobotJointDefinition& J,double Near,double& Angle)
{
    if(!FMath::IsFinite(Angle)||!FMath::IsFinite(Near)||!FMath::IsFinite(J.MinRadians)||!FMath::IsFinite(J.MaxRadians)||J.MinRadians>J.MaxRadians)return false;
    constexpr double Turn=2*UE_DOUBLE_PI;
    const double Low=FMath::CeilToDouble((J.MinRadians-Angle)/Turn);
    const double High=FMath::FloorToDouble((J.MaxRadians-Angle)/Turn);
    if(Low>High)return false;
    Angle+=Turn*FMath::Clamp(FMath::RoundToDouble((Near-Angle)/Turn),Low,High);
    return true;
}

double FRobotMotionPlanner::Duration(const TArray<FRobotJointDefinition>& J,const TArray<double>& A,const TArray<double>& B)
{
    double T=.25;
    for(int32 I=0;I<J.Num();++I)
    {
        const double D=FMath::Abs(B[I]-A[I]);
        T=FMath::Max(T,1.875*D/J[I].MaxVelocityRadians);
        T=FMath::Max(T,FMath::Sqrt(6*D/J[I].MaxAccelerationRadians));
    }
    return T;
}
bool FRobotMotionPlanner::Edge(const TArray<double>& A,const TArray<double>& B,const FStateCheck& Clear)
{
    if(A.Num()!=B.Num()||A.IsEmpty())return false;
    double Travel=0;for(int I=0;I<A.Num();++I)Travel+=FMath::Abs(A[I]-B[I]);
    // Limit sum of rotations, not just the fastest joint. At 400 cm reach this
    // is at most ~1.75 cm surface travel per sample. Runtime also checks PID steps.
    const int N=FMath::Max(1,FMath::CeilToInt(Travel/FMath::DegreesToRadians(.25)));
    TArray<double> Q=A;
    for(int K=0;K<=N;++K)
    {for(int I=0;I<A.Num();++I)Q[I]=FMath::Lerp(A[I],B[I],double(K)/N);if(!Clear(Q))return false;}
    return true;
}
bool FRobotMotionPlanner::Plan(const TArray<FRobotJointDefinition>& J,const TArray<double>& Start,
    const TArray<double>& Goal,const FStateCheck& Clear,TArray<TArray<double>>& Path,TFunction<double()> ActiveClock)
{
    if(!ActiveClock)ActiveClock=[](){return FPlatformTime::Seconds();};
    Path.Reset();const double Deadline=ActiveClock()+3.;
    const FStateCheck Check=[&](const auto& Q){return ActiveClock()<Deadline&&Clear(Q);};
    if(!Check(Start)||!Check(Goal))return false;
    if(Edge(Start,Goal,Check)){Path.Add(Goal);return true;}
    struct FNode{TArray<double> Q;int Parent=-1;};
    TArray<FNode> Trees[2];Trees[0].Add({Start,-1});Trees[1].Add({Goal,-1});FRandomStream Random(719);
    auto Distance=[](const TArray<double>& A,const TArray<double>& B){double D=0;for(int I=0;I<A.Num();++I)D+=FMath::Square(A[I]-B[I]);return D;};
    auto Extend=[&](TArray<FNode>& Tree,const TArray<double>& Target)
    {
        int Nearest=0;double Best=Distance(Tree[0].Q,Target);
        for(int I=1;I<Tree.Num();++I){const double D=Distance(Tree[I].Q,Target);if(D<Best){Best=D;Nearest=I;}}
        if(Best<1.e-12)return Nearest;
        auto Sample=Target;const auto& From=Tree[Nearest].Q;
        const double Scale=FMath::Min(1.,.15/FMath::Sqrt(Best));
        for(int I=0;I<J.Num();++I)Sample[I]=FMath::Lerp(From[I],Sample[I],Scale);
        return Edge(From,Sample,Check)?Tree.Add({Sample,Nearest}):INDEX_NONE;
    };
    for(int Attempt=0;Attempt<480;++Attempt)
    {
        if(ActiveClock()>=Deadline)break;
        const int Side=Attempt%2;auto Sample=Trees[1-Side][0].Q;
        const double Along=Random.FRand();
        if(Attempt%5)for(int I=0;I<J.Num();++I)
            Sample[I]=Attempt%3?FMath::Clamp(FMath::Lerp(Start[I],Goal[I],Along)+Random.FRandRange(-.35,.35),J[I].MinRadians,J[I].MaxRadians)
                :Random.FRandRange(J[I].MinRadians,J[I].MaxRadians);
        const int Added=Extend(Trees[Side],Sample);if(Added==INDEX_NONE)continue;
        int Joined=INDEX_NONE;
        for(int Step=0;Step<64;++Step)
        {
            Joined=Extend(Trees[1-Side],Trees[Side][Added].Q);if(Joined==INDEX_NONE)break;
            if(Distance(Trees[1-Side][Joined].Q,Trees[Side][Added].Q)<1.e-12)break;
            Joined=INDEX_NONE;
        }
        if(Joined==INDEX_NONE)continue;
        const int Ends[]={Side==0?Added:Joined,Side==0?Joined:Added};
        TArray<TArray<double>> Reverse;
        for(int I=Ends[0];I>0;I=Trees[0][I].Parent)Reverse.Add(Trees[0][I].Q);
        for(int I=Reverse.Num()-1;I>=0;--I)Path.Add(Reverse[I]);
        for(int I=Trees[1][Ends[1]].Parent;I>=0;I=Trees[1][I].Parent)Path.Add(Trees[1][I].Q);
        if(Path.IsEmpty()||Distance(Path.Last(),Goal)>1.e-12)Path.Add(Goal);
        // Deterministic shortcut: keep only collision-checked segments.
        auto Last=Start;
        for(int I=0;I<Path.Num();++I)
        {for(int K=Path.Num()-1;K>I;--K)if(Edge(Last,Path[K],Check)){Path.RemoveAt(I,K-I);break;}Last=Path[I];}
        return true;
    }
    return false;
}

namespace
{
struct FTriangle{FVector A,B,C;FBox Bounds;};
struct FNode{FBox Bounds=FBox(ForceInit);int Start=0,Count=0,Left=-1,Right=-1;};
struct FMeshTree
{
    TArray<FTriangle> Triangles;TArray<FNode> Nodes;
    bool bClosed=false,bUnitCube=false;
    TFuture<void> Work;
    int Build(int Start,int Count)
    {
        const int Index=Nodes.AddDefaulted();FNode N;N.Start=Start;N.Count=Count;
        for(int I=Start;I<Start+Count;++I)N.Bounds+=Triangles[I].Bounds;
        if(Count>6)
        {
            const FVector Size=N.Bounds.GetSize();const int Axis=Size.X>Size.Y?(Size.X>Size.Z?0:2):(Size.Y>Size.Z?1:2);
            // Only the median is needed. Sorting every level was O(n log² n).
            FTriangle* First=Triangles.GetData()+Start;
            std::nth_element(First,First+Count/2,First+Count,[Axis](const FTriangle& A,const FTriangle& B)
            {return A.Bounds.Min[Axis]+A.Bounds.Max[Axis]<B.Bounds.Min[Axis]+B.Bounds.Max[Axis];});
            N.Left=Build(Start,Count/2);N.Right=Build(Start+Count/2,Count-Count/2);
        }
        Nodes[Index]=N;return Index;
    }
};
using FRobotGeometryTree = TSharedPtr<FMeshTree,ESPMode::ThreadSafe>;
TMap<TWeakObjectPtr<UStaticMesh>,FRobotGeometryTree>& GeometryCache()
{static TMap<TWeakObjectPtr<UStaticMesh>,FRobotGeometryTree> Cache;return Cache;}
bool Ready(const FRobotGeometryTree& Tree){return Tree&&Tree->Work.IsValid()&&Tree->Work.IsReady();}
FRobotGeometryTree Geometry(UStaticMesh* Mesh)
{
    auto& Cache=GeometryCache();if(auto* Found=Cache.Find(Mesh))return *Found;
    auto Tree=MakeShared<FMeshTree,ESPMode::ThreadSafe>();
    // Copy render buffers on the game thread. Workers own plain arrays only;
    // no component/asset/world access can outlive PIE or race garbage collection.
    TArray<FVector3f> Positions;TArray<uint32> Indices;
    const auto LOD=UFactoryCollisionShape::ReadableLOD0(Mesh);
    if(LOD)
    {
        const auto& V=LOD->VertexBuffers.PositionVertexBuffer;
        const auto View=LOD->IndexBuffer.GetArrayView();
        if(View.Num()>0)
        {
            Positions.Reserve(V.GetNumVertices());for(uint32 I=0;I<V.GetNumVertices();++I)Positions.Add(V.VertexPosition(I));
            Indices.Reserve(View.Num());for(int I=0;I<View.Num();++I)Indices.Add(View[I]);
        }
    }
    const FString Name=Mesh->GetName();
    Tree->bUnitCube=Mesh->GetPathName()==TEXT("/Engine/BasicShapes/Cube.Cube");
    Tree->Work=Async(EAsyncExecution::ThreadPool,[Tree,Positions=MoveTemp(Positions),Indices=MoveTemp(Indices),Name]()
    {
        const double Started=FPlatformTime::Seconds();
        Tree->Triangles.Reserve(Indices.Num()/3);
        for(int I=0;I+2<Indices.Num();I+=3)
        {
            FTriangle T;T.A=FVector(Positions[Indices[I]]);T.B=FVector(Positions[Indices[I+1]]);T.C=FVector(Positions[Indices[I+2]]);
            T.Bounds=FBox(ForceInit);T.Bounds+=T.A;T.Bounds+=T.B;T.Bounds+=T.C;Tree->Triangles.Add(T);
        }
        if(!Tree->Triangles.IsEmpty())
        {
            TMap<FVector,int32> Vertices;TMap<uint64,int32> Edges;
            Vertices.Reserve(Positions.Num());
            Edges.Reserve(Indices.Num()/2);
            auto Vertex=[&](FVector P){if(const auto* I=Vertices.Find(P))return *I;const int I=Vertices.Num();Vertices.Add(P,I);return I;};
            for(const auto& T:Tree->Triangles)
            {
                const int V[]={Vertex(T.A),Vertex(T.B),Vertex(T.C)};
                for(int I=0;I<3;++I){const uint32 A=FMath::Min(V[I],V[(I+1)%3]),B=FMath::Max(V[I],V[(I+1)%3]);++Edges.FindOrAdd((uint64(A)<<32)|B);}
            }
            Tree->bClosed=Tree->Triangles.Num()>=4;
            for(const auto& Edge:Edges)if(Edge.Value!=2){Tree->bClosed=false;break;}
            Tree->Nodes.Reserve(Tree->Triangles.Num()/2+1);
            Tree->Build(0,Tree->Triangles.Num());
        }
        UE_LOG(LogTemp,Display,TEXT("MOTION_GEOMETRY_ASYNC %s triangles=%d worker_ms=%.2f"),*Name,Tree->Triangles.Num(),1000*(FPlatformTime::Seconds()-Started));
    });
    Cache.Add(Mesh,Tree);return Tree;
}
bool TriangleBox(const FVector& A,const FVector& B,const FVector& C,const FVector& E)
{
    auto Separates=[&](const FVector& Axis){const double R=FVector::DotProduct(Axis.GetAbs(),E);
        const double X=FVector::DotProduct(A,Axis),Y=FVector::DotProduct(B,Axis),Z=FVector::DotProduct(C,Axis);
        return FMath::Min3(X,Y,Z)>R||FMath::Max3(X,Y,Z)<-R;};
    for(int I=0;I<3;++I){FVector Axis=FVector::ZeroVector;Axis[I]=1;if(Separates(Axis))return false;}
    if(Separates(FVector::CrossProduct(B-A,C-A)))return false;
    for(const FVector Edge:{B-A,C-B,A-C})for(int I=0;I<3;++I)
    {FVector Axis=FVector::ZeroVector;Axis[I]=1;if(Separates(FVector::CrossProduct(Edge,Axis)))return false;}
    return true;
}
bool HitsTree(const FMeshTree& Tree,int Index,const FBox& Query,const FMatrix& ToBox,const FVector& Extent)
{
    const auto& N=Tree.Nodes[Index];if(!N.Bounds.Intersect(Query))return false;
    if(N.Left>=0)return HitsTree(Tree,N.Left,Query,ToBox,Extent)||HitsTree(Tree,N.Right,Query,ToBox,Extent);
    for(int I=N.Start;I<N.Start+N.Count;++I)
    {const auto& T=Tree.Triangles[I];if(T.Bounds.Intersect(Query)&&TriangleBox(FVector(ToBox.TransformPosition(T.A)),FVector(ToBox.TransformPosition(T.B)),FVector(ToBox.TransformPosition(T.C)),Extent))return true;}
    return false;
}
void RayHits(const FMeshTree& Tree,int Index,const FVector& P,const FVector& D,TArray<double>& Hits)
{
    const auto& N=Tree.Nodes[Index];double Near=0,Far=1.e9;
    for(int I=0;I<3;++I)
    {double A=(N.Bounds.Min[I]-P[I])/D[I],B=(N.Bounds.Max[I]-P[I])/D[I];if(A>B)Swap(A,B);Near=FMath::Max(Near,A);Far=FMath::Min(Far,B);if(Near>Far)return;}
    if(N.Left>=0){RayHits(Tree,N.Left,P,D,Hits);RayHits(Tree,N.Right,P,D,Hits);return;}
    for(int I=N.Start;I<N.Start+N.Count;++I)
    {
        const auto& T=Tree.Triangles[I];const FVector E=T.B-T.A,F=T.C-T.A,H=FVector::CrossProduct(D,F);
        const double Det=FVector::DotProduct(E,H);if(FMath::Abs(Det)<1.e-10)continue;
        const FVector S=P-T.A;const double U=FVector::DotProduct(S,H)/Det;if(U<0||U>1)continue;
        const FVector R=FVector::CrossProduct(S,E);const double V=FVector::DotProduct(D,R)/Det;if(V<0||U+V>1)continue;
        const double Distance=FVector::DotProduct(F,R)/Det;if(Distance>1.e-5)Hits.Add(Distance);
    }
}
bool Inside(const FMeshTree& Tree,const FVector& P)
{
    if(!Tree.bClosed||!Tree.Nodes[0].Bounds.IsInside(P))return false;
    TArray<double> Hits;RayHits(Tree,0,P,FVector(1,.137,.071),Hits);Hits.Sort();
    int Count=0;double Last=-1;
    for(double D:Hits)if(D-Last>1.e-4){++Count;Last=D;}
    return Count%2==1;
}

// Test a single face of the permitted contact skin in obstacle-local coordinates.
// A subtree entirely on one side needs no vertex transforms. Straddling leaves
// use the actual vertices, as in the full transformed mesh-bounds test.
bool HasVertexBeyondFace(const FMeshTree& Tree,int Index,const FMatrix& IntoBox,int Axis,double Sign,double Threshold)
{
    const auto& Node=Tree.Nodes[Index];
    const FBox Box=Node.Bounds.TransformBy(IntoBox);
    const double Near=Sign>0?Box.Min[Axis]:-Box.Max[Axis];
    const double Far=Sign>0?Box.Max[Axis]:-Box.Min[Axis];
    constexpr double RoundoffCm=1.e-7;
    if(Near>Threshold+RoundoffCm)return true;
    if(Far<Threshold-RoundoffCm)return false;
    if(Node.Left>=0)
        return HasVertexBeyondFace(Tree,Node.Left,IntoBox,Axis,Sign,Threshold)
            || HasVertexBeyondFace(Tree,Node.Right,IntoBox,Axis,Sign,Threshold);
    for(int I=Node.Start;I<Node.Start+Node.Count;++I)
    {
        const auto& T=Tree.Triangles[I];
        for(const FVector& P:{T.A,T.B,T.C})
            if(Sign*IntoBox.TransformPosition(P)[Axis]>=Threshold)return true;
    }
    return false;
}

bool MeshBoundsOverlapBoxInterior(const FMeshTree& Tree,const FMatrix& IntoBox,const FBox& Interior)
{
    for(int Axis=0;Axis<3;++Axis)
        if(!HasVertexBeyondFace(Tree,0,IntoBox,Axis,1.,Interior.Min[Axis])
            || !HasVertexBeyondFace(Tree,0,IntoBox,Axis,-1.,-Interior.Max[Axis]))return false;
    return true;
}
bool TrianglesIntersect(const FTriangle& A,const FVector& B0,const FVector& B1,const FVector& B2)
{
    const FVector EA[]={A.B-A.A,A.C-A.B,A.A-A.C},EB[]={B1-B0,B2-B1,B0-B2};
    const FVector NA=FVector::CrossProduct(EA[0],EA[1]),NB=FVector::CrossProduct(EB[0],EB[1]);
    if(NA.IsNearlyZero(1.e-10)||NB.IsNearlyZero(1.e-10))return false;
    auto Separate=[&](const FVector& Axis)
    {
        const double A0=FVector::DotProduct(A.A,Axis),A1=FVector::DotProduct(A.B,Axis),A2=FVector::DotProduct(A.C,Axis);
        const double X=FVector::DotProduct(B0,Axis),Y=FVector::DotProduct(B1,Axis),Z=FVector::DotProduct(B2,Axis);
        return FMath::Min3(A0,A1,A2)>FMath::Max3(X,Y,Z)+1.e-8||FMath::Min3(X,Y,Z)>FMath::Max3(A0,A1,A2)+1.e-8;
    };
    if(Separate(NA)||Separate(NB))return false;
    for(const auto& E:EA)for(const auto& F:EB)if(Separate(FVector::CrossProduct(E,F)))return false;
    for(const auto& E:EA)if(Separate(FVector::CrossProduct(NA,E)))return false;
    for(const auto& E:EB)if(Separate(FVector::CrossProduct(NB,E)))return false;
    return true;
}
bool IntersectNodes(const FMeshTree& A,int IA,const FMeshTree& B,int IB,const FMatrix& BtoA,const FBox& BoxB,
    const FMatrix& AtoB,const FBox& BoxA,FVector* ContactPoint)
{
    const auto& NA=A.Nodes[IA];const auto& NB=B.Nodes[IB];
    // Reject separated nodes in either local frame. Reuse the unchanged
    // subtree's projection for both children, including at triangle leaves.
    if(!NA.Bounds.Intersect(BoxB) || !NB.Bounds.Intersect(BoxA))return false;
    if(NA.Left>=0&&(NB.Left<0||NA.Count>NB.Count))
    {
        for(int Child:{NA.Left,NA.Right})
        {
            if(!A.Nodes[Child].Bounds.Intersect(BoxB))continue;
            const FBox Other=A.Nodes[Child].Bounds.TransformBy(AtoB).ExpandBy(1.e-6);
            if(IntersectNodes(A,Child,B,IB,BtoA,BoxB,AtoB,Other,ContactPoint))return true;
        }
        return false;
    }
    if(NB.Left>=0)
    {
        for(int Child:{NB.Left,NB.Right})
        {
            if(!B.Nodes[Child].Bounds.Intersect(BoxA))continue;
            const FBox Other=B.Nodes[Child].Bounds.TransformBy(BtoA);
            if(IntersectNodes(A,IA,B,Child,BtoA,Other,AtoB,BoxA,ContactPoint))return true;
        }
        return false;
    }
    for(int J=NB.Start;J<NB.Start+NB.Count;++J)
    {
        const auto& T=B.Triangles[J];if(!T.Bounds.Intersect(BoxA))continue;
        const FVector P(BtoA.TransformPosition(T.A)),Q(BtoA.TransformPosition(T.B)),R(BtoA.TransformPosition(T.C));
        FBox Bounds(ForceInit);Bounds+=P;Bounds+=Q;Bounds+=R;
        if(!NA.Bounds.Intersect(Bounds))continue;
        for(int I=NA.Start;I<NA.Start+NA.Count;++I)if(A.Triangles[I].Bounds.Intersect(Bounds)&&TrianglesIntersect(A.Triangles[I],P,Q,R)){if(ContactPoint)*ContactPoint=(P+Q+R)/3;return true;}
    }
    return false;
}
bool MeshesIntersect(const FMeshTree& A,int IA,const FMeshTree& B,int IB,const FMatrix& BtoA,FVector* ContactPoint=nullptr)
{
    const FBox BoxB=B.Nodes[IB].Bounds.TransformBy(BtoA);
    if(!A.Nodes[IA].Bounds.Intersect(BoxB))return false;
    // Degenerate scale has no meaningful inverse. Do not certify a clear path.
    if(FMath::Abs(BtoA.Determinant())<1.e-18)return true;
    const FMatrix AtoB=BtoA.Inverse();
    return IntersectNodes(A,IA,B,IB,BtoA,BoxB,AtoB,A.Nodes[IA].Bounds.TransformBy(AtoB).ExpandBy(1.e-6),ContactPoint);
}
bool ObstacleMeshHit(const FRobotGeometryTree& Moving,const FTransform& Pose,const FTransform& BoxPose,const FVector& Extent,
    const FRobotGeometryTree& Tree,const FTransform& World,const FBox& Bounds,bool Cube,FVector* ContactPoint=nullptr)
{
    if(Moving)
    {
        if(Cube)
        {
            const FVector Skin=FVector(.05)/World.GetScale3D().GetAbs();
            if(!MeshBoundsOverlapBoxInterior(*Moving,Pose.ToMatrixWithScale()*World.ToInverseMatrixWithScale(),
                FBox(Bounds.Min+Skin,Bounds.Max-Skin)))return false;
        }
        return MeshesIntersect(*Moving,0,*Tree,0,World.ToMatrixWithScale()*Pose.ToInverseMatrixWithScale(),ContactPoint)
            ||Inside(*Tree,World.InverseTransformPosition(BoxPose.GetLocation()))
            ||Inside(*Moving,Pose.InverseTransformPosition(World.TransformPosition(Bounds.GetCenter())));
    }
    const FMatrix ToMesh=BoxPose.ToMatrixWithScale()*World.ToInverseMatrixWithScale();
    return HitsTree(*Tree,0,FBox(-Extent,Extent).TransformBy(ToMesh),World.ToMatrixWithScale()*BoxPose.ToInverseMatrixWithScale(),Extent)
        ||Inside(*Tree,ToMesh.GetOrigin());
}

bool Visible(const UStaticMeshComponent* C)
{
    return IsValid(C)&&C->IsRegistered()&&C->GetStaticMesh()&&C->IsVisible()&&!C->bHiddenInGame
        &&C->GetOwner()&&!C->GetOwner()->IsHidden()&&!C->ComponentHasTag(TEXT("MotionIgnore"));
}
bool InPart(const USceneComponent* C,const USceneComponent* Root){return Root&&(C==Root||C->IsAttachedTo(Root));}

using FLinkCheck=TFunction<bool(const TArray<FTransform>&,FString&)>;
TSharedPtr<const FLinkCheck,ESPMode::ThreadSafe> CookedLinkCheck(const ARobotArm& Arm)
{
    check(IsInGameThread());
    if(!Arm.ChaosPhysics || !Arm.ChaosPhysics->Ready())return {};
    const auto& Links=Arm.ChaosPhysics->Links;
    using FCheck=TSharedPtr<const FLinkCheck,ESPMode::ThreadSafe>;
    static TMap<TWeakObjectPtr<AFactoryPhysicsBody>,FCheck> Cache;
    if(const auto* Found=Cache.Find(Links[0].Get()))return *Found;
    for(auto It=Cache.CreateIterator();It;++It)if(!It.Key().IsValid())It.RemoveCurrent();
    struct FPair {int32 A,B;FTransform First,Second;FFactorySeatClearance::FPairQuery Overlap;};
    TArray<FPair> Pairs;
    for(int32 A=0;A<Links.Num();++A)for(int32 B=A+2;B<Links.Num();++B)
    {
        if(Arm.ChaosPhysics->IsCalibratedPair(A,B))continue;
        auto Query=FFactorySeatClearance::FreezeHullPair(Links[A]->Body->GetBodySetup(),Links[B]->Body->GetBodySetup());
        if(Query)Pairs.Add({A,B,Links[A]->ShapeInVisual,Links[B]->ShapeInVisual,MoveTemp(Query)});
    }
    auto Test=[Pairs=MoveTemp(Pairs)](const TArray<FTransform>& Frames,FString& Why)
    {
        for(const auto& Pair:Pairs)
        {
            const auto Relative=(Pair.Second*Frames[Pair.B]).GetRelativeTransform(Pair.First*Frames[Pair.A]);
            if(Pair.Overlap(Relative,.5))
            {Why=FString::Printf(TEXT("물리 링크 간섭 · 링크 %d / %d (5 mm 여유)"),Pair.A+1,Pair.B+1);return false;}
        }
        return true;
    };
    return Cache.Add(Links[0].Get(),MakeShared<FLinkCheck,ESPMode::ThreadSafe>(MoveTemp(Test)));
}
}

void FRobotMotionScene::Capture(ARobotArm& Arm,USceneComponent* Part,bool Held,const FTransform* TCPInPart,const FTransform* InstalledPart)
{
    DepthObstacle=Arm.DepthObstacle;SurveyedPickup=Arm.SurveyedPickup;SurveyedBodyFrame=Arm.SurveyedBodyFrame;
    bGuardApproach=Arm.bGuardApproach && SurveyedPickup.IsValid() && Part && SurveyedPickup->Visual.Get()==Part && !Held && !InstalledPart;
    Contact=Part;bHeld=Held;Shapes.Reset();Obstacles.Reset();bHasCollisionPrimitives=false;
    PrimitiveQuery=FCollisionQueryParams(SCENE_QUERY_STAT(RobotMotion),false,&Arm);
    if(IsValid(Part))ContactInTCP=Part->GetComponentTransform().GetRelativeTransform(Arm.GetTCPWorld());
    for(const auto& B:Arm.MeshBindings)if(B.Mesh&&B.JointIndex>=0)
        Shapes.Add({B.Mesh->GetBoundingBox(),B.RelativePoseCm,B.JointIndex,false,B.Mesh.Get()});
    if(Arm.WristCamera && Arm.WristCamera->GetStaticMesh())
    {
        UStaticMesh* Mesh=Arm.WristCamera->GetStaticMesh();
        const FTransform Dome(FQuat::Identity,Arm.WristCamera->LensInWristCm,Arm.WristCamera->GetRelativeScale3D());
        Shapes.Add({Mesh->GetBoundingBox(),Dome,5,false,Mesh});
    }
    SelfPairs.Reset();
    for(int32 I=0;I<Shapes.Num();++I)for(int32 J=I+1;J<Shapes.Num();++J)
    {
        const int32 A=Shapes[I].Joint,B=Shapes[J].Joint;
        if(FMath::Abs(A-B)>1 && !(Arm.ChaosPhysics && Arm.ChaosPhysics->IsCalibratedPair(A,B)))SelfPairs.Add({I,J});
    }
    const FTransform ArmTCP=Held && Part && !TCPInPart?Arm.GetTCPWorld():FTransform::Identity;
    const FVector ArmOrigin=Arm.GetActorLocation();
    for(TActorIterator<AActor> It(Arm.GetWorld());It;++It)
    {
        if(It->ActorHasTag(TEXT("FactoryPhysicsProxy")))
        {
            PrimitiveQuery.AddIgnoredActor(*It);
            continue;
        }
        if(*It==&Arm)continue;
        TInlineComponentArray<UPrimitiveComponent*> Primitives(*It);
        // Match the live object mask. A scene component without any physics
        // shapes cannot make a volume hit. A single such component used to
        // trigger a world-wide overlap query for every joint and jaw.
        if(!bHasCollisionPrimitives)for(auto* C:Primitives)
        {
            if(Cast<UStaticMeshComponent>(C) || !C->IsRegistered() || !C->IsQueryCollisionEnabled() ||
                C->GetCollisionResponseToChannel(ECC_PhysicsBody)!=ECR_Block ||
                C->ComponentHasTag(TEXT("MotionIgnore")) || InPart(C,Part))continue;
            const auto Type=C->GetCollisionObjectType();
            if(Type!=ECC_WorldStatic && Type!=ECC_WorldDynamic && Type!=ECC_PhysicsBody && Type!=ECC_Pawn)continue;
            const auto* Instance=C->GetBodyInstance();
            if((Instance && Instance->IsValidBodyInstance()) ||
                C->GetAllPhysicsObjects().ContainsByPredicate([](auto Obj){return Obj!=nullptr;}))
            {bHasCollisionPrimitives=true;break;}
        }
        if(It->IsHidden())continue; // Hidden collision volumes above still participate.
        TInlineComponentArray<UStaticMeshComponent*> Components(*It);
        for(auto* C:Components)if(Visible(C))
        {
            // The empty gripper starts beside the dropped wheel. Ignore only
            // that part while planning its outward escape; keep all other checks.
            if(Part&&Arm.RecoveryEscapeContact.Get()==Part&&InPart(C,Part))continue;
            if(Held&&InPart(C,Part))
            {
                const FTransform Local=TCPInPart?C->GetComponentTransform().GetRelativeTransform(Part->GetComponentTransform())*TCPInPart->Inverse():
                    C->GetComponentTransform().GetRelativeTransform(ArmTCP);
                Shapes.Add({C->GetStaticMesh()->GetBoundingBox(),Local,5,true,C->GetStaticMesh()});
            }
            else
            {
                const auto World=InstalledPart&&InPart(C,Part)?C->GetComponentTransform().GetRelativeTransform(Part->GetComponentTransform())*(*InstalledPart):C->GetComponentTransform();
                const auto Bounds=C->GetStaticMesh()->GetBoundingBox().TransformBy(World);
                // Broad phase only. An object can move into this volume later;
                // membership is refreshed at 10 Hz while servo transforms at 120 Hz.
                if(Bounds.ComputeSquaredDistanceToPoint(ArmOrigin)<FMath::Square(800.))
                    Obstacles.Add({C,World,Bounds});
            }
        }
    }
}
void FRobotMotionScene::AddJawEnvelope(const ARobotArm& Arm,bool Open)
{
    const auto& Jaw=Arm.WheelJaw;
    const double Radius=100.*Jaw.PadRadiusM;
    // Include the pad stroke from closed to open in the unloaded envelope.
    const double Stroke=Open?Radius:0.;
    const FVector Extent(Radius,Radius+Stroke*.5,Radius);
    for(double Side:{-1.,1.})for(double Height:{-1.,1.})
    {
        const FVector Centre(Height*Jaw.HalfPadSpacingCm,Side*(Jaw.HalfOpeningCm+Stroke*.5),0.);
        Shapes.Add({FBox(-Extent,Extent),FTransform(Centre),5,false,nullptr,true});
    }
}
bool FRobotMotionScene::IsGeometryReady() const
{
    auto Check=[](UStaticMesh* M){const auto* T=M?GeometryCache().Find(M):nullptr;return !M||(T&&Ready(*T));};
    for(const auto& S:Shapes)if(!Check(S.Mesh.Get()))return false;
    for(const auto& O:Obstacles)if(auto* C=O.Component.Get())if(Visible(C)&&!Check(C->GetStaticMesh()))return false;
    return true;
}
bool FRobotMotionScene::PrepareGeometry(bool Wait) const
{
    if(IsGeometryReady())return true;
    static uint64 Frame=MAX_uint64;static double Used=0;
    const bool Limit=!Wait&&FApp::CanEverRender();
    if(Limit&&Frame!=GFrameCounter){Frame=GFrameCounter;Used=0;}
    if(Limit&&Used>=.002)return false;
    const double Started=FPlatformTime::Seconds(),Deadline=Started+(Limit?.002-Used:.002);
    ON_SCOPE_EXIT{if(Limit)Used+=FPlatformTime::Seconds()-Started;};
    for(auto It=GeometryCache().CreateIterator();It;++It)if(!It.Key().IsValid()&&Ready(It.Value()))It.RemoveCurrent();
    // Count in-flight work once per pass, not once for every uncached surface.
    // Keep the game-thread copy budget and cap outstanding worker memory.
    int32 Running=0;
    if(!Wait)for(const auto& E:GeometryCache())Running+=!Ready(E.Value);
    const int32 Capacity=FMath::Clamp(FPlatformMisc::NumberOfCores(),2,6);
    auto Prepare=[&](UStaticMesh* M)
    {
        if(!M)return true;
        if(const auto* Found=GeometryCache().Find(M))
        {
            if(Wait)(*Found)->Work.Wait();
            return Ready(*Found);
        }
        if(!Wait && (Running>=Capacity || FPlatformTime::Seconds()>=Deadline))return false;
        auto T=Geometry(M);
        if(Wait)T->Work.Wait();
        else ++Running;
        return Ready(T);
    };
    bool Done=true;
    for(const auto& S:Shapes)Done=Prepare(S.Mesh.Get())&&Done;
    for(const auto& O:Obstacles)if(auto* C=O.Component.Get())if(Visible(C))Done=Prepare(C->GetStaticMesh())&&Done;
    return Done;
}
void FRobotMotionScene::FreezeForPlanning(const ARobotArm& Arm)
{
    check(IsInGameThread() && IsGeometryReady());
    struct FShape {FBox Bounds;FTransform Pose;FRobotGeometryTree Mesh;int32 Joint;bool Payload,Tool;};
    struct FSurface {FBox Local,Bounds;FTransform World;FRobotGeometryTree Mesh;FString Name;bool Contact,Cube;};
    struct FVolume {FBox Bounds;FFactorySeatClearance::FBoxQuery Overlap;FString Name;};
    TArray<FShape> Moving;TArray<FSurface> Fixed;TArray<FVolume> Volumes;
    for(const auto& S:Shapes)
        Moving.Add({S.Bounds,S.Local,S.Mesh.IsValid()?Geometry(S.Mesh.Get()):nullptr,S.Joint,S.bPayload,S.bTool});
    for(const auto& O:Obstacles)if(const auto* C=O.Component.Get();Visible(C))
    {
        UStaticMesh* M=C->GetStaticMesh();
        Fixed.Add({M->GetBoundingBox(),O.Bounds,O.World,Geometry(M),C->GetOwner()->GetName()+TEXT("/")+C->GetName(),
            InPart(C,Contact.Get()),M->GetPathName()==TEXT("/Engine/BasicShapes/Cube.Cube")});
    }
    if(auto* Depth=DepthObstacle.Get())Volumes.Add({Depth->Bounds.GetBox(),{},Depth->GetName()});
    if(bHasCollisionPrimitives)
        for(TActorIterator<AActor> It(Arm.GetWorld());It;++It)
        {
            if(*It==&Arm || It->ActorHasTag(TEXT("FactoryPhysicsProxy")))continue;
            TInlineComponentArray<UPrimitiveComponent*> Components(*It);
            for(auto* C:Components)if(!Cast<UStaticMeshComponent>(C) && C->IsRegistered() && C->IsQueryCollisionEnabled()
                && C->GetCollisionResponseToChannel(ECC_PhysicsBody)==ECR_Block && !C->ComponentHasTag(TEXT("MotionIgnore")))
            {
                const auto Type=C->GetCollisionObjectType();
                if(Type!=ECC_WorldStatic && Type!=ECC_WorldDynamic && Type!=ECC_PhysicsBody && Type!=ECC_Pawn)continue;
                const auto* Instance=C->GetBodyInstance();
                if((!Instance || !Instance->IsValidBodyInstance()) &&
                    !C->GetAllPhysicsObjects().ContainsByPredicate([](auto Obj){return Obj!=nullptr;}))continue;
                if(InPart(C,Contact.Get()))continue;
                Volumes.Add({C->Bounds.GetBox(),FFactorySeatClearance::FreezeBoxQuery(C->GetBodySetup(),C->GetComponentTransform()),C->GetName()});
            }
        }
    FBox Survey(ForceInit);TArray<FShape> Probes;
    FFactorySeatClearance::FBoxQuery SurveyOverlap;
    if(SurveyedPickup.IsValid() && Arm.ChaosPhysics && Arm.ChaosPhysics->Ready())
    {
        auto* B=SurveyedPickup->Body.Get();
        SurveyOverlap=FFactorySeatClearance::FreezeBoxQuery(B->GetBodySetup(),SurveyedBodyFrame);
        Survey=B->Bounds.GetBox().TransformBy(B->GetComponentTransform().ToInverseMatrixWithScale()*SurveyedBodyFrame.ToMatrixWithScale());
        for(int32 J=3;J<6;++J)
        {
            const auto* L=Arm.ChaosPhysics->Links[J].Get();
            const auto E=L->Body->GetScaledBoxExtent()+FVector(1.5);
            Probes.Add({FBox(-E,E),L->ShapeInVisual,nullptr,J,false,false});
        }
    }
    auto Query=[Moving=MoveTemp(Moving),Fixed=MoveTemp(Fixed),Volumes=MoveTemp(Volumes),Probes=MoveTemp(Probes),Survey,SurveyOverlap=MoveTemp(SurveyOverlap),
        Joints=Arm.GetDefinitions(),TCPInJoint=Arm.ToolInLastJointCm,Base=Arm.GetActorTransform(),Pairs=SelfPairs,Held=bHeld,Hulls=CookedLinkCheck(Arm)]
        (const TArray<double>& Q,bool Guard,bool AllowContact,FString& Why)->TOptional<bool>
    {
        FTransform TCP;TArray<FTransform> Frames;
        if(!FRobotKinematics::ForwardKinematics(Joints,Q,TCPInJoint,TCP,&Frames))return false;
        bool Live=false;
        if(Hulls && !(*Hulls)(Frames,Why))return false;
        if(Guard && Survey.IsValid)
            for(const auto& P:Probes)
            {
                const auto At=P.Pose*Frames[P.Joint]*Base;
                if(!P.Bounds.TransformBy(At).Intersect(Survey))continue;
                if(!SurveyOverlap){Live=true;break;}
                if(SurveyOverlap(At,P.Bounds.GetExtent())){Why=FString::Printf(TEXT("깊이 관측 · 링크 %d / 공급 부품"),P.Joint+1);return false;}
            }
        TArray<FTransform,TInlineAllocator<24>> Poses;TArray<FBox,TInlineAllocator<24>> Boxes;
        for(const auto& S:Moving)
        {
            const auto P=S.Pose*((S.Payload||S.Tool)?TCP:Frames[S.Joint]);
            Poses.Add(P);Boxes.Add(S.Bounds.TransformBy(P));
            if(S.Mesh && S.Mesh->Nodes.IsEmpty()){Why=TEXT("경로 검사 메시 CPU LOD0 누락");return false;}
        }
        auto PairHits=[&](int32 A,int32 B)
        {
            if(!Boxes[A].Intersect(Boxes[B]))return false;
            const auto& MA=Moving[A].Mesh;const auto& MB=Moving[B].Mesh;
            const auto BA=Poses[B].ToMatrixWithScale()*Poses[A].ToInverseMatrixWithScale();
            return !MA || !MB || MeshesIntersect(*MA,0,*MB,0,BA) || Inside(*MA,FVector(BA.TransformPosition(MB->Triangles[0].A))) ||
                Inside(*MB,Poses[B].InverseTransformPosition(Poses[A].TransformPosition(MA->Triangles[0].A)));
        };
        for(const auto& P:Pairs)if(PairHits(P.X,P.Y))
        {Why=FString::Printf(TEXT("로봇 자기 간섭 · 링크 %d / %d"),Moving[P.X].Joint+1,Moving[P.Y].Joint+1);return false;}
        for(int32 I=0;I<Moving.Num();++I)
        {
            const auto& S=Moving[I];
            if(Held && !S.Payload&&!S.Tool && S.Joint<4 && S.Mesh)
                for(int32 J=0;J<Moving.Num();++J)if(Moving[J].Payload && PairHits(I,J))
                {Why=FString::Printf(TEXT("운반 부품 / 링크 %d"),S.Joint+1);return false;}
            const auto P=Poses[I]*Base;
            const FVector Ext=S.Bounds.GetExtent()*P.GetScale3D().GetAbs();
            const FTransform BoxPose(P.GetRotation(),P.TransformPosition(S.Bounds.GetCenter()));
            const FBox Box=FBox(-Ext,Ext).TransformBy(BoxPose);
            for(const auto& V:Volumes)if(Box.Intersect(V.Bounds))
            {
                if(!V.Overlap){Live=true;continue;}
                if(V.Overlap(BoxPose,Ext)){Why=TEXT("지형/충돌 볼륨 간섭 · ")+V.Name;return false;}
            }
            for(const auto& O:Fixed)
            {
                if(!Box.Intersect(O.Bounds)||(!Guard&&AllowContact&&O.Contact&&!S.Payload&&S.Joint>=4))continue;
                if(O.Mesh->Nodes.IsEmpty() || ObstacleMeshHit(S.Mesh,P,BoxPose,Ext,O.Mesh,O.World,O.Local,O.Cube))
                {Why=FString::Printf(TEXT("경로 간섭 · %s / 링크 %d"),*O.Name,S.Joint+1);return false;}
            }
        }
        return Live?TOptional<bool>():TOptional<bool>(true);
    };
    PlanningGeometry=MakeShared<FFrozenCheck,ESPMode::ThreadSafe>(MoveTemp(Query));
}

bool FRobotMotionScene::RefreshTransforms()
{
    bool Changed=false;
    for(auto& O:Obstacles)
    {
        auto* C=O.Component.Get();
        if(!C || !C->GetStaticMesh()){Changed=true;O.Bounds=FBox(ForceInit);continue;}
        const auto& Current=C->GetComponentTransform();
        if(Current.Equals(O.World,0.))continue;
        Changed|=!Current.Equals(O.World,1.e-6);
        O.World=Current;O.Bounds=C->GetStaticMesh()->GetBoundingBox().TransformBy(O.World);
    }
    return Changed;
}
bool FRobotMotionScene::Clear(const ARobotArm& Arm,const TArray<double>& Q,FString& Reason) const
{
    const double Started=FPlatformTime::Seconds();
    ON_SCOPE_EXIT{static int SlowLogged=0;const double Ms=1000*(FPlatformTime::Seconds()-Started);if(Ms>8&&SlowLogged++<25)UE_LOG(LogTemp,Display,TEXT("MOTION_QUERY_SLOW %s %.2fms %s"),*Arm.GetName(),Ms,*Reason);};
    FTransform TCP;TArray<FTransform> Frames;
    if(!FRobotKinematics::ForwardKinematics(Arm.GetDefinitions(),Q,Arm.ToolInLastJointCm,TCP,&Frames))return false;
    if(const auto Hulls=CookedLinkCheck(Arm);Hulls && !(*Hulls)(Frames,Reason))return false;
    if(bGuardApproach && SurveyedPickup.IsValid() && Arm.ChaosPhysics && Arm.ChaosPhysics->Ready())
    {
        auto* Part=SurveyedPickup.Get();
        // Query the cooked target in the coordinate frame registered by the camera.
        // The box encloses each configured rigid wrist link including a servo tracking margin.
        for(int32 I=3;I<6;++I)
        {
            const auto* Link=Arm.ChaosPhysics->Links[I].Get();
            const auto Proposed=Link->ShapeInVisual*Frames[I]*Arm.GetActorTransform();
            const auto AtBody=Proposed.GetRelativeTransform(SurveyedBodyFrame)*Part->Body->GetComponentTransform();
            const FVector Extent=Link->Body->GetScaledBoxExtent()+FVector(1.5);
            const double Reach=Extent.Size()+Part->Body->Bounds.SphereRadius;
            if(FVector::DistSquared(Proposed.GetLocation(),SurveyedBodyFrame.GetLocation())>Reach*Reach)continue;
            if(Part->Body->OverlapComponent(AtBody.GetLocation(),AtBody.GetRotation(),FCollisionShape::MakeBox(Extent)))
            {Reason=FString::Printf(TEXT("깊이 관측 · 링크 %d / %s"),I+1,*Part->PartId);return false;}
        }
    }
    // Compute link frames and envelopes once for the entire sampled pose.
    TArray<FTransform,TInlineAllocator<24>> LocalPoses;
    TArray<FBox,TInlineAllocator<24>> LocalBoxes;
    for(const auto& Shape:Shapes)
    {
        auto& Local=LocalPoses.Add_GetRef(Shape.Local*((Shape.bPayload || Shape.bTool)?TCP:Frames[Shape.Joint]));
        LocalBoxes.Add(Shape.Bounds.TransformBy(Local));
    }
    for(const FIntPoint& Pair:SelfPairs)
    {
        if(!LocalBoxes[Pair.X].Intersect(LocalBoxes[Pair.Y]))continue;
        const auto& A=Shapes[Pair.X];const auto& B=Shapes[Pair.Y];
        const auto& PoseA=LocalPoses[Pair.X];const auto& PoseB=LocalPoses[Pair.Y];
        const auto MeshA=Geometry(A.Mesh.Get()),MeshB=Geometry(B.Mesh.Get());
        if(!Ready(MeshA)||!Ready(MeshB)||MeshA->Nodes.IsEmpty()||MeshB->Nodes.IsEmpty())
        {Reason=TEXT("자기 간섭 검사 형상 준비 중");return false;}
        const FMatrix BtoA=PoseB.ToMatrixWithScale()*PoseA.ToInverseMatrixWithScale();
        if(MeshesIntersect(*MeshA,0,*MeshB,0,BtoA) ||
            Inside(*MeshA,FVector(BtoA.TransformPosition(MeshB->Triangles[0].A))) ||
            Inside(*MeshB,PoseB.InverseTransformPosition(PoseA.TransformPosition(MeshA->Triangles[0].A))))
        {Reason=FString::Printf(TEXT("로봇 자기 간섭 · 링크 %d / %d"),A.Joint+1,B.Joint+1);return false;}
    }
    // A held part is no longer an obstacle in the world snapshot. Test it
    // against the upstream links in their moving frames, including the forearm.
    if(bHeld)
    {
        for(int32 L=0;L<Shapes.Num();++L)
        {
            const auto& Link=Shapes[L];
            if(Link.bPayload||Link.bTool||Link.Joint>=4||!Link.Mesh.IsValid())continue;
            const auto& LinkPose=LocalPoses[L];
            for(int32 P=0;P<Shapes.Num();++P)
            {
                const auto& Payload=Shapes[P];
                if(!Payload.bPayload || !LocalBoxes[L].Intersect(LocalBoxes[P]))continue;
                const auto& PartPose=LocalPoses[P];
                const auto A=Geometry(Link.Mesh.Get()),B=Geometry(Payload.Mesh.Get());
                if(!Ready(A)||!Ready(B)||A->Nodes.IsEmpty()||B->Nodes.IsEmpty())
                {Reason=TEXT("운반 부품/링크 형상 준비 중");return false;}
                const FMatrix IntoLink=PartPose.ToMatrixWithScale()*LinkPose.ToInverseMatrixWithScale();
                if(MeshesIntersect(*A,0,*B,0,IntoLink,nullptr)
                    ||Inside(*A,FVector(IntoLink.TransformPosition(B->Triangles[0].A)))
                    ||Inside(*B,PartPose.InverseTransformPosition(LinkPose.TransformPosition(A->Triangles[0].A))))
                {Reason=FString::Printf(TEXT("운반 부품 %s / 링크 %d (%s)"),*Payload.Mesh->GetName(),Link.Joint+1,*Link.Mesh->GetName());return false;}
            }
        }
    }
    // Broad phase and all UObject access stay on the game thread. The
    // workers read the immutable trees and copied transforms only. Join
    // before issuing the control command, in original obstacle order.
    struct FMovingTest
    {
        FRobotGeometryTree Tree;
        FTransform World,Box;
        FVector Extent;
        FBox Bounds;
        int32 Shape;
    };
    struct FObstacleTest
    {
        int32 MovingIndex;
        FRobotGeometryTree Tree;
        FTransform World;
        FBox Bounds;
        UStaticMeshComponent* Component;
        FVector Point=FVector::ZeroVector;
        bool Hit=false;
    };
    TArray<FMovingTest,TInlineAllocator<16>> ActiveShapes;
    TArray<FObstacleTest,TInlineAllocator<32>> Tests;
    const FTransform RobotBase=Arm.GetActorTransform();
    int32 DenseTests=0;
    for(int32 ShapeIndex=0;ShapeIndex<Shapes.Num();++ShapeIndex)
    {
        const auto& S=Shapes[ShapeIndex];
        const FTransform Pose=LocalPoses[ShapeIndex]*RobotBase;
        const FVector Extent=S.Bounds.GetExtent()*Pose.GetScale3D().GetAbs();
        const FTransform BoxPose(Pose.GetRotation(),Pose.TransformPosition(S.Bounds.GetCenter()));
        const FBox BoxBounds=FBox(-Extent,Extent).TransformBy(BoxPose);
        if(auto* Surface=DepthObstacle.Get();Surface && BoxBounds.Intersect(Surface->Bounds.GetBox()) &&
            Surface->OverlapComponent(BoxPose.GetLocation(),BoxPose.GetRotation(),FCollisionShape::MakeBox(Extent)))
        {Reason=TEXT("깊이 카메라 · ")+GetNameSafe(Surface->GetOwner());return false;}
        FRobotGeometryTree Moving;
        int32 MovingIndex=INDEX_NONE;
        for(const auto& O:Obstacles)
        {
            if(!BoxBounds.Intersect(O.Bounds))continue;
            auto* C=O.Component.Get();if(!Visible(C))continue;
            // The wrist/tool may touch only the explicitly selected part; upper
            // arm/elbow still collide with it. No whole-car collision exemption.
            if(!bGuardApproach&&!S.bPayload&&S.Joint>=4&&InPart(C,Contact.Get()))continue;
            const auto& World=O.World;
            const auto Bounds=C->GetStaticMesh()->GetBoundingBox();
            const auto Tree=Geometry(C->GetStaticMesh());
            if(!Moving && S.Mesh.IsValid())Moving=Geometry(S.Mesh.Get());
            if(!FApp::CanEverRender()){Tree->Work.Wait();if(Moving)Moving->Work.Wait();}
            if(!Ready(Tree)||(Moving&&!Ready(Moving))){Reason=TEXT("충돌 형상 준비 중");return false;}
            if(Tree->Nodes.IsEmpty()||(Moving&&Moving->Nodes.IsEmpty()))
            {
                const FString Path=Tree->Nodes.IsEmpty()?C->GetStaticMesh()->GetPathName():S.Mesh->GetPathName();
                Reason=TEXT("경로 검사 메시의 CPU LOD0을 읽을 수 없음 · ")+Path;
                return false;
            }
            if(MovingIndex==INDEX_NONE)
                MovingIndex=ActiveShapes.Add({Moving,Pose,BoxPose,Extent,BoxBounds,ShapeIndex});
            Tests.Add({MovingIndex,Tree,World,Bounds,C});
            if(Tree->Triangles.Num()>=1024 || (Moving && Moving->Triangles.Num()>=1024))++DenseTests;
        }
        // Landscape, blocking volumes and other primitive collision (static
        // meshes above do not require collision enabled). Sensors normally only
        // block Visibility and are deliberately not physical obstacles.
        if(!bHasCollisionPrimitives)continue;
        TArray<FOverlapResult> Hits;
        FCollisionObjectQueryParams Objects;Objects.AddObjectTypesToQuery(ECC_WorldStatic);Objects.AddObjectTypesToQuery(ECC_WorldDynamic);Objects.AddObjectTypesToQuery(ECC_PhysicsBody);Objects.AddObjectTypesToQuery(ECC_Pawn);
        Arm.GetWorld()->OverlapMultiByObjectType(Hits,BoxPose.GetLocation(),BoxPose.GetRotation(),Objects,FCollisionShape::MakeBox(Extent),PrimitiveQuery);
        for(const auto& Hit:Hits)if(auto* C=Hit.GetComponent())
            if(!Cast<UStaticMeshComponent>(C)&&C->GetCollisionResponseToChannel(ECC_PhysicsBody)==ECR_Block
                &&!C->GetOwner()->ActorHasTag(TEXT("FactoryPhysicsProxy"))
                &&!C->ComponentHasTag(TEXT("MotionIgnore"))&&!InPart(C,Contact.Get()))
            {Reason=TEXT("지형/충돌 볼륨 간섭: ")+C->GetOwner()->GetName();return false;}
    }
    // A door has many independent panel, window and tool pairs. Dispatch
    // just one batch per complete pose. No scene lookup on worker threads.
    // ParallelFor joins before the controller can publish a command.
    auto CheckPair=[&](int32 Index)
    {
        auto& Test=Tests[Index];
        const auto& M=ActiveShapes[Test.MovingIndex];
        Test.Hit=ObstacleMeshHit(M.Tree,M.World,M.Box,M.Extent,Test.Tree,Test.World,Test.Bounds,
            Test.Tree->bUnitCube,&Test.Point);
    };
    if(DenseTests>=4 && FPlatformMisc::NumberOfCores()>2)
        ParallelFor(Tests.Num(),CheckPair,EParallelForFlags::Unbalanced);
    else for(int32 Idx=0;Idx<Tests.Num();++Idx)
    {
        CheckPair(Idx);
        if(Tests[Idx].Hit)break;
    }
    for(const auto& Test:Tests)if(Test.Hit)
    {
        const auto& M=ActiveShapes[Test.MovingIndex];
        const auto& S=Shapes[M.Shape];
        const auto& Pose=M.World;
        const auto& BoxPose=M.Box;
        const auto& BoxBounds=M.Bounds;
        const auto* C=Test.Component;
        const FVector& ContactPoint=Test.Point;
        {UE_LOG(LogTemp,Verbose,TEXT("MOTION_CONTACT %s %s approx=%s tcp=%s"),*Arm.GetName(),*C->GetName(),*Pose.TransformPosition(ContactPoint).ToString(),*(TCP*Arm.GetActorTransform()).GetLocation().ToString());Reason=FString::Printf(TEXT("경로 간섭: %s / %s / %s (%s) · 검사 위치 %s · 링크 범위 %s / 구조물 %s"),*C->GetOwner()->GetName(),*C->GetName(),*C->GetStaticMesh()->GetName(),S.bPayload?TEXT("운반 부품"):*FString::Printf(TEXT("링크 %d"),S.Joint+1),*BoxPose.GetLocation().ToCompactString(),*BoxBounds.ToString(),*Test.Bounds.TransformBy(Test.World).ToString());return false;}
    }
    return true;
}

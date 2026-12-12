#include "FactorySeatClearance.h"
#include "FactoryModuleStation.h"
#include "FactoryFoldingBench.h"
#include "FactoryPhysicsBody.h"
#include "FactoryCollisionShape.h"
#include "PhysicsEngine/BodySetup.h"
#include "PhysicsEngine/BodyInstance.h"
#include "EngineUtils.h"
#include "Chaos/Box.h"
#include "Chaos/Convex.h"
#include "Chaos/GJK.h"
#include "Algo/Sort.h"
#include <algorithm>

FFactorySeatClearance::FFactorySeatClearance(const AFactoryPhysicsBody& Part,const AActor* Tool,const FTransform& Mounted,bool ProvenLinkProgram)
    : Rack(Part.VisualPose()),MountCenter(Mounted.TransformPosition(Part.ShapeInVisual.GetLocation())),bProvenLinkProgram(ProvenLinkProgram)
{
    for(TActorIterator<AActor> It(Part.GetWorld());It;++It)
    {
        if(*It==Tool)continue;
        TInlineComponentArray<UPrimitiveComponent*> Components(*It);
        for(auto* C:Components)
        {
            if(!C->IsRegistered() || !C->IsPhysicsCollisionEnabled() ||
                C->GetCollisionResponseToChannel(ECC_PhysicsBody)!=ECR_Block)continue;
            // Registered visual meshes can carry collision settings without
            // owning any Chaos shapes. Query the separate body that owns them.
            const FBodyInstance* Instance=C->GetBodyInstance();
            if((!Instance || !Instance->IsValidBodyInstance()) &&
                !C->GetAllPhysicsObjects().ContainsByPredicate([](auto Handle){return Handle!=nullptr;}))continue;
            const int32 Index=Bodies.AddDefaulted();
            auto& B=Bodies[Index];
            B.Component=C;
            B.Frame=C->GetComponentTransform();
            B.WorldBounds=C->Bounds.GetBox();
            const auto* Rigid=Cast<AFactoryPhysicsBody>(*It);
            B.Name=Rigid?Rigid->PartId:It->GetName()+TEXT("/")+C->GetName();
            if(FFactoryModuleStation::TracksRigidSeat(Part.PartId) && C!=Part.Body)
            {
                // Reserve room for loaded servo error and the Chaos contact
                // skin during transport. Only the seat-to-body mounting
                // interface is allowed to close its gap on final descent.
                B.bMatingSurface=B.Name.StartsWith(TEXT("vehicle_")) ||
                    (Part.PartId==AFactoryFoldingBench::PartId && B.Name==TEXT("module:RearSeat_InstallJig"));
                B.PayloadClearanceCm=.8;
            }
            if(C==Part.Body)Payload=Index;
            if(!C->IsA<UFactoryCollisionShape>() || !B.Frame.GetScale3D().Equals(FVector::OneVector,1.e-6))continue;
            B.Geometry=FCad::Read(C->GetBodySetup());
            if(B.Geometry)B.WorldBounds=B.Geometry->Tree[0].Bounds.TransformBy(B.Frame);
        }
    }
    SweepRadius=Part.Body->Bounds.SphereRadius+
        FVector::Dist(Part.Body->Bounds.Origin,Part.Body->GetComponentLocation());
}

TSharedPtr<const FFactorySeatClearance::FCad> FFactorySeatClearance::FCad::Read(const UBodySetup* Setup)
{
    check(IsInGameThread());
    if(!Setup)return {};
    static TMap<TWeakObjectPtr<const UBodySetup>,TSharedPtr<const FCad>> Cache;
    if(auto* Entry=Cache.Find(Setup);Entry && (*Entry)->CookId==Setup->BodySetupGuid)return *Entry;
    for(auto It=Cache.CreateIterator();It;++It)if(!It.Key().IsValid())It.RemoveCurrent();
    const auto& Hulls=Setup->AggGeom.ConvexElems;
    if(Hulls.IsEmpty() || Setup->AggGeom.GetElementCount()!=Hulls.Num())return {};
    auto Cad=MakeShared<FCad>();
    Cad->CookId=Setup->BodySetupGuid;
    for(const auto& H:Hulls)
    {
        if(!H.GetChaosConvexMesh() || !H.GetTransform().Equals(FTransform::Identity))return {};
        Cad->Indices.Add(Cad->Hulls.Num());
        Cad->Hulls.Add({H.ElemBox,H.GetChaosConvexMesh()});
    }
    Cad->BuildNode(0,Hulls.Num());
    Cache.Add(Setup,Cad);
    return Cad;
}

FFactorySeatClearance::FFactorySeatClearance(const AFactoryPhysicsBody& Part,const FTransform& Pickup,const FTransform& Mount,
    const TMap<const AFactoryPhysicsBody*,FTransform>& DockFrames)
    :Rack(Pickup),MountCenter(Mount.TransformPosition(Part.ShapeInVisual.GetLocation()))
{
    for(const auto& Pair:DockFrames)
    {
        const auto* Body=Pair.Key;
        auto Cad=FCad::Read(Body->Body->GetBodySetup());
        if(!Cad || !Pair.Value.GetScale3D().Equals(FVector::OneVector,1.e-6))continue;
        const int32 Index=Bodies.AddDefaulted();
        auto& B=Bodies[Index];
        B.Name=Body->PartId;B.Geometry=MoveTemp(Cad);B.Frame=Pair.Value;
        B.WorldBounds=B.Geometry->Tree[0].Bounds.TransformBy(B.Frame);
        if(Body==&Part)
        {
            Payload=Index;
            const FBox& Local=B.Geometry->Tree[0].Bounds;
            SweepRadius=Local.GetExtent().Size()+Local.GetCenter().Size();
        }
        else
        {
            B.bMatingSurface=B.Name.StartsWith(TEXT("vehicle_")) ||
                (Part.PartId==AFactoryFoldingBench::PartId && B.Name==TEXT("module:RearSeat_InstallJig"));
            B.PayloadClearanceCm=.8;
        }
    }
}

int32 FFactorySeatClearance::ExcludeCertifiedBodies(const FFactorySeatClearance& Preview,const FTransform& NominalDock,
    const FTransform& MeasuredDock,double PoseReserveCm)
{
    if(!Bodies.IsValidIndex(Payload) || !Preview.Bodies.IsValidIndex(Preview.Payload))return 0;
    const auto& Load=Bodies[Payload];
    const auto& Expected=Preview.Bodies[Preview.Payload];
    if(!Load.Geometry || Load.Geometry!=Expected.Geometry ||
        !Load.Frame.GetRelativeTransform(Rack).Equals(Expected.Frame.GetRelativeTransform(Preview.Rack),1.e-5))return 0;
    int32 Covered=0;
    for(int32 I=Bodies.Num()-1;I>=0;--I)
    {
        if(I==Payload || !Bodies[I].Geometry)continue;
        const auto& B=Bodies[I];
        const auto* Fixed=Preview.Bodies.FindByPredicate([&](const FBody& F){return F.Name==B.Name && B.Geometry==F.Geometry;});
        if(!Fixed)continue;
        const auto A=B.Frame.GetRelativeTransform(MeasuredDock),P=Fixed->Frame.GetRelativeTransform(NominalDock);
        if(!A.GetScale3D().Equals(P.GetScale3D(),1.e-6))continue;
        const auto& Box=B.Geometry->Tree[0].Bounds;
        const double Error=FVector::Distance(A.GetLocation(),P.GetLocation())+
            (Box.GetExtent().Size()+Box.GetCenter().Size())*A.GetRotation().AngularDistance(P.GetRotation());
        if(Error>PoseReserveCm)continue;
        Bodies.RemoveAt(I,1,EAllowShrinking::No);
        if(I<Payload)--Payload;
        ++Covered;
    }
    return Covered;
}

int32 FFactorySeatClearance::FCad::BuildNode(int32 First,int32 Count)
{
    FNode N;
    N.First=First;
    N.Count=Count;
    for(int32 I=First;I<First+Count;++I)N.Bounds+=Hulls[Indices[I]].Bounds;
    const int32 Index=Tree.Add(N);
    if(Count>8)
    {
        const FVector Size=N.Bounds.GetSize();
        const int32 Axis=Size.X>=Size.Y && Size.X>=Size.Z?0:Size.Y>=Size.Z?1:2;
        auto* Start=Indices.GetData()+First;
        std::nth_element(Start,Start+Count/2,Start+Count,[&](int32 A,int32 B)
        {
            const auto& X=Hulls[A].Bounds;const auto& Y=Hulls[B].Bounds;
            return X.Min[Axis]+X.Max[Axis]<Y.Min[Axis]+Y.Max[Axis];
        });
        const int32 Left=BuildNode(First,Count/2);
        const int32 Right=BuildNode(First+Count/2,Count-Count/2);
        Tree[Index].Left=Left;
        Tree[Index].Right=Right;
    }
    return Index;
}

bool FFactorySeatClearance::FBody::Intersects(const FTransform& Box,FVector Extent,const FBox& Bounds) const
{
    if(!WorldBounds.Intersect(Bounds))return false;
    if(!Geometry)return Component->OverlapComponent(Box.GetLocation(),Box.GetRotation(),FCollisionShape::MakeBox(Extent));
    const FTransform Local=Box.GetRelativeTransform(Frame);
    const FBox LocalBounds=FBox(-Extent,Extent).TransformBy(Local);
    const Chaos::TBox<Chaos::FReal,3> Shape(-Extent,Extent);
    const Chaos::FRigidTransform3 Pose(Local.GetLocation(),Local.GetRotation());
    TArray<int32,TInlineAllocator<32>> Pending;
    Pending.Add(0);
    while(!Pending.IsEmpty())
    {
        const FNode& N=Geometry->Tree[Pending.Pop(EAllowShrinking::No)];
        if(!N.Bounds.Intersect(LocalBounds))continue;
        if(N.Left!=INDEX_NONE){Pending.Add(N.Left);Pending.Add(N.Right);continue;}
        for(int32 I=N.First;I<N.First+N.Count;++I)
        {
            const auto& Hull=Geometry->Hulls[Geometry->Indices[I]];
            if(Hull.Bounds.Intersect(LocalBounds) && Chaos::GJKIntersection(*Hull.Shape,Shape,Pose))return true;
        }
    }
    return false;
}

FFactorySeatClearance::FBoxQuery FFactorySeatClearance::FreezeBoxQuery(const UBodySetup* Shape,const FTransform& Frame)
{
    if(!Shape || !Frame.GetScale3D().Equals(FVector::OneVector))return {};
    FBody Body;
    Body.Frame=Frame;Body.Geometry=FCad::Read(Shape);
    if(Body.Geometry)
    {
        Body.WorldBounds=Body.Geometry->Tree[0].Bounds.TransformBy(Frame);
        return [Body=MoveTemp(Body)](const FTransform& Box,const FVector& Extent)
        {return Body.Intersects(Box,Extent,FBox(-Extent,Extent).TransformBy(Box));};
    }
    if(Shape->AggGeom.GetElementCount()!=1 || Shape->AggGeom.BoxElems.Num()!=1)return {};
    const auto& Element=Shape->AggGeom.BoxElems[0];
    const FVector FixedExtent=.5*FVector(Element.X,Element.Y,Element.Z);
    const FTransform Fixed=Element.GetTransform()*Frame;
    return [Fixed,FixedExtent](const FTransform& Box,const FVector& Extent)
    {
        const auto Local=Box.GetRelativeTransform(Fixed);
        return Chaos::GJKIntersection(Chaos::TBox<Chaos::FReal,3>(-FixedExtent,FixedExtent),
            Chaos::TBox<Chaos::FReal,3>(-Extent,Extent),Chaos::FRigidTransform3(Local.GetLocation(),Local.GetRotation()));
    };
}

bool FFactorySeatClearance::HitsPart(const FTransform& Box,FVector Extent,const FTransform& PartPose) const
{
    if(!Bodies.IsValidIndex(Payload))return true;
    const auto AtRack=Box.GetRelativeTransform(PartPose)*Rack;
    return Bodies[Payload].Intersects(AtRack,Extent,FBox(-Extent,Extent).TransformBy(AtRack));
}

FFactorySeatClearance::FPairQuery FFactorySeatClearance::FreezeHullPair(const UBodySetup* Fixed,const UBodySetup* Moving)
{
    FBody A,B;A.Geometry=FCad::Read(Fixed);B.Geometry=FCad::Read(Moving);
    if(!A.Geometry || !B.Geometry)return {};
    A.Frame=B.Frame=FTransform::Identity;
    return [A=MoveTemp(A),B=MoveTemp(B)](const FTransform& Relative,double Margin)
    {return A.IntersectsBody(B,Relative,Margin);};
}

bool FFactorySeatClearance::FBody::IntersectsBody(const FBody& Moving,const FTransform& MovedFrame,double ClearanceCm,FString* Contact,double SupportBandCm,bool* Supported) const
{
    const FTransform Relative=MovedFrame.GetRelativeTransform(Frame);
    if(!Geometry || !Moving.Geometry)
    {
        if(ClearanceCm>0.)
        {
            if(Moving.Geometry)
            {
                // A single bounding box fills the space under/behind a
                // tilted seat. Query the obstacle against its individual
                // cooked hull envelopes instead, keeping the full margin.
                TArray<int32,TInlineAllocator<32>> Pending;
                Pending.Add(0);
                while(!Pending.IsEmpty())
                {
                    const FNode& N=Moving.Geometry->Tree[Pending.Pop(EAllowShrinking::No)];
                    if(!WorldBounds.Intersect(N.Bounds.TransformBy(MovedFrame).ExpandBy(ClearanceCm*1.733)))continue;
                    if(N.Left!=INDEX_NONE){Pending.Add(N.Left);Pending.Add(N.Right);continue;}
                    for(int32 I=N.First;I<N.First+N.Count;++I)
                    {
                        const auto& Hull=Moving.Geometry->Hulls[Moving.Geometry->Indices[I]].Bounds;
                        const FVector Extent=Hull.GetExtent()+FVector(ClearanceCm);
                        if(Component->OverlapComponent(MovedFrame.TransformPosition(Hull.GetCenter()),MovedFrame.GetRotation(),
                            FCollisionShape::MakeBox(Extent)))return true;
                    }
                }
                return false;
            }
            const FBox Local=Moving.Component->CalcBounds(FTransform::Identity).GetBox();
            return Component->OverlapComponent(MovedFrame.TransformPosition(Local.GetCenter()),MovedFrame.GetRotation(),
                FCollisionShape::MakeBox(Local.GetExtent()*MovedFrame.GetScale3D().GetAbs()+FVector(ClearanceCm)));
        }
        return Component->ComponentOverlapComponent(Moving.Component,MovedFrame.GetLocation(),MovedFrame.GetRotation(),FCollisionQueryParams::DefaultQueryParam);
    }
    const Chaos::FRigidTransform3 Pose(Relative.GetLocation(),Relative.GetRotation());
    const FMatrix MovingToFixed = Relative.ToMatrixWithScale();
    struct FPair { int32 Fixed, Moving; FBox Bounds; };
    TArray<FPair,TInlineAllocator<64>> Pending;
    auto MovedBounds = [&](const FBox& Box) { return Box.TransformBy(MovingToFixed).ExpandBy(ClearanceCm); };
    Pending.Add({0,0,MovedBounds(Moving.Geometry->Tree[0].Bounds)});
    while(!Pending.IsEmpty())
    {
        const auto Pair=Pending.Pop(EAllowShrinking::No);
        const auto& Fixed=Geometry->Tree[Pair.Fixed];
        const auto& Load=Moving.Geometry->Tree[Pair.Moving];
        if(!Fixed.Bounds.Intersect(Pair.Bounds))continue;
        if(Fixed.Left!=INDEX_NONE && (Load.Left==INDEX_NONE || Fixed.Count>=Load.Count))
        {
            Pending.Add({Fixed.Left,Pair.Moving,Pair.Bounds});
            Pending.Add({Fixed.Right,Pair.Moving,Pair.Bounds});
        }
        else if(Load.Left!=INDEX_NONE)
        {
            Pending.Add({Pair.Fixed,Load.Left,MovedBounds(Moving.Geometry->Tree[Load.Left].Bounds)});
            Pending.Add({Pair.Fixed,Load.Right,MovedBounds(Moving.Geometry->Tree[Load.Right].Bounds)});
        }
        else for(int32 M=Load.First;M<Load.First+Load.Count;++M)
        {
            const auto& MobileHull=Moving.Geometry->Hulls[Moving.Geometry->Indices[M]];
            const auto Bounds=MovedBounds(MobileHull.Bounds);
            for(int32 F=Fixed.First;F<Fixed.First+Fixed.Count;++F)
            {
                const auto& FixedHull=Geometry->Hulls[Geometry->Indices[F]];
                if(FixedHull.Bounds.Intersect(Bounds) &&
                    Chaos::GJKIntersection(*FixedHull.Shape,*MobileHull.Shape,Pose,ClearanceCm))
                {
                    if(Contact || SupportBandCm>0.)
                    {
                        Chaos::FReal Depth=0.;Chaos::FVec3 FixedPoint,MovingPoint,Normal;
                        int32 FixedVertex=INDEX_NONE,MovingVertex=INDEX_NONE;
                        if(Chaos::GJKPenetration(*FixedHull.Shape,*MobileHull.Shape,Pose,
                            Depth,FixedPoint,MovingPoint,Normal,FixedVertex,MovingVertex))
                        {
                            const FVector Up=Frame.InverseTransformVectorNoScale(FVector::UpVector);
                            const bool UnderLoad=(FVector(FixedPoint)-Relative.GetLocation()).Dot(Up)<0.;
                            if(SupportBandCm>0. && UnderLoad && FVector(Normal).Dot(Up)>.5 &&
                                Depth>=0. && Depth<=SupportBandCm)
                            {if(Supported)*Supported=true;continue;}
                            if(Contact)*Contact=FString::Printf(TEXT(" · 충돌체 %d/%d · 고정부 형상 좌표 cm %s · 침투 %.3f mm"),
                                Geometry->Indices[F],Moving.Geometry->Indices[M],*FVector(FixedPoint).ToCompactString(),10.*Depth);
                        }
                    }
                    return true;
                }
            }
        }
    }
    return false;
}

bool FFactorySeatClearance::CheckCushionDock(const FTransform& Start,const FTransform& Mount,const FVector& Centre,
    double ToleranceCm,FString& Obstacle) const
{
    if(!Bodies.IsValidIndex(Payload) || ToleranceCm<=0.)return false;
    const auto& Load=Bodies[Payload];
    const double Radius=Load.Component->Bounds.SphereRadius;
    const FVector A=Start.TransformPosition(Centre),B=Mount.TransformPosition(Centre);
    const double Angle=Start.GetRotation().AngularDistance(Mount.GetRotation());
    const double Sweep=FVector::Dist(A,B)+Radius*Angle;
    const int32 Steps=FMath::Max(1,FMath::CeilToInt(Sweep/.1));
    const FTransform Offset=Load.Frame.GetRelativeTransform(Rack);
    for(int32 I=0;I<=Steps;++I)
    {
        const double T=double(I)/Steps;
        FTransform P=Start;P.SetRotation(FQuat::Slerp(Start.GetRotation(),Mount.GetRotation(),T).GetNormalized());
        P.SetTranslation(FMath::Lerp(A,B,T)-P.TransformVector(Centre));
        const FTransform Frame=Offset*P;
        const FBox Bounds=Load.Component->CalcBounds(Frame).GetBox();
        bool OnSupport=false;
        for(int32 J=0;J<Bodies.Num();++J)
        {
            const auto& Fixed=Bodies[J];
            if(J==Payload || !Fixed.WorldBounds.Intersect(Bounds))continue;
            const bool Support=Fixed.Name.StartsWith(TEXT("vehicle_")) || Fixed.Name==TEXT("module:Seat_Rear_Fixtures");
            // Contact under the part is possible at the very end of seating.
            // All other faces and workpieces keep the free-motion criterion.
            const double Band=Support && (1.-T)*Sweep<=ToleranceCm?ToleranceCm:0.;
            FString Detail;
            if(Fixed.IntersectsBody(Load,Frame,0.,&Detail,Band,&OnSupport)){Obstacle=Fixed.Name+Detail;return false;}
        }
        // The real drive stops when the underside bears on the fixture
        // within the datum window. Do not plan a stroke through that support.
        if(OnSupport)return true;
    }
    return true;
}

double FFactorySeatClearance::TransitGapCm(const FTransform& Start,const FTransform& End,const FVector& Centre,bool MinimumOnly) const
{
    FString Obstacle;
    for(const double Gap:{.40,.15,.06,.03})
        if((!MinimumOnly||Gap<=.03) && HasTransitGap(Start,End,Centre,Gap,Obstacle))return Gap;
    if(!MinimumOnly && Bodies.IsValidIndex(Payload) && Bodies[Payload].Name.StartsWith(TEXT("module:Seat_Rear_Back_")))
        for(const double Gap:{.019,.012})
            if(HasTransitGap(Start,End,Centre,Gap,Obstacle))return Gap;
    return 0.;
}

bool FFactorySeatClearance::HasTransitGap(const FTransform& Start,const FTransform& End,const FVector& Centre,double Gap,FString& Obstacle) const
{
    if(!Bodies.IsValidIndex(Payload))return false;
    const auto& Load=Bodies[Payload];
    const FVector A=Start.TransformPosition(Centre),B=End.TransformPosition(Centre);
    const double Radius=SweepRadius;
    const double Sweep=FVector::Distance(A,B)+Radius*Start.GetRotation().AngularDistance(End.GetRotation());
    // The midpoint envelope covers every rigid-body pose in the interval.
    // Refine only near contact, retaining the actual installed neighbours.
    TArray<FVector2D,TInlineAllocator<32>> Pending;
    Pending.Emplace(0.,1.);
    while(!Pending.IsEmpty())
    {
        const FVector2D Span=Pending.Pop(EAllowShrinking::No);
        const double T=(Span.X+Span.Y)*.5,Inflation=Sweep*(Span.Y-Span.X)*.5;
        FTransform Mid=Start;
        Mid.SetRotation(FQuat::Slerp(Start.GetRotation(),End.GetRotation(),T).GetNormalized());
        Mid.SetTranslation(FMath::Lerp(A,B,T)-Mid.TransformVector(Centre));
        if(!CargoBlocked(Mid,Obstacle,false,Gap+Inflation))continue;
        // Resolve the narrow backrest bracket below the requested separation.
        // Reject a genuinely blocked midpoint immediately.
        if(Inflation<=FMath::Clamp(.2*Gap,.001,.01) || CargoBlocked(Mid,Obstacle,false,Gap))return false;
        Pending.Emplace(T,Span.Y);Pending.Emplace(Span.X,T);
    }
    return true;
}

bool FFactorySeatClearance::CargoBlocked(const FTransform& PartPose,FString& Obstacle,bool DescribeContact,double MinimumGapCm) const
{
    if(!Bodies.IsValidIndex(Payload)){Obstacle=TEXT("운반 부품 충돌체 누락");return true;}
    const auto& Load=Bodies[Payload];
    const FTransform Frame=Load.Frame.GetRelativeTransform(Rack)*PartPose;
    const FBox Bounds=Load.Geometry?Load.Geometry->Tree[0].Bounds.TransformBy(Frame):
        Load.Component->CalcBounds(Frame).GetBox();
    const double Approach=FMath::Clamp(FVector::Distance(Frame.GetLocation(),MountCenter)/8.,0.,1.);
    for(int32 I=0;I<Bodies.Num();++I)
    {
        const double Gap=FMath::Max(MinimumGapCm,Bodies[I].PayloadClearanceCm*(Bodies[I].bMatingSurface?Approach:1.));
        if(I==Payload || !Bodies[I].WorldBounds.Intersect(Bounds.ExpandBy(Gap)))continue;
        FString Contact;
        if(Bodies[I].IntersectsBody(Load,Frame,Gap,DescribeContact?&Contact:nullptr)){Obstacle=Bodies[I].Name+Contact;return true;}
    }
    return false;
}

bool FFactorySeatClearance::Blocked(const FTransform& Box,FVector Extent,const FTransform* PartPose,FString& Obstacle) const
{
    const FBox Bounds=FBox(-Extent,Extent).TransformBy(Box);
    if(PartPose && HitsPart(Box,Extent,*PartPose))
    {Obstacle=Bodies.IsValidIndex(Payload)?Bodies[Payload].Name:TEXT("운반 부품 충돌체 누락");return true;}
    for(int32 I=0;I<Bodies.Num();++I)
    {
        if(I!=Payload && Bodies[I].Intersects(Box,Extent,Bounds)){Obstacle=Bodies[I].Name;return true;}
    }
    return false;
}

bool FFactorySeatClearance::LinkBlocked(const FTransform& Box,FVector Extent,const FTransform* PartPose,FString& Obstacle) const
{
    // A deployed operation already measured the real wrist over this joint
    // program. Still examine its full physical envelope and current neighbours.
    if(bProvenLinkProgram)return Blocked(Box,Extent,PartPose,Obstacle);
    if(PartPose && HitsPart(Box,Extent,*PartPose))
    {Obstacle=Bodies.IsValidIndex(Payload)?Bodies[Payload].Name:TEXT("운반 부품 충돌체 누락");return true;}
    const FBox Bounds=FBox(-Extent,Extent).TransformBy(Box);
    for(int32 I=0;I<Bodies.Num();++I)
    {
        if(I==Payload)continue;
        const auto& Fixed=Bodies[I];
        // Half the maximum distance between IK collision samples plus the
        // loaded tracking allowance. Links never mate with the vehicle.
        const double Padding=1.+Fixed.PayloadClearanceCm;
        const FVector Expanded=Extent+FVector(Padding);
        if(Fixed.Intersects(Box,Expanded,Bounds.ExpandBy(1.733*Padding)))
        {Obstacle=Fixed.Name;return true;}
    }
    return false;
}

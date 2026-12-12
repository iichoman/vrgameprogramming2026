#include "FactoryFrontSeatPair.h"
#include "FactoryCabinArm.h"
#include "FactoryChaosSimulation.h"
#include "FactoryPhysicsBody.h"
#include "FactoryPhysicsConstraint.h"
#include "FactorySeatClearance.h"
#include "Components/BoxComponent.h"
#include "PhysicsEngine/BodySetup.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "Chaos/Convex.h"

namespace
{
struct FFrontSweep
{
    FTransform Pose;
    FBox Bounds;
    double Reserve;
    int32 End;
    FTransform From,To;
    double HalfArc;
};

// Split only a potentially overlapping pair of motion intervals. Distance
// bounds shrink with the interval; the tracking allowance stays in force.
FTransform Between(const FTransform& From,const FTransform& To,double T)
{
    return FTransform(FQuat::Slerp(From.GetRotation(),To.GetRotation(),T).GetNormalized(),
        FMath::Lerp(From.GetLocation(),To.GetLocation(),T));
}

bool SharedInterval(const FFrontSweep& X,const FFrontSweep& Y,double Tracking,
    const FFactorySeatClearance::FPairQuery& Overlap)
{
    struct FRange {double A,B,HalfA,HalfB;};
    TArray<FRange,TInlineAllocator<24>> Stack;
    Stack.Add({.5,.5,.5,.5});
    while(!Stack.IsEmpty())
    {
        const auto S=Stack.Pop(EAllowShrinking::No);
        const double DA=2.*S.HalfA*X.HalfArc,DB=2.*S.HalfB*Y.HalfArc;
        const FTransform Pose=Between(Y.From,Y.To,S.B).GetRelativeTransform(Between(X.From,X.To,S.A));
        if(!Overlap(Pose,Tracking+DA+DB))continue;
        if(DA+DB<=.05 || Overlap(Pose,Tracking))return true;
        if(DA>=DB)
        {
            for(double Sign:{-1.,1.})Stack.Add({S.A+Sign*S.HalfA*.5,S.B,S.HalfA*.5,S.HalfB});
        }
        else for(double Sign:{-1.,1.})Stack.Add({S.A,S.B+Sign*S.HalfB*.5,S.HalfA,S.HalfB*.5});
    }
    return false;
}
}

bool FFactoryFrontSeatPair::Plan(const FFactoryModuleStation& Left,const FFactoryChaosPart& L,
    const FFactoryModuleStation& Right,const FFactoryChaosPart& R,const FTransform& Car)
{
    bConsidered=true;
    if(!Left.bTimedSeatRoute || !Right.bTimedSeatRoute || !Left.Arm.IsValid() || !Right.Arm.IsValid() ||
        Left.Arm==Right.Arm || !L.Rigid.IsValid() || !R.Rigid.IsValid() || !Car.IsValid())
    {Decision=TEXT("독립된 앞좌석 경로 미확인");return false;}
    Overlap=FFactorySeatClearance::FreezeHullPair(L.Rigid->Body->GetBodySetup(),R.Rigid->Body->GetBodySetup());
    if(!Overlap){Decision=TEXT("좌석 충돌 형상 누락");return false;}

    // Occupancy is in the clamped carrier frame. A segment's interval covers
    // the swept rim, not just the path of the centre. Add 1 cm per load for
    // following error. Test the actual cooked convexes on broad-phase hits.
    auto Build=[&](const FFactoryModuleStation& Station,const FFactoryChaosPart& Part,double Side,
        TArray<FFrontSweep>& Out,double& LinkSide,double& LoadSide)
    {
        const auto& Path=Station.IngressInVehicle;
        const auto& Arm=*Station.Arm.Get();
        const auto& Samples=Arm.GetElbowRoute();
        if(Path.Num()<4 || Path.Num()>512 || Samples.IsEmpty() || Station.HomeWaypoints.IsEmpty())return false;
        const FVector Ext=Part.Rigid->Body->GetUnscaledBoxExtent();
        const FBox Local(-Ext,Ext);
        TArray<FVector> HullPoints;
        for(const auto& Element:Part.Rigid->Body->GetBodySetup()->AggGeom.ConvexElems)
        {
            const auto Mesh=Element.GetChaosConvexMesh();
            if(!Mesh || Mesh->NumVertices()<4)return false;
            for(int32 V=0;V<Mesh->NumVertices();++V)
                HullPoints.Add(Element.GetTransform().TransformPosition(FVector(Mesh->GetVertex(V))));
        }
        const double Radius=Ext.Size();
        if(!(Radius>0.) || !Part.Rigid->Body->GetComponentScale().Equals(FVector::OneVector,1.e-5))return false;
        const auto InCar=Arm.WorkFrame().GetRelativeTransform(Car);
        LinkSide=LoadSide=TNumericLimits<double>::Max();
        auto Inset=[&](const FVector& P,double RadiusCm)
        {LinkSide=FMath::Min(LinkSide,Side*InCar.TransformPosition(P).Y-RadiusCm);};
        // Include retracted links and the return to the home stop. Keep a
        // separating strip between all links and the opposite carried load.
        for(int32 I=0;I<Samples.Num();++I)
        {
            const auto& U=Samples[FMath::Max(I-1,0)];
            const auto& V=Samples[I];
            const double Motion=FVector::Dist(U.Shoe.GetLocation(),V.Shoe.GetLocation())+
                27.*U.Shoe.GetRotation().AngularDistance(V.Shoe.GetRotation())+
                82.*FVector::Dist(U.Distal,V.Distal)+138.*FVector::Dist(U.Direction,V.Direction);
            if(!FMath::IsFinite(Motion) || Motion>1000.)return false;
            const int32 Steps=FMath::Max(1,FMath::CeilToInt(Motion/2.));
            for(int32 J=1;J<=Steps;++J)
            {
                const double T=double(J)/Steps;
                FTransform Shoe;Shoe.Blend(U.Shoe,V.Shoe,T);
                const FVector Tip=FMath::Lerp(U.Distal,V.Distal,T).GetSafeNormal();
                const FVector Direction=FMath::Lerp(U.Direction,V.Direction,T).GetSafeNormal();
                const FVector C=Shoe.TransformPosition(FVector(0,0,27));
                const FVector H=C+Tip*82.;
                FVector A,B;
                if(!Tip.IsUnit() || !Direction.IsUnit() || !Arm.PlaceLinks(H,Direction,A,B))return false;
                Inset(Shoe.GetLocation(),7.);Inset(C,10.);Inset(H,9.);
                Inset(A,14.);Inset(B,22.);Inset(Arm.SlideFoot(A,B),38.);
            }
        }
        const FTransform Shape=Part.Rigid->ShapeInVisual;
        FTransform Prev=Shape*Part.SupplyDatum.GetRelativeTransform(Car);
        auto AddSpan=[&](const FTransform& End,int32 Index)
        {
            const double Arc=FVector::Dist(Prev.GetLocation(),End.GetLocation())+
                Radius*Prev.GetRotation().AngularDistance(End.GetRotation());
            if(!End.IsValid() || !FMath::IsFinite(Arc) || Arc>1000.)return false;
            const int32 Steps=FMath::Max(1,FMath::CeilToInt(Arc/1.5));
            if(Out.Num()+Steps>4096)return false;
            const double Margin=1.+.5*Arc/Steps;
            for(int32 J=0;J<Steps;++J)
            {
                const double T=(J+.5)/Steps;
                const FTransform Pose(FQuat::Slerp(Prev.GetRotation(),End.GetRotation(),T),
                    FMath::Lerp(Prev.GetLocation(),End.GetLocation(),T));
                const FBox Box=Local.TransformBy(Pose).ExpandBy(Margin);
                double Clearance=Side<0.?-Box.Max.Y:Box.Min.Y;
                if(Clearance<0. && !HullPoints.IsEmpty())
                {
                    const FVector Axis=Pose.InverseTransformVectorNoScale(FVector(0.,Side,0.));
                    double Extreme=TNumericLimits<double>::Max();
                    for(const FVector& P:HullPoints)Extreme=FMath::Min(Extreme,P.Dot(Axis));
                    Clearance=FMath::Max(Clearance,Side*Pose.GetLocation().Y+Extreme-Margin-.2);
                }
                LoadSide=FMath::Min(LoadSide,Clearance);
                Out.Add({Pose,Box,Margin,Index,Between(Prev,End,double(J)/Steps),
                    Between(Prev,End,double(J+1)/Steps),.5*Arc/Steps});
            }
            Prev=End;
            return true;
        };
        FTransform Lift=Prev;Lift.AddToTranslation(Car.InverseTransformVectorNoScale(FVector(0,0,16)));
        if(!AddSpan(Lift,0))return false;
        for(int32 K=0;K<Path.Num();++K)if(!AddSpan(Shape*Path[K],K))return false;
        return AddSpan(Shape*Part.MountInVehicle,Path.Num());
    };
    TArray<FFrontSweep> A,B;
    double LA,LB,PA,PB;
    if(!Build(Left,L,-1.,A,LA,PA) || !Build(Right,R,1.,B,LB,PB))
    {Decision=TEXT("좌우 로봇의 왕복 경로 구간 확인 실패");return false;}
    UE_LOG(LogTemp,Display,TEXT("FRONT_PAIR_ENVELOPE links_cm=%.2f,%.2f seats_cm=%.2f,%.2f spans=%d,%d"),LA,LB,PA,PB,A.Num(),B.Num());
    if(FMath::Min3(LA+PB,LB+PA,LA+LB)<4.)
    {Decision=TEXT("반대편 좌석과 로봇 링크의 분리 여유 부족");return false;}

    // One-way precedence avoids cyclic waits. The right robot may enter
    // every non-conflicting approach segment before the left one finishes.
    // Pairwise moving endpoints and the installed state are different
    // constraints. A retained left seat has no swept arc. Reserve its
    // measured installation error budget separately and verify it again
    // before releasing the other side.
    const int32 FinalL=Left.IngressInVehicle.Num();
    const int32 FinalR=Right.IngressInVehicle.Num();
    const bool Fast=L.Settings.FastParts.Contains(L.Id) && R.Settings.FastParts.Contains(R.Id) &&
        !L.bInterrupted && !R.bInterrupted;
    int32 LastMoving=INDEX_NONE;
    Gate=INDEX_NONE;
    WaitThrough.Reset();
    if(Fast)WaitThrough.Init(INDEX_NONE,FinalR+1);
    for(const auto& Y:B)for(const auto& X:A)
    {
        if(Fast ? X.End<=WaitThrough[Y.End] :
            (Gate!=INDEX_NONE && Y.End>=Gate && X.End<=LastMoving))continue;
        if(!X.Bounds.Intersect(Y.Bounds) || !Overlap(Y.Pose.GetRelativeTransform(X.Pose),X.Reserve+Y.Reserve))continue;
        if(!SharedInterval(X,Y,2.,Overlap))continue;
        if(Gate==INDEX_NONE || Y.End<Gate)Gate=Y.End;
        if(Fast)WaitThrough[Y.End]=X.End;
        LastMoving=FMath::Max(LastMoving,X.End);
    }
    ReleaseAfter=LastMoving;
    if(Gate!=INDEX_NONE && ReleaseAfter>=FinalL-1)
    {
        const FTransform Mount=L.Rigid->ShapeInVisual*L.MountInVehicle;
        const FFrontSweep Parked{Mount,A.Last().Bounds,.2,FinalL,Mount,Mount,0.};
        for(const auto& Y:B)if(Y.End>=Gate && SharedInterval(Parked,Y,1.2,Overlap))
        {
            UE_LOG(LogTemp,Warning,TEXT("FRONT_PAIR_FIXED_CONFLICT right=%d"),Y.End);
            Decision=TEXT("왼쪽 장착 상태에서 오른쪽 경로 재검사 필요");return false;
        }
        ReleaseAfter=FinalL;
    }
    if(Gate!=INDEX_NONE && (Gate<2 || Gate>=FinalR-1))
    {Decision=TEXT("픽업 또는 안착 위치까지 공용 공간 점유");return false;}
    Decision=Gate==INDEX_NONE?TEXT("독립 통로"):TEXT("중앙 공유 구간 · 좌측 우선");
    bParallel=true;
    return true;
}

bool FFactoryFrontSeatPair::Observe(const FFactoryModuleStation& Left,const FFactoryChaosPart& L,
    FFactoryModuleStation& Right,const FFactoryChaosPart& R,double Dt)
{
    using E=FFactoryModuleStation::EPhase;
    const bool Retained=L.bMounted && !L.Grip && !UFactoryPhysicsConstraint::Broken(L.Mount);
    auto Completed=[&](int32 End)
    {
        if(End==INDEX_NONE || Retained)return true;
        if(End>=Left.IngressInVehicle.Num()-1)return false;
        return HomeAt[0]>=0. || Left.Phase>E::Traverse ||
            (Left.Phase==E::Traverse && Left.SeatWaypoint>End);
    };
    int32 Stop=Completed(ReleaseAfter)?INDEX_NONE:Gate;
    if(Stop!=INDEX_NONE && !WaitThrough.IsEmpty())
    {
        // The left arm has priority. Never pass an unconfirmed reservation.
        // A detour or interrupted guide must not release another segment.
        int32 First=Right.Phase==E::Traverse ? Right.SeatWaypoint+1 : Gate;
        First=FMath::Max(First,Gate);
        const bool Nominal=!Left.SeatReplan && !Left.DetourInVehicle.IsSet() && !Left.DepthVia.IsSet() &&
            !Right.SeatReplan && !Right.DetourInVehicle.IsSet() && !Right.DepthVia.IsSet() &&
            !L.bInterrupted && !R.bInterrupted;
        if(!Nominal)Stop=First;
        else
        {
            Stop=INDEX_NONE;
            for(int32 Index=First;Index<WaitThrough.Num();++Index)
                if(!Completed(WaitThrough[Index])){Stop=Index;break;}
        }
    }
    Right.FrontStopBefore=Stop;
    if(Right.FrontStopBefore!=INDEX_NONE && Right.bFrontWaiting)WaitSeconds+=Dt;
    if(!L.Rigid.IsValid() || !R.Rigid.IsValid() || !Overlap)return false;
    if(IsValid(L.Grip) && IsValid(R.Grip) && !UFactoryPhysicsConstraint::Broken(L.Grip) && !UFactoryPhysicsConstraint::Broken(R.Grip))
    {
        HeldTogether+=Dt;
        if(Left.Phase==E::Traverse && Right.Phase==E::Traverse && !Right.bFrontWaiting)InsideTogether+=Dt;
    }
    // Check the two real rigid bodies even during a hold or a local replan.
    // Reserve the distance the outermost point can travel before the next sample.
    const auto* A=L.Rigid->Body.Get();const auto* B=R.Rigid->Body.Get();
    auto EdgeSpeed=[](const UBoxComponent* Body)
    {
        return Body->GetPhysicsLinearVelocity().Size()+Body->Bounds.SphereRadius*Body->GetPhysicsAngularVelocityInRadians().Size();
    };
    const double Reserve=.4+FMath::Max(Dt,1./30.)*(EdgeSpeed(A)+EdgeSpeed(B));
    return !A->Bounds.GetBox().ExpandBy(Reserve).Intersect(B->Bounds.GetBox()) ||
        !Overlap(B->GetComponentTransform().GetRelativeTransform(A->GetComponentTransform()),Reserve);
}

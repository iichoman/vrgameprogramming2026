#include "FactoryCabinArm.h"
#include "EngineUtils.h"
#include "FactoryWristCamera.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Engine/OverlapResult.h"
#include "FactoryPhysicsBody.h"
#include "FactorySeatClearance.h"
#include "PhysicsEngine/BodySetup.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace
{
constexpr double LinkLength=220.;
constexpr double HandLength=82.;
constexpr double ProximalLength=LinkLength-HandLength;
void Link(UStaticMeshComponent* Mesh,const FVector& Start,const FVector& End,double Width)
{
    Mesh->SetRelativeLocationAndRotation((Start+End)*.5,(End-Start).Rotation());
    Mesh->SetRelativeScale3D(FVector((End-Start).Size(),Width,Width)/100.);
}
}

AFactoryCabinArm::AFactoryCabinArm()
{
    WristCamera=CreateDefaultSubobject<UFactoryWristCamera>(TEXT("WristDepthCamera"));
    WristCamera->SetupAttachment(FunctionalRoot);
    WristCamera->LensInWristCm=FVector(5.,0.,25.);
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
    C->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
    C->SetCollisionResponseToAllChannels(ECR_Ignore);
    C->SetCollisionResponseToChannel(FactoryOptics::TraceChannel,ECR_Block);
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
    Peers.Reset();bPeersCaptured=false;
    Super::Configure(Item);
    bGlass=Item.TypeId==TEXT("glazing_robot");
    Side=Item.TypeId==TEXT("seat_robot_left")?-1:Item.TypeId==TEXT("seat_robot_right")?1:0;
    VisualRoot->SetRelativeLocation(FVector(0.,-Side*SideOffsetCm,0.));
    if(Selection)Selection->SetRelativeLocation(FVector(0.,Side*SideOffsetCm,.6));
    // The glazing gantry parks on the opposite side of the car. Mount its
    // optical dome below the inboard lip of the flange, clear of the spindle.
    // The seat must clear the rear door aperture. Its Ø11 mm optical head sits
    // inside the Ø60 mm spindle with a flush window on the outer surface.
    WristCamera->LensInWristCm=bGlass?FVector(0.,-6.,19.):FVector(1.72,1.72,18.);
    WristCamera->SetRelativeScale3D(FVector(bGlass?.045:.011));
    WristCamera->WindowOffsetInWristCm=bGlass?FVector::ZeroVector:FVector(.44,.44,0.);
    for(UStaticMeshComponent* Part:Parts)if(Part->ComponentHasTag(TEXT("EquipmentFootprint")))Part->SetVisibility(false);
    const double RailHalfWidth=bGlass?705.:810.,BridgeHeight=bGlass?395.:350.;
    const FLinearColor Steel(.18f,.23f,.27f),Accent=bGlass?FLinearColor(.035f,.52f,.67f):FLinearColor(.95f,.40f,.06f);
    // Separate cantilevers leave the swept volume below the bridges free of uprights.
    const double TrackZ=Side?615.:BridgeHeight;
    const double OuterY=Side?900.:RailHalfWidth;
    for(double Y:{-OuterY,OuterY})
    {
        if(Side && Y*Side<0.)continue;
        Block(FVector(0,Y,TrackZ+20),FVector(Side?770.:650.,16,20),Steel);
        for(double Sign:{-1.,1.})
        {
            auto* Column=Block(FVector(Sign*(Side?375.:312.),Y,TrackZ*.5),FVector(18,18,TrackZ+20),Steel);
            if(Side)
            {
                Column->ComponentTags.Add(TEXT("SeatGantryColumn"));
                Column->SetCollisionProfileName(TEXT("BlockAll"));
                Column->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
            }
        }
    }
    Bridge=Block({},FVector(22,2*RailHalfWidth+18,20),Steel);
    Carriage=Block({},FVector(42,55,28),Accent);
    if(!bGlass)VerticalSlide=Block({},FVector(14,14,100),Steel);
    if(Side)ShoulderBracket=Block({},FVector(34.,14.,14.),Steel);
    Upper=Block({},FVector(100,18,18),Accent);
    Forearm=Block({},FVector(100,12,12),Accent);
    if(!bGlass)DistalLink=Block({},FVector(HandLength,8,8),Steel);
    Elbow=Block({},FVector(24,26,24),Steel);
    Flange=Block({},FVector(12,12,8),Steel);
    Flange->ComponentTags.Add(TEXT("손목 플랜지"));
    Forearm->ComponentTags.Add(TEXT("전완"));
    Upper->ComponentTags.Add(TEXT("상완"));
    DisplayPose(Home());
}
FTransform AFactoryCabinArm::Home() const
{
    if(InitialParkInBase.IsSet())return InitialParkInBase.GetValue()*WorkFrame();
    return FTransform(FVector(0,bGlass||Side>0?420.:-420.,230.))*WorkFrame();
}
void AFactoryCabinArm::GuideForearmThrough(const FVector& WorldCentre,double OpeningSide,bool RaisedShoulder)
{
    UseElbowRoute({});
    bRaisedShoulder=RaisedShoulder;
    ApertureLocal=WorkFrame().InverseTransformPosition(WorldCentre);
    ApertureSide=FMath::Sign(OpeningSide);
}
void AFactoryCabinArm::UseElbowRoute(TArray<FElbowSample> Samples)
{
    ElbowRoute=MoveTemp(Samples);
    SamplesByLeg.Reset();
    for(int32 I=0;I<ElbowRoute.Num();++I)SamplesByLeg.FindOrAdd(ElbowRoute[I].Leg).Add(I);
}
bool AFactoryCabinArm::PlaceLinks(const FVector& C,const FVector& Direction,FVector& A,FVector& B) const
{
    if(C.ContainsNaN())return false;
    // The seat gantry lowers a shoulder slide in the side aisle. The bridge
    // stays at 350 cm; a fixed high shoulder forces the elbow into the roof.
    const double ShoulderZ=bRaisedShoulder?350.:FMath::Clamp(C.Z+140.,200.,350.);
    if(FMath::Abs(ShoulderZ-C.Z)>LinkLength+ProximalLength)return false;
    // Reserve vertical shoulder travel for the measured payload deflection.
    const double MinZ=FMath::Max(-ProximalLength,ShoulderZ-LinkLength+2.-C.Z);
    const double MaxZ=FMath::Min(ProximalLength,ShoulderZ+LinkLength-2.-C.Z);
    if(MinZ>MaxZ)return false;
    const double Dz=FMath::Clamp(ProximalLength*Direction.Z,MinZ,MaxZ);
    const FVector Heading=FVector(Direction.X,Direction.Y,0.).GetSafeNormal(UE_SMALL_NUMBER,FVector(0.,ApertureSide,0.));
    B=C+Heading*FMath::Sqrt(FMath::Max(0.,ProximalLength*ProximalLength-Dz*Dz))+FVector::UpVector*Dz;
    // The shoulder rides the gantry at fixed height. Intersect the reachable
    // circle with the rail rectangle instead of clamping a link's length.
    const double RadiusSq=FMath::Square(LinkLength)-FMath::Square(ShoulderZ-B.Z);
    if(RadiusSq<0.)return false;
    A=FVector(FMath::Clamp(B.X,-310.,310.),0.,ShoulderZ);
    const double DySq=RadiusSq-FMath::Square(A.X-B.X);
    if(DySq<0.)return false;
    A.Y=B.Y+ApertureSide*FMath::Sqrt(DySq);
    if(FMath::Abs(A.Y)<=790.)return true;
    A.Y=FMath::Clamp(A.Y,-790.,790.);
    const double DxSq=RadiusSq-FMath::Square(A.Y-B.Y);
    if(DxSq<0.)return false;
    const double Dx=FMath::Sqrt(DxSq);
    A.X=B.X+Dx<=310.?B.X+Dx:B.X-Dx;
    return FMath::Abs(A.X)<=310.;
}
bool AFactoryCabinArm::Solve(const FTransform& Shoe,FVector& A,FVector& B,FVector& C,FVector* Hand) const
{
    C=WorkFrame().InverseTransformPosition(Shoe.TransformPosition(FVector(0,0,27)));
    const double RailHalfWidth=bGlass?705.:810.,BridgeHeight=bGlass?395.:350.;
    if(ApertureSide!=0. && !bGlass)
    {
        if(!ElbowRoute.IsEmpty())
        {
            const FTransform Local=Shoe.GetRelativeTransform(WorkFrame());
            double Best=TNumericLimits<double>::Max();
            FVector Direction=ElbowRoute[0].Direction;
            FVector Distal=ElbowRoute[0].Distal;
            const auto* Samples=SamplesByLeg.Find(TrackingLeg);
            if(Samples)for(const int32 I:*Samples)
            {
                const auto& Start=ElbowRoute[FMath::Max(0,I-1)];
                const auto& End=ElbowRoute[I];
                // Three non-collinear flange points also distinguish a pure
                // roll about the spindle when its centre is stationary.
                const FVector D=End.Shoe.GetLocation()-Start.Shoe.GetLocation();
                const FVector P=Local.GetLocation()-Start.Shoe.GetLocation();
                const FVector Axis(0,0,27);
                const FVector D2=End.Shoe.TransformPosition(Axis)-Start.Shoe.TransformPosition(Axis);
                const FVector P2=Local.TransformPosition(Axis)-Start.Shoe.TransformPosition(Axis);
                const FVector Rim(12,0,0);
                const FVector D3=End.Shoe.TransformPosition(Rim)-Start.Shoe.TransformPosition(Rim);
                const FVector P3=Local.TransformPosition(Rim)-Start.Shoe.TransformPosition(Rim);
                const double T=FMath::Clamp((P.Dot(D)+P2.Dot(D2)+P3.Dot(D3))/
                    FMath::Max(1.e-8,D.SizeSquared()+D2.SizeSquared()+D3.SizeSquared()),0.,1.);
                const double Error=(P-T*D).SizeSquared()+(P2-T*D2).SizeSquared()+(P3-T*D3).SizeSquared();
                if(Error<Best)
                {
                    Best=Error;
                    Direction=FMath::Lerp(Start.Direction,End.Direction,T).GetSafeNormal();
                    Distal=FMath::Lerp(Start.Distal,End.Distal,T).GetSafeNormal();
                }
            }
            const FVector H=C+Distal*HandLength;
            if(Hand)*Hand=H;
            return Best<TNumericLimits<double>::Max() && PlaceLinks(H,Direction,A,B);
        }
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
        if(Hand)*Hand=C+(B-C).GetSafeNormal()*HandLength;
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
    if(Hand)*Hand=C+(B-C).GetSafeNormal()*HandLength;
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
    FVector A,B,C,H;
    if(!Solve(Pose,A,B,C,&H)){Blocker=TEXT("링크 도달 범위");return false;}
    return CheckLinks(A,B,C,Wrist,Blocker,ProjectedPart,ProjectedPose,nullptr,bGlass?nullptr:&H);
}

bool AFactoryCabinArm::PlanElbow(const FTransform& Shoe,const AActor* Wrist,const AFactoryPhysicsBody& Payload,
    const FTransform& PayloadPose,TArray<FElbowSample>& Samples,FString& Blocker,const FFactorySeatClearance& Scene,int32 Leg,
    const FElbowSample* Hint,bool Limited) const
{
    const FTransform Local=Shoe.GetRelativeTransform(WorkFrame());
    const FVector C=Local.TransformPosition(FVector(0,0,27));
    const FVector ToPortal=ApertureLocal-C;
    const double Across=ToPortal.Y*ApertureSide;
    const FVector Guide=Across>8.?ToPortal.GetSafeNormal():
        (FVector(0,ApertureSide,.45)+Local.GetUnitAxis(EAxis::Z)*.85).GetSafeNormal();
    const FVector Previous=Samples.IsEmpty()?Guide:Samples.Last().Direction;
    const FVector OldTip=Samples.IsEmpty()?Guide:Samples.Last().Distal;
    auto Try=[&](const FVector& Direction,const FVector& Tip)
    {
        if(!Direction.IsUnit() || !Tip.IsUnit())return false;
        FVector A,B;
        const FVector H=C+HandLength*Tip;
        if(Direction.Dot(Tip)<-.50 || !PlaceLinks(H,Direction,A,B) ||
            !CheckLinks(A,B,C,Wrist,Blocker,&Payload,&PayloadPose,&Scene,&H))return false;
        const FElbowSample Sample{Local,Direction,PayloadPose,Leg,Tip};
        if(!Samples.IsEmpty() && !CheckTransition(Samples.Last(),Sample,Scene,Blocker))return false;
        Samples.Add(Sample);
        return true;
    };
    Blocker=TEXT("링크 도달 범위");
    if(Hint && Try(Hint->Direction,Hint->Distal))return true;
    const FVector Forward=(2.*Previous+Guide).GetSafeNormal();
    const FVector Normal=Local.GetUnitAxis(EAxis::Z);
    const FVector FaceGuide=(Guide+Normal).GetSafeNormal();
    const FVector TipCandidates[]={OldTip,(OldTip*2.+FaceGuide).GetSafeNormal(),FaceGuide,Guide,Normal,
        FVector(0,ApertureSide,0),(Normal+FVector::UpVector*.7).GetSafeNormal(),
        (Guide+FVector::UpVector*.7).GetSafeNormal(),(Normal+FVector(-.7,0,0)).GetSafeNormal(),
        FVector(-1.,0.,0.),FVector(1.,0.,0.),FVector(-1.,ApertureSide*.4,0.).GetSafeNormal(),
        FVector(-1.,-ApertureSide*.35,.2).GetSafeNormal(),FVector(1.,ApertureSide*.4,.2).GetSafeNormal()};
    TArray<FVector,TInlineAllocator<16>> Tips;
    const auto Base=WorkFrame();
    for(const FVector& Tip:TipCandidates)
    {
        if(Tip.IsNearlyZero() || Tips.ContainsByPredicate([&](const FVector& V){return V.Dot(Tip)>.9995;}))continue;
        const FVector WorldTip=Base.TransformVectorNoScale(Tip);
        const FTransform Box(WorldTip.Rotation().Quaternion(),Base.TransformPosition(C+Tip*(.5*HandLength)));
        if(!Scene.Blocked(Box,FVector(.5*HandLength,4,4),&PayloadPose,Blocker))Tips.Add(Tip);
    }
    if(Tips.IsEmpty()){Blocker=FString(TEXT("손목 연결 링크 · "))+Blocker;return false;}
    for(const FVector& Tip:Tips)
        if(!Tip.IsNearlyZero() && Try(Forward,Tip))return true;
    if(Limited)
    {
        for(double Angle:{-40.,40.,-75.,75.})
            for(const FVector& Tip:Tips)
                if(Try(Guide.RotateAngleAxis(Angle,FVector::UpVector),Tip))return true;
        return false;
    }
    struct FOption{FVector D;double Score;};
    TArray<FOption,TInlineAllocator<512>> Options;
    auto Add=[&](FVector D)
    {
        Options.Add({D,2.*D.Dot(Previous)+D.Dot(Guide)});
    };
    Add(Previous);Add(Guide);
    for(int Yaw=-100;Yaw<=100;Yaw+=10)
        for(int Pitch=-20;Pitch<=80;Pitch+=5)
        {
            const FVector D=FRotator(Pitch,90.-Yaw,0).Vector();
            Add(FVector(D.X,D.Y*ApertureSide,D.Z));
        }
    Options.Sort([](const FOption& X,const FOption& Y){return X.Score>Y.Score;});
    for(const auto& O:Options)
        for(const FVector& Tip:Tips)
            if(!Tip.IsNearlyZero() && Try(O.D,Tip))return true;
    return false;
}
bool AFactoryCabinArm::CheckLinks(const FVector& A,const FVector& B,const FVector& C,const AActor* Wrist,FString& Blocker,
    const AFactoryPhysicsBody* ProjectedPart,const FTransform* ProjectedPose,const FFactorySeatClearance* Scene,const FVector* Hand) const
{
    FCollisionQueryParams Query(SCENE_QUERY_STAT(CabinArmLinks),false,this);
    Query.AddIgnoredActor(Wrist);
    // The acceptance test below only considers PhysicsBody blockers.
    // Filter overlap-only triggers and optical sensors before narrow phase.
    Query.bIgnoreTouches=true;
    if(ProjectedPart)Query.AddIgnoredActor(ProjectedPart);
    // Seat and glass links repeatedly query the same compound chassis. Use its
    // cooked hull tree to reject clear boxes before the live Chaos overlap.
    struct FCompound
    {
        UPrimitiveComponent* Body;
        FFactorySeatClearance::FBoxQuery Near;
        AFactoryPhysicsBody* Owner;
    };
    TArray<FCompound,TInlineAllocator<32>> Compounds;
    // The seat moves with the gripper. Freeze its compound hull index once
    // per probe and transform only the link boxes into the live rack frame.
    FFactorySeatClearance::FBoxQuery NearPayload;
    if(!Scene && ProjectedPart && ProjectedPose)
    {
        const auto* Setup=ProjectedPart->Body->GetBodySetup();
        if(Setup && Setup->AggGeom.ConvexElems.Num()>=64 &&
            Setup->AggGeom.ConvexElems.Num()==Setup->AggGeom.GetElementCount())
            NearPayload=FFactorySeatClearance::FreezeBoxQuery(Setup,ProjectedPart->Body->GetComponentTransform());
    }
    if(!Scene)
        for(TActorIterator<AFactoryPhysicsBody> It(GetWorld());It;++It)
        {
            auto* Body=It->Body.Get();
            if(*It==Wrist || *It==ProjectedPart || !Body || !Body->IsRegistered() ||
                !Body->IsPhysicsCollisionEnabled() || !Body->IsQueryCollisionEnabled() ||
                Body->GetCollisionResponseToChannel(ECC_PhysicsBody)!=ECR_Block)continue;
            const auto* Setup=Body->GetBodySetup();
            if(!Setup || Setup->AggGeom.ConvexElems.Num()<128 ||
                Setup->AggGeom.ConvexElems.Num()!=Setup->AggGeom.GetElementCount())continue;
            auto Near=FFactorySeatClearance::FreezeBoxQuery(Setup,Body->GetComponentTransform());
            if(!Near)continue;
            Query.AddIgnoredComponent(Body);
            Compounds.Add({Body,MoveTemp(Near),*It});
        }
    auto Clear=[&](FVector Start,FVector End,double Width,const TCHAR* Name)
    {
        if(Side)
        {
            for(double X:{-375.,375.})
            {
                const FBox Column(FVector(X-9.,Side*900.-9.,-10.),FVector(X+9.,Side*900.+9.,625.));
                const auto Envelope=Column.ExpandBy(Width*.71);
                if(Envelope.IsInsideOrOn(Start)||FMath::LineBoxIntersection(Envelope,Start,End,End-Start))
                {Blocker=FString(Name)+TEXT(" · 좌석 레일 지주");return false;}
            }
        }
        Start=WorkFrame().TransformPosition(Start);
        End=WorkFrame().TransformPosition(End);
        const FVector Delta=End-Start;
        const FTransform LinkWorld(Delta.Rotation().Quaternion(),(Start+End)*.5);
        if(Side)
        {
            if(!bPeersCaptured)
            {
                for(TActorIterator<AFactoryCabinArm> It(GetWorld());It;++It)
                    if(*It!=this && It->GetOwner()==GetOwner())Peers.Add(*It);
                bPeersCaptured=true;
            }
            const FVector Extent=FVector(Delta.Size(),Width,Width)*.5;
            const auto Bounds=FBox(-Extent,Extent).TransformBy(LinkWorld);
            for(const auto& Peer:Peers)if(Peer.IsValid())
                for(auto* Mesh:{Peer->Upper.Get(),Peer->Forearm.Get(),Peer->DistalLink.Get(),Peer->VerticalSlide.Get(),Peer->Carriage.Get()})
                    if(IsValid(Mesh) && Mesh->IsVisible() && Bounds.Intersect(Mesh->Bounds.GetBox()) &&
                        Mesh->OverlapComponent(LinkWorld.GetLocation(),LinkWorld.GetRotation(),FCollisionShape::MakeBox(Extent)))
                    {Blocker=FString(Name)+TEXT(" · ")+Peer->ItemId;return false;}
        }
        if(Scene)
        {
            if(!Scene->LinkBlocked(LinkWorld,FVector(Delta.Size(),Width,Width)*.5,ProjectedPose,Blocker))return true;
            Blocker=FString(Name)+TEXT(" · ")+Blocker;
            return false;
        }
        const auto Shape=FCollisionShape::MakeBox(FVector(Delta.Size(),Width,Width)*.5);
        if(ProjectedPart && ProjectedPose)
        {
            // Query the real cooked workpiece in its current rack frame using
            // the link pose relative to the proposed carried/installed pose.
            const FTransform AtRack=LinkWorld.GetRelativeTransform(*ProjectedPose)*ProjectedPart->VisualPose();
            if((!NearPayload || NearPayload(AtRack,Shape.GetBox()+FVector(1.))) &&
                ProjectedPart->Body->OverlapComponent(AtRack.GetLocation(),AtRack.GetRotation(),Shape))
            {Blocker=FString(Name)+TEXT(" · ")+ProjectedPart->PartId;return false;}
        }
        const FVector Extent=Shape.GetBox();
        for(const auto& Item:Compounds)
        {
            if(Item.Near(LinkWorld,Extent+FVector(1.)) &&
                Item.Body->OverlapComponent(LinkWorld.GetLocation(),LinkWorld.GetRotation(),Shape))
            {
                Blocker=FString(Name)+TEXT(" · ")+Item.Owner->PartId;return false;
            }
        }
        TArray<FOverlapResult> Hits;
        GetWorld()->OverlapMultiByChannel(Hits,LinkWorld.GetLocation(),LinkWorld.GetRotation(),
            ECC_PhysicsBody,Shape,Query);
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
    if(Hand && !Clear(*Hand,C,8.,TEXT("손목 연결 링크")))return false;
    if(!bGlass && (Side || A.Z<349.9))
    {
        const FVector Foot=SlideFoot(A,B);
        const FVector AxisEnd(Foot.X,Foot.Y,Side?615.:350.);
        if(Side && Hand)
        {
            FVector P,Q;
            FMath::SegmentDistToSegmentSafe(Foot,AxisEnd,B,*Hand,P,Q);
            if(FVector::DistSquared(P,Q)<FMath::Square(13.)){Blocker=TEXT("전완 · 좌석 승강축");return false;}
        }
        if(!Clear(Foot,AxisEnd,14.,TEXT("갠트리 승강축")))return false;
    }
    return Clear(B,Hand?*Hand:C,12.,TEXT("전완")) && Clear(A,B,18.,TEXT("상완"));
}

bool AFactoryCabinArm::CheckTransition(const FElbowSample& From,const FElbowSample& To,
    const FFactorySeatClearance& Scene,FString& Blocker) const
{
    const FVector C0=From.Shoe.TransformPosition(FVector(0,0,27)),C1=To.Shoe.TransformPosition(FVector(0,0,27));
    const FVector H0=C0+HandLength*From.Distal,H1=C1+HandLength*To.Distal;
    FVector A0,B0,A1,B1;
    if(!PlaceLinks(H0,From.Direction,A0,B0)||!PlaceLinks(H1,To.Direction,A1,B1))return false;
    const double Distance=FMath::Max(FVector::Dist(H0,H1),FMath::Max3(FVector::Dist(A0,A1),FVector::Dist(B0,B1),FVector::Dist(C0,C1)));
    const int32 Steps=FMath::Max(1,FMath::CeilToInt(Distance/2.));
    for(int32 I=1;I<Steps;++I)
    {
        const double T=double(I)/Steps;
        FTransform Shoe,Load;Shoe.Blend(From.Shoe,To.Shoe,T);Load.Blend(From.Payload,To.Payload,T);
        const FVector C=Shoe.TransformPosition(FVector(0,0,27));
        const FVector Direction=FMath::Lerp(From.Direction,To.Direction,T).GetSafeNormal();
        const FVector Tip=FMath::Lerp(From.Distal,To.Distal,T).GetSafeNormal();
        if(!Direction.IsUnit() || !Tip.IsUnit()){Blocker=TEXT("링크 방향 불연속");return false;}
        const FVector H=C+HandLength*Tip;
        FVector A,B;
        if(Tip.Dot(Direction)<-.5 || Direction.IsNearlyZero() || Tip.IsNearlyZero() ||
            !PlaceLinks(H,Direction,A,B) || !CheckLinks(A,B,C,nullptr,Blocker,nullptr,&Load,&Scene,&H))return false;
    }
    return true;
}

bool AFactoryCabinArm::ValidateRoute(const TArray<FElbowSample>& Samples,const FFactorySeatClearance& Scene,FString& Obstacle) const
{
    if(Samples.IsEmpty())return false;
    const FElbowSample* Previous=nullptr;
    for(const FElbowSample& S:Samples)
    {
        if(!S.Direction.IsUnit() || !S.Distal.IsUnit()){Obstacle=TEXT("저장된 링크 방향 누락");return false;}
        if(Previous && !CheckTransition(*Previous,S,Scene,Obstacle))return false;
        Previous=&S;
        const FVector C=S.Shoe.TransformPosition(FVector(0,0,27));
        FVector A,B;
        const FVector H=C+HandLength*S.Distal;
        if(!PlaceLinks(H,S.Direction,A,B) || !CheckLinks(A,B,C,nullptr,Obstacle,nullptr,&S.Payload,&Scene,&H))return false;
    }
    return true;
}
FVector AFactoryCabinArm::SlideFoot(const FVector& A,const FVector& B) const
{
    // Offset the prismatic spindle behind the shoulder joint, away from the upper arm.
    return Side?A+(A-B).GetSafeNormal2D(UE_SMALL_NUMBER,FVector(0.,Side,0.))*32.:A;
}
bool AFactoryCabinArm::NearMovingLinks2D(const FVector& Person) const
{
    for(const auto* Link:{Upper.Get(),Forearm.Get(),DistalLink.Get(),Flange.Get()})
        if(Link && FVector::DistSquared2D(Person,Link->GetComponentLocation())<FMath::Square(100.))return true;
    return false;
}

void AFactoryCabinArm::DisplayPose(const FTransform& Pose)
{
    FVector A,B,C,H;
    if(!Solve(Pose,A,B,C,&H))return;
    const double RailZ=Side?615.:(bGlass?395.:350.);
    const auto Foot=SlideFoot(A,B);
    // The travelling cantilever connects the outboard track directly to the carriage.
    if(Side)Link(Bridge,FVector(Foot.X,Side*900.,RailZ+10.),FVector(Foot.X,Foot.Y,RailZ+10.),20.);
    else Bridge->SetRelativeLocation(FVector(A.X,0,RailZ+10.));
    Carriage->SetRelativeLocation(FVector(Foot.X,Foot.Y,RailZ));
    if(ShoulderBracket)Link(ShoulderBracket,Foot,A,14.);
    if(VerticalSlide)
    {
        VerticalSlide->SetVisibility(A.Z<RailZ-.1);
        if(VerticalSlide->IsVisible())Link(VerticalSlide,Foot,FVector(Foot.X,Foot.Y,RailZ),14.);
    }
    Link(Upper,A,B,18.);
    Link(Forearm,B,bGlass?C:H,12.);
    if(DistalLink)Link(DistalLink,H,C,8.);
    Elbow->SetRelativeLocation(B);
    Flange->SetWorldLocationAndRotation(WorkFrame().TransformPosition(C),Pose.GetRotation());
    WristCamera->SetMount(Pose);
}

// Included in the module station so planning and execution use the same
// physical pad, rear-door corridor, articulated arm and withdrawal checks.
namespace
{
struct FIngressPose
{
    FTransform Pose;
    int32 Seed;
    double Gap;
};

bool RackWristClear(const FFactorySeatClearance& Scene,const FTransform& Rack,const FTransform& Start,
    const FTransform& Stand,double TravelZ,FString& Obstacle)
{
    auto Above=[&](FTransform P){P.AddToTranslation(FVector::UpVector*FMath::Max(0.,TravelZ-P.GetLocation().Z));return P;};
    FTransform From=Start;
    for(const auto& To:{Above(Start),Above(Stand),Stand})
    {
        TArray<FVector2D,TInlineAllocator<20>> Spans{{0.,1.}};
        while(!Spans.IsEmpty())
        {
            const auto Range=Spans.Pop(EAllowShrinking::No);
            FTransform A,B,Mid;
            A.Blend(From,To,Range.X);B.Blend(From,To,Range.Y);Mid.Blend(From,To,.5*(Range.X+Range.Y));
            const double Angle=FMath::Max(A.GetRotation().AngularDistance(Mid.GetRotation()),B.GetRotation().AngularDistance(Mid.GetRotation()));
            const double Margin=.5*FVector::Dist(A.GetLocation(),B.GetLocation())+58.*FMath::Sin(.5*Angle);
            auto Hit=[&](double Inflate)
            {
                auto Section=[&](double Axial,double Radius,double Half)
                {
                    return SeatCylinderIntersects(Radius,Half,[&](double Offset,FVector Extent)
                    {
                        const FTransform Box(Mid.GetRotation(),Mid.TransformPosition(FVector(Offset,0,Axial)));
                        return Scene.Blocked(Box,Extent+FVector(Inflate),&Rack,Obstacle);
                    });
                };
                return Section(0.,6.,1.) || Section(14.,3.,13.);
            };
            if(!Hit(Margin))continue;
            if(Margin<=.05 || Hit(0.))return false;
            const double Half=.5*(Range.X+Range.Y);
            Spans.Emplace(Range.X,Half);Spans.Emplace(Half,Range.Y);
        }
        From=To;
    }
    return true;
}

bool PlanFrontIngress(FFactoryChaosPart& Part,const AFactoryPhysicsBody& Vehicle,AFactoryCabinArm& Arm,
    const AFactoryPhysicsBody* Wrist,const FStoredSeatProgram& Seed,const TArray<FVector>& RejectedPads,FTransform& Face,
    TArray<FTransform>& Ingress,TArray<FTransform>& Exit,FString& Why)
{
    auto& Body=*Part.Rigid.Get();
    const auto Car=Vehicle.VisualPose(),Rack=Body.VisualPose(),Mount=Part.MountInVehicle*Car;
    const FVector Centre=Body.ShapeInVisual.GetLocation();
    const double Radius=FMath::Max(1.,Body.Body->GetUnscaledBoxExtent().Size());
    const FFactorySeatClearance Scene(Body,Wrist,Mount);
    const int32 Dock=Seed.Ingress.Num()-3;
    if(Dock<3)return false;
    // Protect the three original rail alignment targets. End the transfer
    // just outside the controller's 10 cm docking region, with 2 cm to brake.
    FTransform Before=Seed.Ingress[Dock-1];
    const FVector Mounted=Part.MountInVehicle.TransformPosition(Centre);
    if(FVector::Dist(Before.TransformPosition(Centre),Mounted)>12. &&
        FVector::Dist(Seed.Ingress[Dock].TransformPosition(Centre),Mounted)<12.)
    {
        double Outside=0.,Inside=1.;
        for(int32 I=0;I<16;++I)
        {
            const double Mid=.5*(Inside+Outside);
            const auto P=BlendAtCenter(Before,Seed.Ingress[Dock],Centre,Mid);
            if(FVector::Dist(P.TransformPosition(Centre),Mounted)>12.)Outside=Mid;else Inside=Mid;
        }
        Before=BlendAtCenter(Before,Seed.Ingress[Dock],Centre,Outside);
    }
    FTransform DockFrom=Before*Car;
    for(int32 I=Dock;I<=Seed.Ingress.Num();++I)
    {
        const FTransform To=I<Seed.Ingress.Num()?Seed.Ingress[I]*Car:Mount;
        if(!Scene.HasTransitGap(DockFrom,To,Centre,0.,Why))
        {Why=TEXT("레일 최종 진입 간섭 · ")+Why;return false;}
        DockFrom=To;
    }
    TArray<FIngressPose> Nodes;
    TArray<int32> Layers;
    const FQuat Supplied=Rack.GetRelativeTransform(Car).GetRotation();
    auto Add=[&](int32 Layer,int32 Hint,FTransform P,FQuat Q)
    {
        const FVector C=P.TransformPosition(Centre);
        P.SetRotation(Q);P.SetTranslation(C-P.TransformVector(Centre));
        for(int32 I=Nodes.Num()-1;I>=0 && Layers[I]==Layer;--I)
            if(P.Equals(Nodes[I].Pose,.0001))return;
        FString Hit;
        const auto World=P*Car;
        double Clearance=0.;
        for(double G:{8.,4.,2.,1.2,.8})
            if(Scene.HasTransitGap(World,World,Centre,G,Hit)){Clearance=G;break;}
        if(Clearance>0.){Nodes.Add({P,Hint,Clearance});Layers.Add(Layer);}
    };
    Add(0,0,Seed.Ingress[0],Supplied);
    if(Nodes.IsEmpty()){Why=TEXT("공급 자세가 개구부 바깥 대기점과 간섭");return false;}
    const FTransform Lift=Translated(Rack,FVector::UpVector*16.);
    if(!Scene.HasTransitGap(Rack,Lift,Centre,.8,Why) || !Scene.HasTransitGap(Lift,Nodes[0].Pose*Car,Centre,.8,Why))
    {Why=TEXT("공급대에서 개구부까지 좌석 간섭 · ")+Why;return false;}
    for(int32 I=1;I<Dock;++I)
    {
        const auto& P=Seed.Ingress[I];
        Add(I,I,P,P.GetRotation());
        Add(I,I,P,Supplied);
        Add(I,I,P,Part.MountInVehicle.GetRotation());
        if(I+1<Dock)Add(I,I,P,Seed.Ingress[I+1].GetRotation());
    }
    Add(Dock,Dock-1,Before,Before.GetRotation());
    if(Layers.Last()!=Dock){Why=TEXT("장착 전 접근점의 연속 간극 부족");return false;}

    // Constrain the crossing to the rear opening used by this recipe even
    // when a direct chord to the front opening would also be collision free.
    const double Side=SeatSide(Part.Id),PortalY=Mounted.Y+Side*54.;
    const FVector Opening=Mounted+FVector(-74.,Side*54.,12.);
    auto ThroughRear=[&](const FVector& A,const FVector& B)
    {
        if((A.Y-PortalY)*(B.Y-PortalY)>0. || FMath::Abs(B.Y-A.Y)<.0001)return true;
        const FVector Crossing=FMath::Lerp(A,B,(PortalY-A.Y)/(B.Y-A.Y));
        return FMath::Abs(Crossing.X-Opening.X)<26. && FMath::Abs(Crossing.Z-Opening.Z)<30.;
    };
    auto Time=[&](int32 I,int32 J,double Gap)
    {
        const auto& A=Nodes[I].Pose;const auto& B=Nodes[J].Pose;
        const FVector AC=A.TransformPosition(Centre),BC=B.TransformPosition(Centre);
        if(!ThroughRear(AC,BC))return -1.;
        const double Turn=A.GetRotation().AngularDistance(B.GetRotation());
        const double Distance=FVector::Dist(AC,BC);
        const bool NarrowTurn=Gap<=2. && Turn>FMath::DegreesToRadians(2.) && Radius*Turn>Gap;
        const double Speed=NarrowTurn?7.:FMath::Min(52.,FMath::Sqrt(110.*Gap));
        const double Roll=NarrowTurn?FMath::DegreesToRadians(2.5):FMath::Min(FMath::DegreesToRadians(18.),.65*.85*Gap/(Radius*.44));
        return .18+FMath::Max(Distance/Speed,Turn/Roll);
    };
    const auto Taught=Seed.Grip*Rack;
    TArray<FTransform> Pads;
    const FTransform Start=Wrist?Wrist->Body->GetComponentTransform():Arm.Home();
    FString RackObstacle;
    const FVector Normal=Taught.GetUnitAxis(EAxis::Z);
    for(const auto D:{FVector2D(0,0),FVector2D(3,0),FVector2D(-3,0),FVector2D(0,3),FVector2D(0,-3)})
    {
        FTransform P=Taught;
        if(!D.IsNearlyZero())
        {
            const FVector At=Taught.TransformPosition(FVector(D.X,D.Y,0.));
            FHitResult Hit;
            if(!Body.Body->LineTraceComponent(Hit,At+Normal*5.,At-Normal*5.,FCollisionQueryParams()) ||
                Hit.ImpactNormal.Dot(Normal)<.85)continue;
            P.SetLocation(Hit.ImpactPoint);
            P.SetRotation((FQuat::FindBetweenNormals(Normal,Hit.ImpactNormal)*P.GetRotation()).GetNormalized());
        }
        const auto Reading=ProbeShoe(Body,P,true);
        const FVector Local=Rack.InverseTransformPosition(P.GetLocation());
        if(RejectedPads.ContainsByPredicate([&](const FVector& Other){return FVector::DistSquared(Other,Local)<4.;}))continue;
        if(Reading.Near<3 || Reading.Quadrants<2 || Reading.Highest>1.2)continue;
        const FTransform Stand=FTransform(FVector(0,0,13))*P;
        if(RackWristClear(Scene,Rack,Start,Stand,SeatTransferHeight(Vehicle,Body,Start,Stand),RackObstacle))Pads.Add(P);
    }
    Part.SeatGripCandidates=Pads.Num();
    if(Pads.IsEmpty())
    {
        Why=RackObstacle.IsEmpty()?TEXT("공급 자세에서 물리 접촉 패드 후보 없음"):
            TEXT("공급 대기점까지의 빈 손목 · 간섭 형상 ")+RackObstacle;
        return false;
    }
    const FVector LocalCOM=Rack.InverseTransformPosition(Body.Body->GetCenterOfMass());
    const double Weight=Body.MassKg*FMath::Abs(Body.GetWorld()->GetGravityZ())*.01;
    const double Capacity=Part.Settings.GripN*Part.Settings.Friction;
    if(Weight>.8*Capacity){Why=TEXT("좌석 중량이 파지력 여유를 초과");return false;}
    TMap<int32,double> Verified;
    TSet<int32> BlockedLinks;
    TArray<int32> Path;
    const int32 N=Nodes.Num();
    auto Price=[&](int32 I,int32 J)
    {
        const int32 Key=I*N+J;
        if(BlockedLinks.Contains(Key))return -1.;
        if(const auto* V=Verified.Find(Key))return *V;
        const double Upper=FMath::Min(Nodes[I].Gap,Nodes[J].Gap);
        // Crossing the narrow-turn threshold switches servo profiles.
        // Either profile can be faster, so keep the lower admissible bound.
        return FMath::Min(Time(I,J,Upper),Time(I,J,FMath::Min(Upper,2.)));
    };
    auto Check=[&](int32 I,int32 J)
    {
        const int32 Key=I*N+J;
        if(const auto* V=Verified.Find(Key))return *V;
        const auto A=Nodes[I].Pose*Car,B=Nodes[J].Pose*Car;
        const double Upper=FMath::Min(Nodes[I].Gap,Nodes[J].Gap);
        double Seconds=-1.;
        for(double G:{8.,4.,2.,1.2,.8})
            if(G<=Upper && Scene.HasTransitGap(A,B,Centre,G,Why))
            {
                // A long shortcut that rolls the load as it enters a narrow section
                // spends the available clearance at the outside edge before it can brake.
                const double EdgeTurn=Radius*A.GetRotation().AngularDistance(B.GetRotation());
                const double Travel=FVector::Dist(A.TransformPosition(Centre),B.TransformPosition(Centre));
                if(Layers[J]>Layers[I]+1 && G<=2. && EdgeTurn>G && Travel>6.*G)break;
                Seconds=Time(I,J,G);break;
            }
        Verified.Add(Key,Seconds);++Part.SeatEdgeChecks;
        return Seconds;
    };
    for(int32 Attempt=0;Attempt<24;++Attempt)
    {
        int32 Checks;double Seconds;
        if(!FactoryAssemblyPathPlanner::ConnectLayers(Layers,Price,Check,3500,Path,Seconds,Checks))break;
        TArray<FTransform> Route;
        TArray<AFactoryCabinArm::FElbowSample> Hints;
        Hints.SetNum(Path.Num()+4);
        auto Append=[&](const FTransform& Pose,int32 Index)
        {
            const int32 K=Route.Add(Pose);
            for(const auto& S:Seed.Samples)if(S.Leg==100+Index)Hints[K]=S;
        };
        for(int32 Node:Path)Append(Nodes[Node].Pose,Nodes[Node].Seed);
        for(int32 I=Dock;I<Seed.Ingress.Num();++I)Append(Seed.Ingress[I],I);
        // The seated pose is a separate IK leg after the last ingress pose.
        for(const auto& S:Seed.Samples)
            if(S.Leg==100+Seed.Ingress.Num())Hints[Route.Num()]=S;
        int32 Blocked=INDEX_NONE;
        TArray<AFactoryCabinArm::FElbowSample> BestLinks;
        double Best=TNumericLimits<double>::Max();
        for(const auto& Candidate:Pads)
        {
            const auto Grip=Candidate.GetRelativeTransform(Rack);
            double Moment=0.;
            for(const auto& P:Route)
            {
                const FVector ArmCm=(P*Car).TransformVectorNoScale(LocalCOM-Grip.GetLocation());
                Moment=FMath::Max(Moment,.01*Weight*ArmCm.Size2D());
            }
            if(Moment>.8*Capacity*.20)continue;
            FSeatObstruction Hit;
            TArray<FTransform> Retreat;
            if(!SeatWristClears(Body,Vehicle,Mount,Candidate,Wrist,Arm,Why,Hit,Scene,Retreat,Route,Hints))
            {
                if(Path.IsValidIndex(Hit.Segment) && Hit.Segment>0)Blocked=Hit.Segment;
                continue;
            }
            const auto& Links=Arm.GetElbowRoute();
            double EmptyCm=0.,LinkTurn=0.;
            for(int32 I=1;I<Links.Num();++I)
            {
                if(Links[I].Leg==0 || Links[I].Leg>=1000 || Links[I].Leg==4)
                    EmptyCm+=FVector::Dist(Links[I-1].Shoe.GetLocation(),Links[I].Shoe.GetLocation());
                LinkTurn+=FMath::Acos(FMath::Clamp(Links[I-1].Direction.Dot(Links[I].Direction),-1.,1.));
            }
            const double Score=Seconds+EmptyCm/35.+LinkTurn/.8;
            if(Score<Best){Best=Score;Face=Candidate;BestLinks=Links;Exit=MoveTemp(Retreat);}
        }
        if(!BestLinks.IsEmpty())
        {
            Arm.UseElbowRoute(MoveTemp(BestLinks));Ingress=MoveTemp(Route);
            Part.SeatRouteEstimate=Seconds;Part.SeatPlannedPoses=Ingress.Num();
            UE_LOG(LogTemp,Display,TEXT("SEAT_REVERSE_PLANNER_SELECTED %s seed=%d poses=%d pads=%d edges=%d attempt=%d score_s=%.2f face=%s"),
                *Part.Id,Seed.Ingress.Num(),Ingress.Num(),Pads.Num(),Part.SeatEdgeChecks,Attempt+1,Seconds,
                *Face.GetRelativeTransform(Rack).GetLocation().ToCompactString());
            for(int32 I=0;I<Ingress.Num();++I)
                UE_LOG(LogTemp,Display,TEXT("SEAT_PLANNED_POSE index=%d centre_from_mount_cm=%s rotation=%s"),
                    I,*(Ingress[I].TransformPosition(Centre)-Mounted).ToCompactString(),*Ingress[I].Rotator().ToCompactString());
            return true;
        }
        UE_LOG(LogTemp,Display,TEXT("SEAT_REVERSE_PLANNER_REJECT attempt=%d poses=%d segment=%d cause=%s"),
            Attempt+1,Route.Num(),Blocked,*Why);
        if(Blocked==INDEX_NONE)break;
        BlockedLinks.Add(Path[Blocked-1]*N+Path[Blocked]);
    }
    if(Why.IsEmpty())Why=TEXT("제한된 후보 중 파지부터 퇴피까지 연결되는 경로 없음");
    return false;
}
}

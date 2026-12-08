// The glazing bridge carries a vacuum wrist. Search in its own workspace and
// retain the taught normal approach at the glass frame for final insertion.
namespace
{
bool PlanGlassTransfer(const AFactoryCabinArm& Arm,const AFactoryPhysicsBody& Wrist,const AFactoryPhysicsBody& Pane,
    const FTransform& Start,const FTransform& Entry,const FTransform& Mount,const FTransform& ToolInPart,
    const FTransform& Car,TArray<FTransform>& InVehicle,FString& Obstacle,const FFactoryCycleProgram* Verified,int32& Replays)
{
    const FFactorySeatClearance Scene(Pane,&Wrist,Mount);
    const FVector Centre=Pane.ShapeInVisual.GetLocation();
    const FVector RackCentre=Start.TransformPosition(Centre),PortCentre=Entry.TransformPosition(Centre);
    const FVector Side=FVector::CrossProduct(FVector::UpVector,PortCentre-RackCentre).GetSafeNormal();
    TArray<FTransform> Nodes{ToolInPart*Start};
    TArray<int32> Layers{0};
    for(int32 Layer=1;Layer<=2;++Layer)
    {
        const FTransform Nominal=BlendAtCenter(Start,Entry,Centre,Layer/3.);
        for(double Rise:{0.,30.,65.})
            for(double Offset:{0.,-35.,35.})
            {
                Nodes.Add(ToolInPart*Translated(Nominal,FVector::UpVector*Rise+Side*Offset));
                Layers.Add(Layer);
            }
    }
    Nodes.Add(ToolInPart*Entry);
    Layers.Add(3);

    const FTransform PartInTool=ToolInPart.Inverse();
    const double Radius=Pane.Body->Bounds.SphereRadius+FVector::Distance(ToolInPart.GetLocation(),Centre);
    auto Length=[&](int32 I,int32 J)
    {
        return FVector::Distance(Nodes[I].GetLocation(),Nodes[J].GetLocation())+
            Radius*Nodes[I].GetRotation().AngularDistance(Nodes[J].GetRotation());
    };
    auto Check=[&](int32 I,int32 J)
    {
        const double Travel=Length(I,J);
        const int32 Steps=FMath::Max(1,FMath::CeilToInt(Travel/3.));
        FTransform Previous=PartInTool*Nodes[I];
        for(int32 K=0;K<=Steps;++K)
        {
            FTransform Shoe;
            Shoe.Blend(Nodes[I],Nodes[J],double(K)/Steps);
            const FTransform Load=PartInTool*Shoe;
            if(K && !Scene.HasTransitGap(Previous,Load,Centre,.25,Obstacle))return -1.;
            if(!Arm.LoadPathClear(Shoe,&Wrist,Obstacle,&Pane,&Load))return -1.;
            // The shoe is allowed to touch its own pane. The spindle and the
            // camera housing must clear both the pane and all other bodies.
            auto CylinderHits=[&](double Axial,double R,double Half,const FTransform* Payload)
            {
                return SeatCylinderIntersects(R,Half,[&](double Mid,FVector Extent)
                {
                    return Scene.Blocked(FTransform(FVector(Mid,0,Axial))*Shoe,Extent,Payload,Obstacle);
                });
            };
            if(CylinderHits(0.,6.,1.,nullptr) || CylinderHits(14.,3.,13.,&Load))return -1.;
            const double CameraRadius=50.*Arm.WristCamera->GetRelativeScale3D().GetAbsMax();
            if(Scene.Blocked(FTransform(Arm.WristCamera->LensInWristCm)*Shoe,FVector(CameraRadius),&Load,Obstacle))return -1.;
            Previous=Load;
        }
        return Travel;
    };
    if(Verified && !Verified->GlassInVehicle.IsEmpty() &&
        (Verified->GlassInVehicle.Last()*Car).Equals(Entry,.02))
    {
        // Check only the winning transfer against the new panel, gripper and neighbours.
        int32 From=0;
        const int32 Original=Nodes.Num();
        bool Clear=true;
        for(const auto& Relative:Verified->GlassInVehicle)
        {
            const int32 To=Nodes.Add(ToolInPart*(Relative*Car));
            if(Check(From,To)<0.){Clear=false;break;}
            From=To;
        }
        Nodes.SetNum(Original);
        if(Clear){InVehicle=Verified->GlassInVehicle;++Replays;return true;}
    }
    TArray<int32> Path;
    double Cost=0.;
    int32 Checks=0;
    if(!FactoryAssemblyPathPlanner::ConnectLayers(Layers,Length,Check,120,Path,Cost,Checks))
    {
        if(Obstacle.IsEmpty())Obstacle=TEXT("갠트리 도달 범위 또는 이송 후보 연결 불가");
        return false;
    }
    for(int32 K=1;K<Path.Num();++K)
        InVehicle.Add((PartInTool*Nodes[Path[K]]).GetRelativeTransform(Car));
    return !InVehicle.IsEmpty();
}
}

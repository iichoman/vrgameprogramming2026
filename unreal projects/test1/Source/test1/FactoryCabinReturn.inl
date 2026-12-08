namespace
{
// Return with the empty shoe. The installed workpiece is now an obstacle.
bool PlanCabinHome(AFactoryCabinArm& Arm,const AFactoryPhysicsBody* Tool,const AFactoryPhysicsBody& Part,
    const FTransform& Mounted,const FTransform& Start,double CorridorHeight,TArray<FTransform>& Path,FString& Obstacle,
    const FFactoryCycleProgram* Previous,bool& Reused)
{
    const FFactorySeatClearance Scene(Part,Tool,Mounted);
    const FTransform Home=Arm.Home();
    const double Top=FMath::Max3(CorridorHeight,Home.GetLocation().Z,Start.GetLocation().Z);
    auto Above=[](FTransform P,double Height){auto V=P.GetLocation();V.Z=Height;P.SetLocation(V);return P;};
    auto Clear=[&](const FTransform& From,const FTransform& To)
    {
        const double Distance=FVector::Dist(From.GetLocation(),To.GetLocation())+
            27.*From.GetRotation().AngularDistance(To.GetRotation());
        const int32 Steps=FMath::Max(1,FMath::CeilToInt(Distance/2.));
        for(int32 I=0;I<=Steps;++I)
        {
            FTransform Shoe;Shoe.Blend(From,To,double(I)/Steps);
            if(!Arm.LoadPathClear(Shoe,Tool,Obstacle,&Part,&Mounted))return false;
            if(Scene.Blocked(Shoe,FVector(6.,6.,1.),&Mounted,Obstacle) ||
                Scene.Blocked(FTransform(FVector(0,0,14))*Shoe,FVector(3.,3.,13.),&Mounted,Obstacle) ||
                Scene.Blocked(FTransform(Arm.WristCamera->LensInWristCm)*Shoe,
                    FVector(50.*Arm.WristCamera->GetRelativeScale3D().GetAbsMax()),&Mounted,Obstacle))return false;
        }
        return true;
    };
    Arm.SetTrackingLeg(4);
    Reused=false;
    if(Previous && !Previous->HomeInBase.IsEmpty())
    {
        const FTransform Base=Arm.GetActorTransform();
        FTransform From=Start;
        TArray<FTransform> Trial;
        for(const auto& Local:Previous->HomeInBase)
        {
            const FTransform To=Local*Base;
            if(!Clear(From,To))break;
            Trial.Add(To);From=To;
        }
        if(Trial.Num()==Previous->HomeInBase.Num() && Trial.Last().Equals(Home,.01))
        {Path=MoveTemp(Trial);Reused=true;return true;}
    }
    for(double Rise:{0.,20.,-1.})
    {
        TArray<FTransform> Trial;
        if(Rise>=0.){Trial.Add(Above(Start,Top+Rise));Trial.Add(Above(Home,Top+Rise));}
        Trial.Add(Home);
        FTransform From=Start;
        bool Valid=true;
        for(const auto& To:Trial){if(!Clear(From,To)){Valid=false;break;}From=To;}
        if(Valid){Path=MoveTemp(Trial);return true;}
    }
    return false;
}
}

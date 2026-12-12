#pragma once
#include "RobotMotionPlanner.h"
#include "FactoryTransportGrip.h"

/** A continuous reference sampled by the PID; knots are not stop commands. */
struct FRobotMotionTrajectory
{
    TArray<TArray<double>> Samples;
    FTransform StartTCP,GoalTCP;
    bool bLinear=false;
    bool bMeasuredRetreat=false;
    bool bOpenWithdrawalEnd=false;
    bool bAssemblyPath=false;
    double Duration=0;

    bool bCruiseProfile=false;
    bool bSmoothStroke=false;
    static constexpr double RampFraction=.28;
    // Retain every linear IK knot. A cubic speed ramp has continuous
    // acceleration at the ends and at cruise. Limit the joint-rate change
    // across adjacent slopes over one controller update as well.
    bool RetimeDoorStroke(const TArray<FRobotJointDefinition>& Joints,double PeakCmS)
    {
        const int32 N=Samples.Num()-1;
        const double Stroke=FVector::Dist(StartTCP.GetLocation(),GoalTCP.GetLocation());
        if(!bLinear || N<2 || Joints.Num()!=6 || !(PeakCmS>0.) || Stroke<15.)return false;
        constexpr double Peak=1./(1.-RampFraction);
        constexpr double RampAcceleration=1.5*Peak/RampFraction;
        // Keep acceleration of the straight stroke below 0.08 m/s^2.
        double Seconds=FMath::Max(Peak*Stroke/PeakCmS,FMath::Sqrt(RampAcceleration*Stroke/8.));
        for(int32 K=0;K<N;++K)
        {
            if(Samples[K].Num()!=6 || Samples[K+1].Num()!=6)return false;
            for(int32 J=0;J<6;++J)
            {
                const double V=Joints[J].MaxVelocityRadians,A=Joints[J].MaxAccelerationRadians;
                if(!(V>0.) || !(A>0.))return false;
                const double Slope=N*FMath::Abs(Samples[K+1][J]-Samples[K][J]);
                const double Bend=K?N*FMath::Abs(Samples[K+1][J]-2.*Samples[K][J]+Samples[K-1][J]):0.;
                const double Jump=Peak*Bend*120.;
                const double AccelTime=(Jump+FMath::Sqrt(Jump*Jump+4.*A*RampAcceleration*Slope))/(2.*A);
                Seconds=FMath::Max3(Seconds,Peak*Slope/V,AccelTime);
            }
        }
        if(!FMath::IsFinite(Seconds) || Seconds>=Duration)return false;
        Duration=Seconds;bCruiseProfile=false;bSmoothStroke=true;
        return true;
    }

    // A single joint-space edge has no corner. Ramp for a quarter of the move,
    // cruise at constant joint velocity, then brake symmetrically.
    bool SetCruiseDuration(const TArray<FRobotJointDefinition>& Joints)
    {
        if(bLinear || Samples.Num()!=2 || Joints.Num()!=6 || Samples[0].Num()!=6 || Samples[1].Num()!=6)return false;
        double Seconds=.25;
        for(int32 I=0;I<6;++I)
        {
            if(!(Joints[I].MaxVelocityRadians>0. && Joints[I].MaxAccelerationRadians>0.))return false;
            const double Travel=FMath::Abs(Samples[1][I]-Samples[0][I]);
            Seconds=FMath::Max(Seconds,(4./3.)*Travel/Joints[I].MaxVelocityRadians);
            Seconds=FMath::Max(Seconds,FMath::Sqrt((16./3.)*Travel/Joints[I].MaxAccelerationRadians));
        }
        if(!FMath::IsFinite(Seconds) || Seconds>=Duration)return false;
        Duration=Seconds;bCruiseProfile=true;return true;
    }

    void SetDuration(const TArray<FRobotJointDefinition>& Joints,double LinearPeakCmS=10.)
    {
        bSmoothStroke=bCruiseProfile=false;Duration=.25;
        const int N=Samples.Num()-1;
        for(int K=0;K<N;++K)for(int J=0;J<Joints.Num();++J)
        {
            const double D=FMath::Abs(Samples[K+1][J]-Samples[K][J])*N;
            Duration=FMath::Max(Duration,1.875*D/Joints[J].MaxVelocityRadians);
            Duration=FMath::Max(Duration,FMath::Sqrt(6*D/Joints[J].MaxAccelerationRadians));
            if(K>0)
            {
                const double Bend=FMath::Abs(Samples[K+1][J]-2*Samples[K][J]+Samples[K-1][J])*N*N;
                Duration=FMath::Max(Duration,FMath::Sqrt(3.516*Bend/Joints[J].MaxAccelerationRadians));
            }
        }
        if(bLinear)Duration=FMath::Max(Duration,1.875*FVector::Distance(StartTCP.GetLocation(),GoalTCP.GetLocation())/LinearPeakCmS);
    }
    void Reference(double Time,TArray<double>& Q,TArray<double>& Velocity) const
    {
        const double S=FMath::Clamp(Time/Duration,0.,1.);
        double Blend=S*S*S*(10+S*(-15+6*S));
        double Rate=S<1?30*S*S*(1-S)*(1-S)/Duration:0;
        if(bSmoothStroke)
        {
            constexpr double R=RampFraction,P=1./(1.-R);
            const double X=FMath::Min(S,1.-S)/R;
            if(X<1.)
            {
                const double Travel=R*P*X*X*X*(1.-.5*X);
                Blend=S<.5?Travel:1.-Travel;
                Rate=P*X*X*(3.-2.*X)/Duration;
            }
            else {Blend=P*(S-.5*R);Rate=P/Duration;}
        }
        else if(bCruiseProfile)
        {
            constexpr double Ramp=.25, Peak=1./(1.-Ramp);
            if(S<Ramp){Blend=.5*Peak*S*S/Ramp;Rate=Peak*S/(Ramp*Duration);}
            else if(S>1.-Ramp){const double End=1.-S;Blend=1.-.5*Peak*End*End/Ramp;Rate=Peak*End/(Ramp*Duration);}
            else {Blend=Peak*(S-.5*Ramp);Rate=Peak/Duration;}
        }
        const int N=Samples.Num()-1,K=FMath::Min(FMath::FloorToInt(Blend*N),N-1);
        const double Alpha=Blend*N-K;
        Q.SetNum(Samples[0].Num());Velocity.SetNum(Q.Num());
        for(int J=0;J<Q.Num();++J)
        {
            Q[J]=FMath::Lerp(Samples[K][J],Samples[K+1][J],Alpha);
            Velocity[J]=(Samples[K+1][J]-Samples[K][J])*N*Rate;
        }
    }
    // Admission calculation only. Physics drives the body and the gripper remains breakable.
    double CruiseGripUse(const TArray<FRobotJointDefinition>& Joints,const FTransform& Tool,const FTransform& Base,
        const FFactoryTransportLoad& Load,double SpeedRatio) const
    {
        if(!Load.Grip.IsValid() || !(Load.MassKg>0.) || !(Load.MaxInertiaKgM2>=0.))return TNumericLimits<double>::Max();
        const double RunSeconds=Duration/FMath::Clamp(SpeedRatio,.1,1.);
        const int32 Steps=FMath::Clamp(FMath::CeilToInt(RunSeconds*60.),12,480);
        const double Dt=RunSeconds/Steps;
        const double TorqueLimit=Load.Grip.TorqueLimitNm();
        if(TorqueLimit<=0.)return TNumericLimits<double>::Max();
        FTransform Previous;FVector Position=FVector::ZeroVector,PreviousVelocity=FVector::ZeroVector,PreviousOmega=FVector::ZeroVector;
        TArray<double> Q,Feed;
        double Peak=0.;
        for(int32 I=0;I<=Steps+1;++I)
        {
            Reference(Duration*FMath::Min(I,Steps)/Steps,Q,Feed);
            FTransform FK;
            if(!FRobotKinematics::ForwardKinematics(Joints,Q,Tool,FK))return TNumericLimits<double>::Max();
            const FTransform World=FK*Base;
            const FVector NewPosition=World.TransformPositionNoScale(100.*Load.CentreInToolM)*.01;
            if(I>0)
            {
                const FVector Velocity=(NewPosition-Position)/Dt;
                const FQuat Rotation=(World.GetRotation()*Previous.GetRotation().Inverse()).GetNormalized();
                const FVector Omega=Rotation.ToRotationVector()/Dt;
                const FVector Force=Previous.InverseTransformVectorNoScale(Load.MassKg*((Velocity-PreviousVelocity)/Dt-Load.GravityMps2));
                const double AngularMoment=Load.MaxInertiaKgM2*((Omega-PreviousOmega).Size()/Dt+Omega.SizeSquared());
                const double Use=Load.Grip.Use(Force,FVector::CrossProduct(Load.CentreInToolM,Force))+AngularMoment/TorqueLimit;
                if(!FMath::IsFinite(Use))return TNumericLimits<double>::Max();
                Peak=FMath::Max(Peak,Use);PreviousVelocity=Velocity;PreviousOmega=Omega;
            }
            Previous=World;Position=NewPosition;
        }
        return Peak;
    }
    bool InCorridor(const FTransform& Pose,double PositionCm=.2,double AngleDeg=.5) const
    {
        if(!bLinear)return true;
        const FVector A=StartTCP.GetLocation(),D=GoalTCP.GetLocation()-A;
        // An unloaded tool past the clearance plane hands off from its measured
        // pose. Links and obstacles are still tested by the motion controller.
        if(bOpenWithdrawalEnd && !D.IsNearlyZero() && FVector::DotProduct(Pose.GetLocation()-GoalTCP.GetLocation(),D)>=0.)
            return Pose.IsValid();
        const double T=D.SizeSquared()>1.e-10?FMath::Clamp(FVector::DotProduct(Pose.GetLocation()-A,D)/D.SizeSquared(),0.,1.):0;
        return FVector::Distance(Pose.GetLocation(),A+D*T)<=PositionCm
            &&FMath::RadiansToDegrees(Pose.GetRotation().AngularDistance(GoalTCP.GetRotation()))<=AngleDeg;
    }
};

/** Per-arm planning state. Advanced on the game thread in small work slices. */
struct FRobotMotionRequest
{
    static constexpr uint32 MaxRequestOperations=65536;
    static constexpr uint32 MaxSliceOperations=32;
    static bool UsesFixedWorkSlices();
    enum class EPhase { Seeds, Build, Check, Preview };
    EPhase Phase=EPhase::Seeds;
    FTransform Base,From,Goal;
    TOptional<FTransform> MeasuredFrom,MeasuredGoal;
    TArray<double> Start;
    TArray<TArray<double>> Seeds,Goals;
    TArray<FTransform> Stops;
    FRobotMotionTrajectory Trial;
    int SeedIndex=0,GoalIndex=0,Route=-1,Stop=0,Sample=1,Steps=0,Edge=0,EdgeSample=0,EdgeSteps=0,Scale=0;
    uint32 PlanningOperations=0;
    bool bVerifiedReplay=false;
    bool bMonitorFastTransit=false;
    FFactoryTransportLoad TransitLoad;
    double RequestedWall=0.;
    bool bTriedTaughtRoute=false;
    bool bRecheckingTaughtRoute=false;
    bool bPresetEdgesOnly=false;
    bool bAssemblyPath=false;
    double AssemblyDuration=0.;
    bool bLinear=false,bPreferStraight=false,bJointOnly=false;
    bool bOpenWithdrawalEnd=false;
    double PreviewTime=0,NominalDuration=0,ElapsedPlanning=0;
    double LinearPeakSpeedCmPerSecond=5;
    TArray<FRobotJointState> PreviewState;
    TArray<double> PreviewGeometryAngles;
    FTransform PreviewGeometryTCP;
    FString Failure;
};

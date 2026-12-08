#include "FactoryWristCamera.h"
#include "FactoryPhysicsBody.h"
#include "Components/BoxComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "UObject/ConstructorHelpers.h"

// Commission a repeatable layout of individually identifiable surface landmarks in body
// coordinates. Each point is on the cooked part surface, including holes in the shell.
const TArray<AFactoryPhysicsBody::FOpticalLandmark>& AFactoryPhysicsBody::OpticalLandmarks()
{
    if(SurveyedLandmarks.IsSet())return SurveyedLandmarks.GetValue();
    auto& Points=SurveyedLandmarks.Emplace();
    const FTransform Frame=Body->GetComponentTransform();
    const FVector Extent=Body->GetUnscaledBoxExtent();
    const int HalfGrid=PartId.StartsWith(TEXT("vehicle_"))?4:2;
    FCollisionQueryParams Params(SCENE_QUERY_STAT(FactoryOpticalSurvey),false);
    for(int Axis=0;Axis<3;++Axis)for(double Sign:{-1.,1.})
    {
        const int U=(Axis+1)%3,V=(Axis+2)%3;
        for(int I=-HalfGrid;I<=HalfGrid;++I)for(int J=-HalfGrid;J<=HalfGrid;++J)
        {
            FVector From=FVector::ZeroVector;From[Axis]=Sign*(Extent[Axis]+8.);
            From[U]=.82*I*Extent[U]/HalfGrid;From[V]=.82*J*Extent[V]/HalfGrid;
            FVector To=From;To[Axis]=-From[Axis];
            FHitResult Hit;
            if(Body->LineTraceComponent(Hit,Frame.TransformPosition(From),Frame.TransformPosition(To),Params)
                && !Hit.bStartPenetrating)
                Points.Add({ShapeInVisual.TransformPosition(Frame.InverseTransformPosition(Hit.ImpactPoint)),
                    ShapeInVisual.TransformVectorNoScale(Frame.InverseTransformVectorNoScale(Hit.ImpactNormal))});
        }
    }
    return Points;
}

namespace
{
struct FMatch {FVector Model,Camera;};

// Pure registration. Only identified CAD points and back-projected pixel/depth
// samples enter this solver. Neither the body nor its simulator transform is available.
bool RegisterFrame(const TArray<FMatch>& M,double MinSpreadCm,FTransform& Result,double& RmsMm)
{
    if(M.Num()<3)return false;
    int A=0,B=0,C=0;
    auto Farthest=[&](int From){int Best=0;for(int I=1;I<M.Num();++I)
        if(FVector::DistSquared(M[I].Model,M[From].Model)>FVector::DistSquared(M[Best].Model,M[From].Model))Best=I;
        return Best;};
    A=Farthest(0);B=Farthest(A);
    const FVector Axis=(M[B].Model-M[A].Model).GetSafeNormal();
    double Span=0.;
    for(int I=0;I<M.Num();++I)
    {
        const double Height=FVector::CrossProduct(Axis,M[I].Model-M[A].Model).Size();
        if(Height>Span){C=I;Span=Height;}
    }
    if(Span<MinSpreadCm)return false;
    auto Basis=[](FVector P,FVector Q,FVector R){return FRotationMatrix::MakeFromXY(Q-P,R-P).ToQuat();};
    FQuat Q=(Basis(M[A].Camera,M[B].Camera,M[C].Camera)*Basis(M[A].Model,M[B].Model,M[C].Model).Inverse()).GetNormalized();
    FVector ModelMean=FVector::ZeroVector,CameraMean=FVector::ZeroVector;
    for(const auto& P:M){ModelMean+=P.Model;CameraMean+=P.Camera;}
    ModelMean/=M.Num();CameraMean/=M.Num();
    // The triangle seeds the rotation. Fit the rotation and translation to ALL
    // visible correspondences so distant mounting ports do not amplify one pixel.
    for(int Iteration=0;Iteration<3;++Iteration)
    {
        FVector H[3]={FVector::ZeroVector,FVector::ZeroVector,FVector::ZeroVector};
        FVector Gradient=FVector::ZeroVector;
        for(const auto& P:M)
        {
            const FVector V=Q.RotateVector(P.Model-ModelMean);
            Gradient+=FVector::CrossProduct(V,P.Camera-CameraMean-V);
            for(int K=0;K<3;++K){H[K]-=V*V[K];H[K][K]+=V.SizeSquared();}
        }
        const FVector Cross=FVector::CrossProduct(H[1],H[2]);
        const double Det=FVector::DotProduct(H[0],Cross);
        if(Det<=UE_SMALL_NUMBER)return false;
        const FVector Delta=(Gradient.X*Cross+Gradient.Y*FVector::CrossProduct(H[2],H[0])
            +Gradient.Z*FVector::CrossProduct(H[0],H[1]))/Det;
        const double Angle=Delta.Size();
        if(Angle<1.e-10)break;
        Q=(FQuat(Delta/Angle,Angle)*Q).GetNormalized();
    }
    Result=FTransform(Q,CameraMean-Q.RotateVector(ModelMean));
    double Sum=0.;for(const auto& P:M)Sum+=FVector::DistSquared(Result.TransformPosition(P.Model),P.Camera);
    RmsMm=10.*FMath::Sqrt(Sum/M.Num());
    return Result.IsValid()&&RmsMm<=1.;
}
}

UFactoryWristCamera::UFactoryWristCamera()
{
    PrimaryComponentTick.bCanEverTick=false;
    SetMobility(EComponentMobility::Movable);
    SetCollisionEnabled(ECollisionEnabled::NoCollision);SetGenerateOverlapEvents(false);
    SetAbsolute(false,false,true);SetRelativeScale3D(FVector(.045));
    ComponentTags.Add(TEXT("MotionIgnore"));SetCastShadow(false);
    static ConstructorHelpers::FObjectFinder<UStaticMesh> Head(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
    if(Head.Succeeded())SetStaticMesh(Head.Object);
}

void UFactoryWristCamera::SetMount(const FTransform& Wrist)
{
    Base=FTransform(Wrist.GetRotation(),Wrist.TransformPositionNoScale(LensInWristCm));
    SetWorldLocationAndRotation(Base.GetLocation(),Base.GetRotation()*FRotator(Tilt,Pan,0.).Quaternion());
}

bool UFactoryWristCamera::Observe(AFactoryPhysicsBody& Target,const FVector& NominalAim,const FTransform& Encoder,
    const FString& Id,double Clock,FFactoryWristReading& R)
{
    if(R.Valid())return true;
    if(R.AttemptAt>=0. && Clock-R.AttemptAt<1./20.)return false;
    const FVector Wanted=Base.InverseTransformPositionNoScale(NominalAim);
    const FRotator Aim=Wanted.Rotation();
    // Encoder-limited pan and tilt, evaluated at the same simulated exposure as the wrist.
    const double Step=180.*FMath::Clamp(LastHeadTime<0.?0.:Clock-LastHeadTime,0.,.1);
    LastHeadTime=Clock;
    Pan=FMath::UnwindDegrees(Pan+FMath::Clamp(FMath::FindDeltaAngleDegrees(Pan,Aim.Yaw),-Step,Step));
    Tilt+=FMath::Clamp(FMath::Clamp(Aim.Pitch,-88.,88.)-Tilt,-Step,Step);
    const FQuat Q=Base.GetRotation()*FRotator(Tilt,Pan,0.).Quaternion();
    const double DomeRadius=50.*GetRelativeScale3D().GetAbsMax();
    const FVector Pupil=WindowOffsetInWristCm.IsZero()?Base.GetLocation()+Q.GetAxisX()*(DomeRadius+.1):
        Base.TransformPositionNoScale(WindowOffsetInWristCm);
    const FTransform Cam(Q,Pupil);
    SetWorldRotation(Q);
    return Expose(Target,NominalAim,Encoder,Id,Clock,R,Cam);
}

// Eight calibrated virtual viewpoints around the fixed dock. Use at most one
// auxiliary exposure per sampling interval. Occluded rays yield no measurement.
bool UFactoryWristCamera::ObserveWithStation(AFactoryPhysicsBody& Target,const FVector& Aim,const FTransform& Encoder,
    const FString& Robot,double Clock,FFactoryWristReading& R,const FTransform& Station)
{
    if(Observe(Target,Aim,Encoder,Robot,Clock,R))return true;
    if(R.Attempts<2 || (R.LastStationAttempt>=0. && Clock-R.LastStationAttempt<.10))return false;
    R.LastStationAttempt=Clock;
    const int32 Index=R.NextView++ % 8;
    const double Angle=Index*PI/4.;
    const FVector Eye=Station.TransformPosition(FVector(340.*FMath::Cos(Angle),340.*FMath::Sin(Angle),240.));
    FTransform Camera((Aim-Eye).Rotation(),Eye);
    if(!bFoundStationCameras)
    {
        for(TActorIterator<ACameraActor> It(GetWorld());It;++It)StationCameras.Add(*It);
        bFoundStationCameras=true;
    }
    const FName ViewTag(*FString::Printf(TEXT("FactoryDepthView%d"),Index));
    double Nearest=FMath::Square(MaxRangeCm);
    for(const auto& Placed:StationCameras)if(Placed.IsValid() && Placed->ActorHasTag(ViewTag))
    {
        const auto* Lens=Placed->GetCameraComponent();
        const double Distance=FVector::DistSquared(Lens->GetComponentLocation(),Station.GetLocation());
        if(Distance<Nearest){Nearest=Distance;Camera=Lens->GetComponentTransform();}
    }
    if(!Expose(Target,Aim,Encoder,Robot,Clock,R,Camera))return false;
    R.StationView=Index;
    return true;
}

bool UFactoryWristCamera::Expose(AFactoryPhysicsBody& Target,const FVector& NominalAim,const FTransform& Encoder,
    const FString& Id,double Clock,FFactoryWristReading& R,const FTransform& Cam)
{
    const FQuat Q=Cam.GetRotation();
    R.AttemptAt=Clock;++R.Attempts;R.CameraId=Id;R.CameraWorld=Cam;R.Visible=0;
    if(FVector::DotProduct(Q.GetAxisX(),(NominalAim-Cam.GetLocation()).GetSafeNormal())<FMath::Cos(FMath::DegreesToRadians(16.)))
    {
        R.Reason=TEXT("지정 촬영 영역으로 광축 정렬 중");
        return false;
    }
    const double Focal=640./FMath::Tan(.5*FMath::DegreesToRadians(FMath::Clamp(HorizontalFovDeg,15.,140.)));
    const auto& Markers=Target.OpticalLandmarks();
    FCollisionQueryParams Query(SCENE_QUERY_STAT(FactoryWristDepth),false);
    // The physics proxies and blocking infrastructure are the optical scene. Art/render
    // followers have separate transforms/tick order and must not occlude their own proxy.
    const FTransform Surface=Target.VisualPose();
    TArray<FMatch> Matches;
    int InFrame=0,Blocked=0;
    FString FirstBlocker;
    for(const auto& Mark:Markers)
    {
        const FVector World=Surface.TransformPosition(Mark.Point);
        const FVector D=Cam.InverseTransformPositionNoScale(World);
        if(D.X<4.||D.SizeSquared()>FMath::Square(MaxRangeCm))continue;
        const double U=Focal*D.Y/D.X,V=-Focal*D.Z/D.X;
        if(FMath::Abs(U)>639.||FMath::Abs(V)>479.)continue;
        const FVector Ray=(World-Cam.GetLocation()).GetSafeNormal();
        if(FVector::DotProduct(Surface.TransformVectorNoScale(Mark.Normal),-Ray)<.15)continue;
        ++InFrame;
        FHitResult Hit;
        if(GetWorld()->LineTraceSingleByChannel(Hit,Cam.GetLocation(),World-Ray*.12,FactoryOptics::TraceChannel,Query))
        {
            ++Blocked;
            if(FirstBlocker.IsEmpty())
            {
                const auto* Block=Cast<AFactoryPhysicsBody>(Hit.GetActor());
                const auto* Component=Hit.GetComponent();
                FirstBlocker=Block?Block->PartId:GetNameSafe(Hit.GetActor())+TEXT("/")+
                    (Component&&!Component->ComponentTags.IsEmpty()?Component->ComponentTags.Last().ToString():GetNameSafe(Component));
            }
            continue;
        }
        // Identified optical mark yields subpixel centre and quantized axial depth.
        const double Z=FMath::GridSnap(D.X,.01);
        Matches.Add({Mark.Point,FVector(Z,FMath::GridSnap(U,.05)*Z/Focal,-FMath::GridSnap(V,.05)*Z/Focal)});
    }
    R.Visible=Matches.Num();
    FTransform Measured;
    const bool Chassis=Target.PartId.StartsWith(TEXT("vehicle_"));
    const double Spread=Chassis?.09*Target.Body->GetUnscaledBoxExtent().GetMax():1.5;
    if((Chassis&&Matches.Num()<4)||!RegisterFrame(Matches,Spread,Measured,R.ResidualMm))
    {
        R.Reason=FString::Printf(TEXT("기준점 %d/%d · 가림 %d (%s) · CAD 점 %d"),R.Visible,InFrame,Blocked,*FirstBlocker,Markers.Num());
        return false;
    }
    R.ObjectWorld=Measured*Cam;R.EncoderAtExposure=Encoder;R.ExposedAt=Clock;
    R.CentreInCameraCm=Measured.TransformPosition(Target.ShapeInVisual.GetLocation());R.Reason.Reset();
    UE_LOG(LogTemp,Display,TEXT("WRIST_CAMERA robot=%s object=%s marks=%d depth_cm=%.2f rms_mm=%.3f lens_cm=%s sim_s=%.3f"),
        *Id,*Target.PartId,R.Visible,R.CentreInCameraCm.X,R.ResidualMm,*Cam.GetLocation().ToCompactString(),Clock);
    return true;
}

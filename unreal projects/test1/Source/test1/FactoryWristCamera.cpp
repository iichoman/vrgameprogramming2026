#include "FactoryWristCamera.h"
#include "FactoryBakedCollision.h"
#include "PhysicsEngine/BodySetup.h"
#include "Misc/FileHelper.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Misc/SecureHash.h"
#include "HAL/FileManager.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"
#include "RobotArm.h"
#include "RobotChaosPhysics.h"
#include "DrawDebugHelpers.h"
#include "FactoryPhysicsBody.h"
#include "Components/BoxComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
bool BakeLandmarks()
{
    static const bool OpticsOnly=FParse::Param(FCommandLine::Get(),TEXT("FactoryBakeOptics"));
    return OpticsOnly || FactoryBakedCollision::IsBaking();
}
FString LandmarkFilename(const AFactoryPhysicsBody& Part, int32 HalfGrid, bool Output)
{
    const auto* Shape=Part.Body->GetBodySetup();
    if(!Shape || !Shape->BodySetupGuid.IsValid() || Shape->AggGeom.ConvexElems.IsEmpty())return {};
    // Locations are body-local. A new fixture, geometry revision, transform or
    // scan grid invalidates the stored model, while translating the whole car does not.
    TArray<uint8> Identity;
    FMemoryWriter Ar(Identity);
    FGuid Id=Shape->BodySetupGuid;
    FVector Extent=Part.Body->GetUnscaledBoxExtent();
    Ar<<Id<<Extent<<HalfGrid;
    const auto Frame=Part.ShapeInVisual.ToMatrixWithScale();
    for(int I=0;I<4;++I)for(int J=0;J<3;++J){int64 Q=FMath::RoundToInt64(Frame.M[I][J]*1e7);Ar<<Q;}
    const FString Key=FMD5::HashBytes(Identity.GetData(),Identity.Num());
    return (Output?FPaths::ProjectSavedDir()/TEXT("FactoryBake/Collision"):FPaths::ProjectContentDir()/TEXT("DigitalTwin/Physics"))/(Key+TEXT(".opt1"));
}
bool ReadLandmarks(const FString& File,int32 Max,TArray<AFactoryPhysicsBody::FOpticalLandmark>& Out)
{
    if(File.IsEmpty() || IFileManager::Get().FileSize(*File)>65536)return false;
    TArray<uint8> Bytes;
    if(!FFileHelper::LoadFileToArray(Bytes,*File,FILEREAD_Silent) || Bytes.Num()<12)return false;
    FMemoryReader Ar(Bytes);
    uint32 Tag=0,Checksum=0;
    int32 Count=0;
    Ar<<Tag<<Count<<Checksum;
    if(Tag!=0x4c4d4b31 || Count<1 || Count>Max || Bytes.Num()-12!=Count*6*int(sizeof(double)) ||
        FCrc::MemCrc32(Bytes.GetData()+12,Bytes.Num()-12)!=Checksum)return false;
    TArray<AFactoryPhysicsBody::FOpticalLandmark> Points;
    Points.SetNum(Count);
    for(auto& P:Points){Ar<<P.Point<<P.Normal;if(P.Point.ContainsNaN() || P.Normal.ContainsNaN())return false;}
    if(Ar.IsError() || !Ar.AtEnd())return false;
    Out=MoveTemp(Points);return true;
}
void WriteLandmarks(const FString& File,const TArray<AFactoryPhysicsBody::FOpticalLandmark>& Points)
{
    if(File.IsEmpty() || Points.IsEmpty())return;
    if(!IFileManager::Get().MakeDirectory(*FPaths::GetPath(File),true))
    {UE_LOG(LogTemp,Error,TEXT("FACTORY_OPTICAL_BAKE_FAILED directory %s"),*File);return;}
    TArray<uint8> Bytes;
    FMemoryWriter Ar(Bytes);
    uint32 Tag=0x4c4d4b31,Checksum=0;
    int32 Count=Points.Num();Ar<<Tag<<Count<<Checksum;
    for(auto P:Points)Ar<<P.Point<<P.Normal;
    Checksum=FCrc::MemCrc32(Bytes.GetData()+12,Bytes.Num()-12);
    Ar.Seek(8);Ar<<Checksum;
    const FString Temp=File+TEXT(".")+FGuid::NewGuid().ToString(EGuidFormats::Digits)+TEXT(".tmp");
    if(!FFileHelper::SaveArrayToFile(Bytes,*Temp) || !IFileManager::Get().Move(*File,*Temp,true))
        UE_LOG(LogTemp,Error,TEXT("FACTORY_OPTICAL_BAKE_FAILED %s"),*File);
}
}

// Commission a repeatable layout of individually identifiable surface landmarks in body
// coordinates. Each point is on the cooked part surface, including holes in the shell.
const TArray<AFactoryPhysicsBody::FOpticalLandmark>& AFactoryPhysicsBody::OpticalLandmarks()
{
    PrepareOpticalLandmarks(MAX_int32,TNumericLimits<double>::Max());
    return SurveyedLandmarks.GetValue();
}
bool AFactoryPhysicsBody::PrepareOpticalLandmarks(int32 RayBudget,double Deadline)
{
    if(!SurveyedLandmarks.IsSet())SurveyedLandmarks.Emplace();
    auto& Points=SurveyedLandmarks.GetValue();
    const int HalfGrid=PartId.StartsWith(TEXT("vehicle_"))?4:2;
    const int Width=2*HalfGrid+1,FaceSize=Width*Width,Count=6*FaceSize;
    if(NextLandmarkRay>=Count)return true;
    if(NextLandmarkRay==0 && !BakeLandmarks() &&
        ReadLandmarks(LandmarkFilename(*this,HalfGrid,false),Count,Points))
    {
        NextLandmarkRay=Count;
        UE_LOG(LogTemp,Display,TEXT("FACTORY_OPTICAL_LOADED part=%s landmarks=%d"),*PartId,Points.Num());
        return true;
    }
    const FTransform Frame=Body->GetComponentTransform();
    const FVector Extent=Body->GetUnscaledBoxExtent();
    FCollisionQueryParams Params(SCENE_QUERY_STAT(FactoryOpticalSurvey),false);
    for(int32 Work=0;Work<RayBudget && NextLandmarkRay<Count;++Work)
    {
        if(Work && FPlatformTime::Seconds()>=Deadline)break;
        const int Ray=NextLandmarkRay++,Face=Ray/FaceSize,Axis=Face/2;
        const double Sign=Face%2?1.:-1.;
        const int I=Ray%FaceSize/Width-HalfGrid,J=Ray%Width-HalfGrid;
        const int U=(Axis+1)%3,V=(Axis+2)%3;
        FVector From=FVector::ZeroVector;From[Axis]=Sign*(Extent[Axis]+8.);
        From[U]=.82*I*Extent[U]/HalfGrid;From[V]=.82*J*Extent[V]/HalfGrid;
        FVector To=From;To[Axis]=-From[Axis];
        FHitResult Hit;
        if(Body->LineTraceComponent(Hit,Frame.TransformPosition(From),Frame.TransformPosition(To),Params) && !Hit.bStartPenetrating)
            Points.Add({ShapeInVisual.TransformPosition(Frame.InverseTransformPosition(Hit.ImpactPoint)),
                ShapeInVisual.TransformVectorNoScale(Frame.InverseTransformVectorNoScale(Hit.ImpactNormal))});
    }
    if(NextLandmarkRay==Count && BakeLandmarks())
        WriteLandmarks(LandmarkFilename(*this,HalfGrid,true),Points);
    return NextLandmarkRay==Count;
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
    if(!Target.PrepareOpticalLandmarks(24,FPlatformTime::Seconds()+.002))
    {R.Reason=TEXT("부품 표면 기준점 준비 중");return false;}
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

bool UFactoryWristCamera::ScanTravel(const FVector& Aim,double Clock,const AActor* Wrist,const AActor* Held,bool Draw)
{
    if(ScanTime>=0. && Clock>=ScanTime && Clock-ScanTime<.10)return false;
    DepthOrigin=GetComponentTransform().TransformPositionNoScale(WindowOffsetInWristCm);
    const double StepDeg=220.*FMath::Clamp(ScanTime<0.?0.:Clock-ScanTime,0.,.25);
    const FRotator Demand=Base.InverseTransformVectorNoScale(Aim-DepthOrigin).Rotation();
    TravelHead.Yaw=FMath::FixedTurn(TravelHead.Yaw,Demand.Yaw,StepDeg);
    TravelHead.Pitch=FMath::FixedTurn(TravelHead.Pitch,FMath::Clamp(Demand.Pitch,-85.,85.),StepDeg);
    const FVector Direction=Base.TransformVectorNoScale(TravelHead.Vector());
    const auto Head=FRotationMatrix::MakeFromX(Direction);
    const double Range=FMath::Min(MaxRangeCm,FMath::Clamp(FVector::Dist(DepthOrigin,Aim)+30.,75.,240.));
    const double Span=FMath::Tan(FMath::DegreesToRadians(FMath::Min(HorizontalFovDeg,80.)*.5));
    FCollisionQueryParams Query(SCENE_QUERY_STAT(FactoryTravelDepth),false,GetOwner());
    if(Wrist)Query.AddIgnoredActor(Wrist);
    if(Held)Query.AddIgnoredActor(Held);
    if(const auto* Robot=Cast<ARobotArm>(GetOwner());Robot && Robot->ChaosPhysics)
    {
        for(const auto& Link:Robot->ChaosPhysics->Links)Query.AddIgnoredActor(Link.Get());
        Query.AddIgnoredActor(Robot->ChaosPhysics->Base.Get());
    }
    DepthReturns.Reset();NearestCm=Range;ScanTime=Clock;++ScanCount;
    for(int Y=-2;Y<=2;++Y)for(int Z=-2;Z<=2;++Z)
    {
        const auto Ray=(Direction+Head.GetUnitAxis(EAxis::Y)*(.5*Y*Span)+Head.GetUnitAxis(EAxis::Z)*(.375*Z*Span)).GetSafeNormal();
        const auto End=DepthOrigin+Ray*Range;
        FHitResult Hit;
        const bool Seen=GetWorld()->LineTraceSingleByChannel(Hit,DepthOrigin,End,FactoryOptics::TraceChannel,Query);
        if(Seen){DepthReturns.Add({Hit.ImpactPoint,Hit.GetComponent()});NearestCm=FMath::Min(NearestCm,double(Hit.Distance));}
        if(Draw)
        {
            DrawDebugLine(GetWorld(),DepthOrigin,Seen?Hit.ImpactPoint:End,Seen?FColor::Cyan:FColor(78,93,109),false,.12f,0,.12f);
            if(Seen)DrawDebugPoint(GetWorld(),Hit.ImpactPoint,4.f,FColor::Yellow,false,.12f);
        }
    }
    return true;
}
const UFactoryWristCamera::FDepthPoint* UFactoryWristCamera::InTravelCorridor(const FVector& From,const FVector& To,
    double Radius,const AActor* Expected,const AActor* Fixture) const
{
    if(FVector::DistSquared(From,To)<1.)return nullptr;
    for(const auto& Hit:DepthReturns)
    {
        const auto* Surface=Hit.Surface.Get();if(!Surface||Surface->GetOwner()==Expected||Surface->GetOwner()==Fixture)continue;
        if(FVector::DotProduct(To-From,Hit.World-From)<=0.)continue;
        if(FMath::PointDistToSegmentSquared(Hit.World,From,To)<FMath::Square(Radius))return &Hit;
    }
    return nullptr;
}
FString UFactoryWristCamera::ScanSummary() const
{
    if(!ScanCount)return TEXT("스캔 대기");
    if(DepthReturns.IsEmpty())return FString::Printf(TEXT("반사점 없음 · 탐지 범위 %.1f cm · 새 우회 %d회 %s"),NearestCm,Detours,*AvoidanceState);
    return FString::Printf(TEXT("깊이 %d/25점 · 최근접 %.1f cm · 새 우회 %d회 %s"),DepthReturns.Num(),NearestCm,Detours,*AvoidanceState);
}

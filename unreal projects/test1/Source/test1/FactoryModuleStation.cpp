#include "FactoryModuleStation.h"
#include "FactoryCabinArm.h"
#include "FactoryRuntime.h"
#include "FactoryChaosSimulation.h"
#include "FactoryCollisionShape.h"
#include "FactoryPhysicsBody.h"
#include "FactoryPhysicsConstraint.h"
#include "VehicleProcessTest.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Engine/OverlapResult.h"
#include "CollisionShape.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace
{
bool IsGlass(const FString& Id)
{
    return Id.EndsWith(TEXT("Windshield")) || Id.EndsWith(TEXT("RearGlass"));
}

double SeatSide(const FString& Id) { return Id.EndsWith(TEXT("_R")) ? 1. : -1.; }
bool IsRearPiece(const FString& Id) { return Id.StartsWith(TEXT("module:Seat_Rear_")) && !Id.EndsWith(TEXT("_Row")); }

// Camry local +X is front, +Y is the passenger side. Front and rear glass
// slope in opposite directions. The exact pad normal comes from the hit.
FVector ApproachInVehicle(const FString& Id)
{
    if (IsGlass(Id))
        return FVector(Id.EndsWith(TEXT("Windshield")) ? .5 : -.5, 0, 1).GetSafeNormal();
    // The shell surrounds the outboard face of the bolster after mounting.
    // Leave the wrist at the front of the backrest, or above the seat cushion.
    if (Id.EndsWith(TEXT("Rear_Cushion"))) return FVector(.15,0,1).GetSafeNormal();
    if (IsRearPiece(Id)) return FVector(1,SeatSide(Id)*.1,.1).GetSafeNormal();
    if (Id.Contains(TEXT("Seat_Front_")) && !Id.EndsWith(TEXT("_Row"))) return FVector(-1,0,0);
    return FVector(0, SeatSide(Id), 0);
}

FTransform Translated(FTransform Pose, const FVector& Offset)
{
    Pose.AddToTranslation(Offset);
    return Pose;
}

FTransform RotateAtCenter(FTransform Pose, const FVector& LocalCenter, const FQuat& Rotation)
{
    const FVector Center = Pose.TransformPosition(LocalCenter);
    Pose.SetRotation((Rotation * Pose.GetRotation()).GetNormalized());
    Pose.AddToTranslation(Center - Pose.TransformPosition(LocalCenter));
    return Pose;
}

bool Close(const FTransform& Actual, const FTransform& Target, double DistanceCm, double AngleDeg)
{
    return FVector::DistSquared(Actual.GetLocation(), Target.GetLocation()) <= FMath::Square(DistanceCm)
        && Actual.GetRotation().AngularDistance(Target.GetRotation()) <= FMath::DegreesToRadians(AngleDeg);
}

bool Stationary(const AFactoryPhysicsBody& Body, double SpeedCm = 1)
{
    return Body.Body->GetPhysicsLinearVelocity().Size() <= SpeedCm
        && Body.Body->GetPhysicsAngularVelocityInRadians().Size() <= .02;
}

struct FSeatWaypoint { double Forward, Outward, Height, RollLeft, Pitch, Yaw=0.; };

// Measured from the seated glass AABB centre. These offsets clear the closed
// trunk and roof in the source geometry; a straight surface-normal push hits
// the boot lid. Pitch rotates around the vehicle's +Y axis.
const TArray<FSeatWaypoint> RearPaneApproach={
    {-3.577709,0,7.155418,0,0},{1.05,0,3.50,0,0},{1.05,0,1.94,0,-.5},
    {0,0,1.17,0,-.5},{0,0,.68,0,0}};

FTransform BlendAtCenter(const FTransform& Start,const FTransform& End,const FVector& LocalCenter,double Fraction)
{
    FTransform Pose=Start;
    Pose.SetRotation(FQuat::Slerp(Start.GetRotation(),End.GetRotation(),Fraction).GetNormalized());
    const FVector Center=FMath::Lerp(Start.TransformPosition(LocalCenter),End.TransformPosition(LocalCenter),Fraction);
    Pose.SetTranslation(Center-Pose.TransformVector(LocalCenter));
    return Pose;
}

FVector SmallRotationVector(FQuat Delta)
{
    Delta.Normalize();
    if(Delta.W<0.)Delta=Delta*-1.;
    const FVector Imaginary(Delta.X,Delta.Y,Delta.Z);
    const double SinHalf=Imaginary.Size();
    // Preserve the measured axis down to zero; generic safe normalization can
    // substitute +X when sin²(angle/2) is small at a sub-degree insertion.
    return Imaginary*(SinHalf>1.e-12?2.*FMath::Atan2(SinHalf,Delta.W)/SinHalf:2.);
}

FQuat SmallRotationQuat(const FVector& Vector)
{
    const double Angle=Vector.Size();
    const double K=Angle>1.e-12?FMath::Sin(.5*Angle)/Angle:.5;
    return FQuat(Vector.X*K,Vector.Y*K,Vector.Z*K,FMath::Cos(.5*Angle));
}

// Vehicle-relative tool planning waypoints derived from the Camry shell and
// seat point clouds (2 cm voxel search). Individual poses remain subject to
// full Chaos collision and measured arrival; these are not clearance proofs.
const TArray<FSeatWaypoint>& IngressWaypoints(const FString& Id)
{
    // Row cassettes enter lengthwise from the side. Keep the hand on the
    // outboard end and retain blocking contact with the shell and console.
    static const TArray<FSeatWaypoint> FrontRowPath={
        {4,210,32,0,0},{4,183,32,-24,-18,-32},{4,112,32,-24,-18,-32},
        {4,108,28,-24,-18,-32},{4,104,28,-24,0,-32},{8,96,28,-24,0,-32},
        {8,92,28,-24,0,-16},{12,84,28,-24,0,-16},{12,80,28,-24,0,0},
        {16,68,28,-24,0,0},{16,64,28,-24,0,16},{16,60,28,-12,0,16},
        {16,56,28,0,0,16},{16,52,28,12,0,16},{8,44,28,12,0,16},
        {8,36,20,12,0,16},{8,32,20,0,0,16},{8,12,0,0,0,16},
        {4,8,0,0,0,16},{4,4,0,0,0,0},{0,0,1,0,0}};
    static const TArray<FSeatWaypoint> RearRowPath={
        {4,210,20,0,0},{4,183,20,-24,-18,-32},{4,116,20,-24,-18,-32},
        {4,112,20,-12,-18,-32},{4,108,20,-12,-18,-16},{8,104,20,-12,-18,-16},
        {8,100,20,-12,-18,0},{12,96,20,-12,-18,0},{12,92,16,-12,-18,0},
        {12,88,16,0,-18,0},{12,84,12,0,-18,0},{12,52,12,0,-18,0},
        {16,48,12,0,-18,0},{16,44,12,0,0,0},{12,36,12,0,0,0},
        {12,32,12,0,0,16},{8,24,12,0,0,16},{4,20,12,0,0,16},
        {4,16,8,0,0,16},{4,12,8,0,0,0},{0,8,8,0,0,0},{0,4,4,0,0,0},{0,0,1,0,0}};
    if(Id.EndsWith(TEXT("Seat_Front_Row")))return FrontRowPath;
    if(Id.EndsWith(TEXT("Seat_Rear_Row")))return RearRowPath;
    // Side-specific paths from the open rear door to the front seat rails.
    static const TArray<FSeatWaypoint> FrontL = {
        {-75,155,24,0,0},{-75,150,24,30,0},{-75,120,24,30,0},{-74,51,25,30,0},
        {-74,51,25,45,0},{-75,51,21,45,0},{-75,45,21,45,0},{-75,45,24,45,0},
        {-75,39,24,45,0},{-75,39,21,45,0},{-75,39,21,60,0},{-75,36,21,60,0},
        {-75,36,21,60,-15},{-75,33,21,60,-15},{-75,33,21,60,-30},{-75,21,21,60,-30},
        {-75,21,21,45,-30},{-75,15,21,45,-30},{-72,15,21,45,-30},{-72,12,21,45,-30},
        {-69,12,21,45,-30},{-69,9,21,45,-30},{-69,9,18,45,-30},{-69,3,18,45,-30},
        {-66,3,18,45,-30},{-66,0,18,45,-30},{-60,0,18,45,-30},{-60,0,18,0,-30},
        {-60,0,12,0,-30},{-57,0,12,0,-30},{-57,0,9,0,-30},{-54,0,9,0,-30},
        {-54,0,6,0,-30},{-48,0,6,0,-30},{-48,0,6,0,-15},{-39,0,6,0,-15},
        {-39,0,6,0,0},{-3,0,6,0,0},{-3,0,3,0,0},{0,0,3,0,0}};
    static const TArray<FSeatWaypoint> FrontR = {
        {-75,155,24,0,0},{-75,150,24,30,0},{-75,120,24,30,0},{-74,51,25,30,0},
        {-74,51,25,45,0},{-75,51,21,45,0},{-75,45,21,45,0},{-75,45,24,45,0},
        {-75,39,24,45,0},{-75,39,21,45,0},{-75,39,21,60,0},{-75,36,21,60,0},
        {-75,36,21,60,-15},{-75,33,21,60,-15},{-75,33,21,60,-30},{-75,21,21,60,-30},
        {-75,21,21,45,-30},{-75,15,21,45,-30},{-72,15,21,45,-30},{-72,12,21,45,-30},
        {-69,12,21,45,-30},{-69,9,21,45,-30},{-66,9,21,45,-30},{-66,6,21,45,-30},
        {-63,6,21,45,-30},{-63,0,21,45,-30},{-57,0,21,45,-30},{-57,0,21,0,-30},
        {-57,0,9,0,-30},{-6,0,9,0,-30},{-6,0,9,0,-15},{0,0,9,0,-15},
        {0,0,6,0,-15},{0,0,6,0,0},{0,0,3,0,0}};
    static const TArray<FSeatWaypoint> Rear = {
        {24,155,12,0,0},{24,138,12,0,5},{28,130,12,0,15},
        {34,120,10,0,25},{34,16,10,0,25},{32,6,10,0,10},
        {26,0,10,0,0},{14,0,8,0,-5},{6,0,6,0,-10}};
    static const TArray<FSeatWaypoint> Bolster={
        {0,170,14,0,0},{0,42,14,0,0},{12,28,14,0,0},{18,20,12,0,0},
        {24,14,7,0,0},{22,4,6,0,0},{16,0,4,0,0},{8,0,2,0,0},{4,0,1,0,0},
        // Seat side-main passes over the shelf-panel lip before moving down.
        // A direct diagonal from the preceding pose intersects real FE faces.
        {0,0,2,0,0}};
    static const TArray<FSeatWaypoint> BackLeft={
        {0,170,14,0,0},{0,84,14,0,0},{20,64,14,0,0},{22,60,4,0,0},
        {26,40,0,0,0},{26,16,0,0,0},{18,0,0,0,0},{8,0,14,0,0},
        {8,0,14,0,-15},{0,0,14,0,-15},
        {.437236,-.901451,2.53536,.834398,-5.43588,-2.31583},
        {-.551797401,-1.05416313,-.37454555,.433450157,-4.60955499,-3.14998467}};
    static const TArray<FSeatWaypoint> BackRight={
        {0,170,14,0,0},{0,102,14,0,0},{14,84,14,0,0},{22,76,2,0,0},
        {26,38,0,0,0},{26,18,0,0,0},{18,0,0,0,0},
        {5.8668,-.287571,.545897,-.233616,.347428,.708462},
        {.880020,-.06813565,.08188455,-.0350424,.0521142,.1062693}};
    static const TArray<FSeatWaypoint> Cushion={
        {0,170,14,0,0},{10,136,16,0,0},{10,136,16,0,15},{10,100,16,0,15},
        {10,100,16,0,30},{10,16,16,0,30},{10,16,16,0,15},{8,0,16,0,15},
        // Align the cushion cut-outs with their locating posts before lowering.
        // Translating the base while lowering crosses FE support 2001057.
        {4,0,16,0,9},{0,0,16,0,0},{0,0,6,0,0},{0,0,2,0,0}};
    if (Id.Contains(TEXT("Rear_Bolster"))) return Bolster;
    if (Id.EndsWith(TEXT("Rear_Back_L"))) return BackLeft;
    if (Id.EndsWith(TEXT("Rear_Back_R"))) return BackRight;
    if (Id.EndsWith(TEXT("Rear_Cushion"))) return Cushion;
    if(Id.EndsWith(TEXT("Seat_Rear")))return Rear;
    return Id.EndsWith(TEXT("_L"))?FrontL:FrontR;
}

FTransform SeatPose(const FSeatWaypoint& W, const FTransform& Vehicle, FTransform Mount,
    const FVector& LocalCenter, double Side)
{
    const auto Roll=FQuat(Vehicle.GetUnitAxis(EAxis::X),FMath::DegreesToRadians(-Side*W.RollLeft));
    const auto Pitch=FQuat(Vehicle.GetUnitAxis(EAxis::Y),FMath::DegreesToRadians(W.Pitch));
    const auto Yaw=FQuat(Vehicle.GetUnitAxis(EAxis::Z),FMath::DegreesToRadians(W.Yaw));
    Mount=RotateAtCenter(Mount,LocalCenter,Yaw*Pitch*Roll);
    return Translated(Mount,Vehicle.TransformVectorNoScale(FVector(W.Forward,Side*W.Outward,W.Height)));
}

// Sample the complete contact shoe. Both capture and planning use the cooked
// part collision. During capture the second scan originates at the actual tip.
struct FShoeContact { double Highest=-TNumericLimits<double>::Max(); int32 Hits=0, Near=0, Quadrants=0, Flat=0; };
FShoeContact ProbeShoe(AFactoryPhysicsBody& Part, const FTransform& Face, bool Planning)
{
    FShoeContact Sample;
    const FVector N=Face.GetUnitAxis(EAxis::Z), X=Face.GetUnitAxis(EAxis::X), Y=Face.GetUnitAxis(EAxis::Y);
    TArray<double,TInlineAllocator<17>> Heights;
    TArray<int32,TInlineAllocator<17>> Sectors;
    auto Ray=[&](const FVector& Offset,int32 Sector)
    {
        const FVector Origin=Face.GetLocation()+Offset;
        FHitResult Hit;
        FCollisionQueryParams Query;
        if (Part.Body->LineTraceComponent(Hit,Origin+N*(Planning?32.:.65),Origin-N*(Planning?5.:.65),Query))
        {
            const double Height=FVector::DotProduct(Hit.ImpactPoint-Origin,N);
            Heights.Add(Height);
            // A steep ridge also obstructs the solid wrist/shoe; it cannot
            // count as a normal-facing pad contact or vacuum seal sector.
            Sectors.Add(FVector::DotProduct(Hit.ImpactNormal,N)>.55?Sector:-2);
            Sample.Highest=FMath::Max(Sample.Highest,Height);
        }
    };
    Ray(FVector::ZeroVector,-1);
    for (double Radius:{3.,5.9})
        for (int32 I=0;I<8;++I)
        {
            const double Angle=(I+.5)*PI/4.;
            Ray((X*FMath::Cos(Angle)+Y*FMath::Sin(Angle))*Radius,I/2);
        }
    Sample.Hits=Heights.Num();
    int32 Mask=0;
    for (int32 I=0;I<Heights.Num();++I)
    {
        // Allow the compliant contact face 4 mm (virtual tool parameter).
        if (Sectors[I]==-2 || FMath::Abs(Heights[I]-(Planning?Sample.Highest:0.))>.4) continue;
        ++Sample.Near;
        if(FMath::Abs(Heights[I]-Sample.Highest)<=.15)++Sample.Flat;
        if (Sectors[I]>=0) Mask|=1<<Sectors[I];
    }
    for (int32 Q=0;Q<4;++Q) if (Mask&(1<<Q)) ++Sample.Quadrants;
    return Sample;
}

FTransform FrontWithdrawal(const FTransform& ReleasedFace,const FTransform& Car,const FVector& SeatCenter,double Side,int32 Index)
{
    if(Index==0)return Translated(ReleasedFace,ReleasedFace.GetUnitAxis(EAxis::Z)*8.);
    FTransform Pose=ReleasedFace;
    Pose.SetLocation(SeatCenter+Car.TransformVectorNoScale(FVector(-72.,0.,9.)));
    if(Index>=2)
    {
        const FVector Lane=Car.GetUnitAxis(EAxis::Y)*Side;
        Pose.SetRotation(FRotationMatrix::MakeFromZX(Lane,Car.GetUnitAxis(EAxis::Z)).ToQuat());
        if(Index==3)Pose.AddToTranslation(Lane*150.);
    }
    return Pose;
}

bool FrontWristClears(const AFactoryPhysicsBody& Part,const AFactoryPhysicsBody& Vehicle,
    const FTransform& Mounted,const FTransform& Contact,const AFactoryPhysicsBody* Wrist,const AFactoryCabinArm& Arm,FString& Blocker)
{
    const auto* World=Part.GetWorld();
    const FTransform InSeat=Contact.GetRelativeTransform(Part.VisualPose());
    const FVector Center=Part.ShapeInVisual.GetLocation();
    const FTransform Car=Vehicle.VisualPose();
    TArray<FTransform> Poses;
    const double Side=SeatSide(Part.PartId);
    for(const auto& Point:IngressWaypoints(Part.PartId))
        Poses.Add(SeatPose(Point,Car,Mounted,Center,Side));
    Poses.Add(Mounted);
    const FTransform ReleasedFace=InSeat*Mounted;
    const int32 Unloaded=Poses.Num();
    for(int32 K=0;K<4;++K)
        Poses.Add(FrontWithdrawal(ReleasedFace,Car,Mounted.TransformPosition(Center),Side,K));

    // Reject incompatible elbow or payload geometry before committing a grip.
    // The same solver and physical link checks also run on every live step.
    for(int32 I=0;I<Poses.Num();++I)
    {
        const bool Carry=I<Unloaded;
        const FTransform Face=Carry?InSeat*Poses[I]:Poses[I];
        const FTransform& Payload=Carry?Poses[I]:Mounted;
        if(!Arm.LoadPathClear(FTransform(FVector(0,0,1))*Face,Wrist,Blocker,&Part,&Payload))
        {
            Blocker+=FString::Printf(TEXT(" · 경유점 %d/%d"),I+1,Poses.Num());
            return false;
        }
    }
    FCollisionQueryParams Query(SCENE_QUERY_STAT(FactorySeatWristClearance),false,&Part);
    if(Wrist)Query.AddIgnoredActor(Wrist);
    TArray<FOverlapResult> Hits;
    auto Blocked=[&](const FTransform& Pose,double Axial,const FVector& Extent,double Margin,double StripCenter=0.)
    {
        Hits.Reset();
        World->OverlapMultiByObjectType(Hits,Pose.TransformPosition(FVector(StripCenter,0,Axial)),Pose.GetRotation(),
            FCollisionObjectQueryParams::AllObjects,FCollisionShape::MakeBox(Extent+FVector(Margin)),Query);
        for(const FOverlapResult& Hit:Hits)
        {
            const auto* Component=Hit.GetComponent();
            if(!Component || !Component->IsPhysicsCollisionEnabled())continue;
            const auto Channel=Wrist?Wrist->Body->GetCollisionObjectType():ECC_PhysicsBody;
            if(Component->GetCollisionResponseToChannel(Channel)!=ECR_Block)continue;
            if(Wrist && Wrist->Body->GetCollisionResponseToChannel(Component->GetCollisionObjectType())!=ECR_Block)continue;
            if(const auto* Rigid=Cast<AFactoryPhysicsBody>(Hit.GetActor()))
            {
                Blocker=Rigid->PartId;
                return true;
            }
            // Static shop fixtures can be native meshes without a factory
            // proxy. Only physical, mutually blocking hits count above.
            Blocker=GetNameSafe(Hit.GetActor())+TEXT("/")+Component->GetName();
            return true;
        }
        return false;
    };
    for(int32 I=0;I<Poses.Num();++I)
    {
        const bool Empty=I>=Unloaded;
        const FVector Pivot=Empty?FVector::ZeroVector:Center;
        const auto& Start=I==Unloaded?ReleasedFace:Poses[FMath::Max(0,I-1)];
        const auto& End=Poses[I];
        const double Travel=FVector::Distance(Start.TransformPosition(Pivot),End.TransformPosition(Pivot));
        const double Angle=Start.GetRotation().AngularDistance(End.GetRotation());
        const int32 Steps=FMath::Max(1,FMath::CeilToInt(FMath::Max(Travel/3.,FMath::RadiansToDegrees(Angle)/2.)));
        // Bound the entire swept interval between its midpoint and endpoints.
        // The two boxes circumscribe the real 12×2 cm shoe and 6×26 cm wrist.
        const double Radius=(Empty?0.:(InSeat.GetLocation()-Center).Size())+29.;
        const double Margin=Travel/(2.*Steps)+2.*Radius*FMath::Sin(Angle/(4.*Steps));
        for(int32 J=0;J<Steps;++J)
        {
            const FTransform Interpolated=BlendAtCenter(Start,End,Pivot,(J+.5)/Steps);
            const FTransform Face=Empty?Interpolated:InSeat*Interpolated;
            auto CylinderBlocked=[&](double Axial,double RadiusCm,double HalfLength)
            {
                if(!Blocked(Face,Axial,FVector(RadiusCm,RadiusCm,HalfLength),Margin))return false;
                constexpr int32 Strips=8;
                const double HalfWidth=RadiusCm/Strips;
                for(int32 Strip=0;Strip<Strips;++Strip)
                {
                    const double Mid=-RadiusCm+(2*Strip+1)*HalfWidth;
                    const double Near=FMath::Max(0.,FMath::Abs(Mid)-HalfWidth);
                    const double HalfChord=FMath::Sqrt(RadiusCm*RadiusCm-Near*Near);
                    if(Blocked(Face,Axial,FVector(HalfWidth,HalfChord,HalfLength),Margin,Mid))return true;
                }
                return false;
            };
            const bool PadBlocked=CylinderBlocked(1.,6.,1.);
            if(PadBlocked || CylinderBlocked(15.,3.,13.))
            {
                Blocker+=FString::Printf(TEXT(" · %s · 경유점 %d/%d (%.0f%%) · 차체 좌표 cm %s"),
                    PadBlocked?TEXT("파지 패드"):TEXT("손목"),I+1,Poses.Num(),100.*J/Steps,
                    *Car.InverseTransformPosition(Face.GetLocation()).ToCompactString());
                return false;
            }
        }
    }
    return true;
}

bool ProbeContact(AFactoryPhysicsBody& Part,const FVector& Outward,bool Glass,FTransform& Contact,
    const AFactoryPhysicsBody& Vehicle,const FTransform& Mounted,const AFactoryPhysicsBody* Wrist,
    const AFactoryCabinArm& Arm,const TArray<FVector>& Rejected,FString& Diagnostic,bool Study)
{
    // Query this specific workpiece's cooked collision; unrelated product
    // roots frequently share a CAD origin. Never infer the surface from it.
    const FVector Center = Part.Body->GetComponentLocation();
    const double Radius = Part.Body->Bounds.SphereRadius + 10;
    const FVector Right = FVector::CrossProduct(Outward, FVector::UpVector).GetSafeNormal();
    const FVector Up = FVector::CrossProduct(Right, Outward).GetSafeNormal();
    struct FOption{double Score;FTransform Face;FShoeContact Sample;};
    TArray<FOption,TInlineAllocator<49>> Options;
    FShoeContact Selected;
    const bool FrontSeat=Part.PartId.Contains(TEXT("Seat_Front_")) && !Part.PartId.EndsWith(TEXT("_Row"));
    const TArray<double> Grid=FrontSeat?TArray<double>{0,-4,4,-8,8,-12,12,-16,16,-20,20,-24,24}
        :TArray<double>{0,-8,8,-16,16,-24,24};
    for (double Height : Grid)
    {
        for (double Lateral : Grid)
        {
            // On the line, measure only the taught backrest patch. Explore
            // alternative tooling faces in the isolated commissioning test.
            if(FrontSeat && !Study && (FMath::Abs(Height)>4. || FMath::Abs(Lateral+SeatSide(Part.PartId)*8.)>4.))continue;
            const FVector Aim = Center + Right * Lateral + Up * Height;
            FHitResult Hit;
            FCollisionQueryParams Params;
            if (Part.Body->LineTraceComponent(Hit, Aim + Outward * Radius, Aim - Outward * Radius, Params)
                && FVector::DotProduct(Hit.ImpactNormal, Outward) > .45)
            {
                const FVector Local=Part.VisualPose().InverseTransformPosition(Hit.ImpactPoint);
                if(Rejected.ContainsByPredicate([&](const FVector& P){return FVector::DistSquared(Local,P)<9.;}))continue;
                const FQuat NormalFrame=FRotationMatrix::MakeFromZ(Hit.ImpactNormal).ToQuat();
                const bool Calibrate=FrontSeat && FMath::Abs(Height)<=16. && FMath::Abs(Lateral)<=20.;
                static constexpr double Tilts[][2]={{0,0},{4,0},{-4,0},{0,4},{0,-4},{3,3},{3,-3},{-3,3},{-3,-3}};
                for(int32 K=0;K<(Calibrate?UE_ARRAY_COUNT(Tilts):1);++K)
                {
                    const FQuat Tilt=FQuat(FVector::ForwardVector,FMath::DegreesToRadians(Tilts[K][0]))*
                        FQuat(FVector::RightVector,FMath::DegreesToRadians(Tilts[K][1]));
                    FTransform Face(NormalFrame*Tilt,Hit.ImpactPoint);
                    const FShoeContact Candidate=ProbeShoe(Part,Face,true);
                    if(Candidate.Highest>1.2 || Candidate.Near<3 || Candidate.Quadrants<(Glass?4:2))continue;
                    const bool AuditedPatch=FrontSeat && FMath::Abs(Height)<.01 &&
                        FMath::Abs(Lateral+SeatSide(Part.PartId)*8.)<.01;
                    const double Score=(AuditedPatch?2.:0.)+(FrontSeat?Candidate.Flat*3.:0.)+
                        Candidate.Near+Candidate.Quadrants+Candidate.Hits*.1
                        -Candidate.Highest*2.-FMath::Sqrt(Height*Height+Lateral*Lateral)*.06;
                    Face.AddToTranslation(Face.GetUnitAxis(EAxis::Z)*(Candidate.Highest+.04));
                    Options.Add({Score,Face,Candidate});
                }
            }
        }
    }
    Options.StableSort([](const FOption& A,const FOption& B){return A.Score>B.Score;});
    FString Blocker;
    for(const auto& Option:Options)
    {
        if(FrontSeat && !FrontWristClears(Part,Vehicle,Mounted,Option.Face,Wrist,Arm,Blocker))continue;
        Contact=Option.Face;
        Selected=Option.Sample;
        break;
    }
    if(!Selected.Near && !Blocker.IsEmpty())
        Diagnostic=FString::Printf(TEXT("앞좌석 반입·공구 퇴피 공간 부족 · 접촉면 후보 %d개 · 간섭 설비 %s"),Options.Num(),*Blocker);
    if(!Selected.Near && Blocker.IsEmpty())Diagnostic=TEXT("파지 패드의 유효 접촉면을 측정하지 못했습니다.");
    if (Selected.Near)
        UE_LOG(LogTemp,Display,TEXT("MODULE_PAD_SCAN %s rays=%d/17 sectors=%d crest=%.2fmm point_local_cm=%s normal_local=%s"),
            *Part.PartId,Selected.Near,Selected.Quadrants,Selected.Highest*10.,
            *Part.VisualPose().InverseTransformPosition(Contact.GetLocation()).ToCompactString(),
            *Part.VisualPose().InverseTransformVectorNoScale(Contact.GetUnitAxis(EAxis::Z)).ToCompactString());
    return Selected.Near>0;
}
}

FString FFactorySeatDatumInspection::Failure() const
{
    if(!bValid)return TEXT("좌석 장착점 계측값 또는 기준 좌표계 누락");
    const auto& Point=Points[Worst];
    return FString::Printf(TEXT("좌석 장착점 이탈 · FE %d · 계측 %.2f mm · 물리 %.2f mm"),
        Point.RigidSet,Point.SensedMm,Point.PhysicalMm);
}

void FFactorySeatDatumInspection::AppendPoints(const FString& Type,FVector Offset,const FTransform& InRow,
    TArray<FFactorySeatMountPoint>& Out)
{
    using FDatum=FFactorySeatMountPoint;
    // Front feet are CAD file coordinates from the eight Camry foot/floor
    // nodal rigid sets. Rear cushion hooks are already in the cushion frame.
    static const FDatum Left[]={
        {2100699,{-200.20452,-16.11439,28.93095}}, {2100700,{-199.95899,-59.09911,28.67992}},
        {2100698,{-247.43965,-17.92715,23.98726}}, {2100701,{-245.83445,-58.57109,24.65172}}};
    static const FDatum Right[]={
        {2100704,{-200.11463,16.10468,28.89667}}, {2100703,{-199.99238,59.19116,28.72057}},
        {2100781,{-247.39715,18.01938,23.94488}}, {2100702,{-245.78007,58.65538,24.67512}}};
    static const FDatum Cushion[]={
        {2100101,{10.762413,-27.366180,-4.090988}}, {2100102,{10.753170,27.329068,-4.100802}}};
    TConstArrayView<FDatum> Points;
    if (Type==TEXT("Seat_Front_L")) Points=MakeArrayView(Left);
    else if (Type==TEXT("Seat_Front_R")) Points=MakeArrayView(Right);
    else if (Type==TEXT("Seat_Rear_Cushion")) {Points=MakeArrayView(Cushion);Offset=FVector::ZeroVector;}
    for (const auto& P:Points) Out.Add({P.Set,InRow.TransformPosition(P.Position+Offset)});
}

FFactorySeatDatumInspection FFactorySeatDatumInspection::Measure(const FFactoryChaosPart& Part,
    const AFactoryPhysicsBody* Vehicle,double Clock,double MaxAge)
{
    FFactorySeatDatumInspection Out;
    TArray<FFactorySeatMountPoint> Single;
    TConstArrayView<FFactorySeatMountPoint> Datums=Part.RowDatums;
    if (Datums.IsEmpty())
    {
        if(auto* Module=Part.Rigid.IsValid()&&Part.Rigid->Visual.IsValid()?Cast<AVehicleProcessModule>(Part.Rigid->Visual->GetOwner()):nullptr)
            AppendPoints(Part.Type,Module->MeshOffsetCm,FTransform::Identity,Single);
        Datums=Single;
    }
    Out.Count=Datums.Num();
    if(!Out.Count || Out.Count>UE_ARRAY_COUNT(Out.Points))return Out;
    const double Age=Clock-Part.SampleTime;
    if(!IsValid(Vehicle)||!Part.Rigid.IsValid()||!Part.Rigid->HasFiniteState()||!Vehicle->HasFiniteState()||
        !FMath::IsFinite(Age)||Part.SampleTime<0.||Age<0.||Age>MaxAge||!Part.Measured.IsValid()||
        !Part.MeasuredTarget.IsValid()||!Part.MountInVehicle.IsValid())return Out;
    const FTransform Physical=Part.Rigid->VisualPose(),Installed=Part.MountInVehicle*Vehicle->VisualPose();
    if(!Physical.IsValid()||!Installed.IsValid())return Out;
    for(int32 I=0;I<Out.Count;++I)
    {
        const FVector Local=Datums[I].Position;
        auto& Point=Out.Points[I];
        Point.RigidSet=Datums[I].Set;
        Point.SensedMm=10.*FVector::Distance(Part.Measured.TransformPosition(Local),Part.MeasuredTarget.TransformPosition(Local));
        Point.PhysicalMm=10.*FVector::Distance(Physical.TransformPosition(Local),Installed.TransformPosition(Local));
        if(!FMath::IsFinite(Point.SensedMm)||!FMath::IsFinite(Point.PhysicalMm))return Out;
        if(Point.ErrorMm()>Out.Points[Out.Worst].ErrorMm())Out.Worst=I;
    }
    Out.bValid=true;
    return Out;
}

TArray<FString> FFactoryModuleStation::DefaultPorts(bool Glass)
{
    if(Glass)return {TEXT("module:Windshield"),TEXT("module:RearGlass")};
    TArray<FString> Ports={TEXT("module:Seat_Front_L"),TEXT("module:Seat_Front_R")};
    FFactoryRearSeatParts::Jobs(Ports);
    return Ports;
}
bool FFactoryModuleStation::Handles(const FString& Id)
{
    return Id == TEXT("module:Seat_Front_Row") || Id == TEXT("module:Seat_Rear_Row")
        || Id == TEXT("module:Seat_Front_L") || Id == TEXT("module:Seat_Front_R")
        || (IsRearPiece(Id) && !Id.EndsWith(TEXT("Fixtures")))
        || Id == TEXT("module:Seat_Rear") || Id == TEXT("module:Windshield") || Id == TEXT("module:RearGlass");
}

FTransform FFactoryModuleStation::SupplyPose(const FString& Id, const FTransform& Dock, const FTransform& Mount)
{
    // Separate side racks also leave a clear aisle for the product transfer.
    FVector Offset;
    if (IsGlass(Id))
        // Both racks stay alongside the cabin dock. Extending the rear-glass
        // rack along -X put it inside the upstream wheel robot's supply path.
        Offset = FVector(Id.EndsWith(TEXT("Windshield")) ? 15 : 80, 350, 65);
    else if (Id.EndsWith(TEXT("_Row")))
        Offset=FVector(Id.Contains(TEXT("Seat_Front"))?105.:-45.,-330.,24.);
    else if (IsRearPiece(Id))
    {
        // Two side buffers around the cabin. Distinct nests keep every
        // workpiece supported from startup until its own pickup measurement.
        const bool Bolster=Id.Contains(TEXT("Bolster"));
        const double Aisle=Bolster?235.:Id.Contains(TEXT("Rear_Back"))?460.:620.;
        // Park the bolster bins forward of the rear-door approach corridor.
        Offset=FVector(Bolster?150.:0.,SeatSide(Id)*Aisle,12);
    }
    else Offset = FVector(-48., SeatSide(Id) * 325., 12.);
    return Translated(Mount * Dock, Dock.TransformVectorNoScale(Offset));
}

bool FFactoryModuleStation::Initialize(AActor* Owner, AFactoryPhysicsBody& Vehicle, FFactoryChaosPart& Part)
{
    if (!IsValid(Owner) || !Handles(Part.Id) || !Part.Rigid.IsValid() || !IsValid(Part.Supply)
        || Part.bMounted || !Part.Rigid->Body->IsSimulatingPhysics()) return false;
    auto* Factory=Cast<AFactoryRuntime>(Owner);
    if(!Factory)return false;
    Arm=UsesGlassArm(Part.Id)?Factory->GlassArm.Get():Factory->SeatArm.Get();
    if(!Arm.IsValid()){Error=TEXT("담당 로봇 설비 누락");return false;}
    PartId = Part.Id;
    const bool FrontSeat=PartId.Contains(TEXT("Seat_Front_")) && !PartId.EndsWith(TEXT("_Row"));
    Supply = Part.Measured;
    FTransform Surface;
    const FTransform Car=Vehicle.VisualPose();
    const FTransform Mounted=Part.MountInVehicle*Car;
    const bool bStudy=FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest"));
    auto FindContact=[&](const FVector& Direction){
        Error.Reset();
        const double Started=FPlatformTime::Seconds();
        const bool Found=ProbeContact(*Part.Rigid.Get(),Car.TransformVectorNoScale(Direction),IsGlass(PartId),Surface,
            Vehicle,Mounted,Tool.Get(),*Arm.Get(),RejectedSeatPads,Error,bStudy);
        Part.ContactPlanWallSeconds+=FPlatformTime::Seconds()-Started;
        return Found;
    };
    if(FrontSeat)
    {
        const double Side=SeatSide(PartId);
        const FVector Opening=Mounted.TransformPosition(Part.Rigid->ShapeInVisual.GetLocation())+
            Car.TransformVectorNoScale(FVector(-74.,Side*54.,12.));
        // Search other reachable faces before requesting a tooling change. The
        // chosen face must pass the very same contact, ingress and exit gates.
        const FVector Directions[]={ApproachInVehicle(PartId),FVector(0,Side,0),FVector(1,0,0),FVector(0,-Side,0)};
        FString FirstFailure;
        bool Found=false;
        for(const FVector& Direction:Directions)
        {
            Arm->GuideForearmThrough(Opening,Side);
            if(FindContact(Direction)){Found=true;break;}
            if(FirstFailure.IsEmpty())FirstFailure=Error;
            Arm->ClearAperture();
            if(FindContact(Direction)){Found=true;break;}
            if(!bStudy)break;
        }
        if(!Found)
        {
            const TCHAR* Scope=bStudy?TEXT("4개 접근 방향 × 2개 팔 자세"):TEXT("기준 파지면 · 2개 팔 자세");
            Error=FString::Printf(TEXT("앞좌석 %s 검사 · 첫 간섭 [%s] · 마지막 간섭 [%s]"),
                Scope,*FirstFailure,*Error);
            return false;
        }
    }
    else
    {
        Arm->ClearAperture();
        if(!FindContact(ApproachInVehicle(PartId)))return false;
    }
    GripInPart = Surface.GetRelativeTransform(Part.Rigid->VisualPose());
    // A six cm radius contact shoe, two cm thick. Its lower face is the TCP.
    const FTransform ShoeCenter(FVector(0, 0, 1.));
    ToolInPart = ShoeCenter * GripInPart;
    PickupStandoff = Translated(ToolInPart * Supply, Surface.GetUnitAxis(EAxis::Z) * 12.);
    PickupStandoff.SetScale3D(FVector::OneVector);
    // Traverse with the entire 27 cm wrist above both the roof and this rack.
    // The fixture still collides during every transfer; these are drive goals.
    const double TravelZ = FMath::Max(Vehicle.Body->Bounds.GetBox().Max.Z,
        Part.Rigid->Body->Bounds.GetBox().Max.Z) + 40.;
    AboveSupply = Translated(PickupStandoff,FVector::UpVector *
        FMath::Max(0.,TravelZ-PickupStandoff.GetLocation().Z));
    if (bReusingTool)
    {
        if (!Tool.IsValid() || !Axes.IsValid() || !Tool->HasFiniteState() ||
            UFactoryPhysicsConstraint::Broken(Axes.Get())) return false;
        Reference = Tool->Body->GetComponentTransform();
        PreviousToolPosition = Reference.GetLocation();
        RackDistanceCm = FVector::Distance(PreviousToolPosition,PickupStandoff.GetLocation());
        const double CrossZ = FMath::Max(Reference.GetLocation().Z,AboveSupply.GetLocation().Z);
        AboveSupply.AddToTranslation(FVector::UpVector*(CrossZ-AboveSupply.GetLocation().Z));
        ParkPose = Translated(Reference,FVector::UpVector*(CrossZ-Reference.GetLocation().Z));
        Next(EPhase::RaiseEmpty);
        return true;
    }
    // Initial condition for a freshly initialized shop: parked at the first rack.
    DriveBase=Arm->Home();
    ParkPose=DriveBase;
    AboveSupply.SetLocation(FVector(AboveSupply.GetLocation().X,AboveSupply.GetLocation().Y,
        FMath::Max(DriveBase.GetLocation().Z,AboveSupply.GetLocation().Z)));
    PreviousToolPosition=DriveBase.GetLocation();
    RackDistanceCm=FVector::Dist(PreviousToolPosition,PickupStandoff.GetLocation());
    Reference = DriveBase;

    FActorSpawnParameters Spawn;
    Spawn.Owner = Owner;
    Spawn.ObjectFlags |= RF_Transient;
    Spawn.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    Tool = Owner->GetWorld()->SpawnActor<AFactoryPhysicsBody>(Spawn);
    if (!Tool.IsValid()) return false;
    Tool->PartId = TEXT("module_station/tool");
    // Keep the component origin at the shoe center. Both shapes are cooked
    // below, the symmetric extent is only the broad-phase component envelope.
    const FVector ToolExtent(6,6,27);
    Tool->ConfigureBox(DriveBase, ToolExtent, 12., false);
    auto* Shape = Cast<UFactoryCollisionShape>(Tool->Body.Get());
    auto* MeshAsset = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    if (!Shape || !MeshAsset) return false;
    auto AddCylinder = [&](const FName Name, double Diameter, double Length, double CenterZ)
    {
        auto* Mesh = NewObject<UStaticMeshComponent>(Tool.Get(),Name,RF_Transient);
        Tool->AddInstanceComponent(Mesh);
        Mesh->SetMobility(EComponentMobility::Movable);
        Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Mesh->SetupAttachment(Tool->Body);
        Mesh->SetStaticMesh(MeshAsset);
        Mesh->SetRelativeScale3D(FVector(Diameter,Diameter,Length)/100.);
        Mesh->SetRelativeLocation(FVector(0,0,CenterZ));
        Mesh->RegisterComponent();
    };
    AddCylinder(TEXT("ContactShoe"),12.,2.,0.);
    AddCylinder(TEXT("WristExtension"),6.,26.,14.);
    if (!Shape->UseComponentHulls(Tool->Body, FBox(-ToolExtent,ToolExtent))) return false;
    Tool->Body->SetMassOverrideInKg(NAME_None, 12., true);
    Tool->EnableDynamics(true);
    Axes = AFactoryPhysicsBody::Connect(Owner, Tool->Body, nullptr, DriveBase);
    if (!Axes.IsValid()) return false;
    Axes->SetLinearXLimit(LCM_Free,0);
    Axes->SetLinearYLimit(LCM_Free,0);
    Axes->SetLinearZLimit(LCM_Free,0);
    Axes->SetAngularTwistLimit(ACM_Free,0);
    Axes->SetAngularSwing1Limit(ACM_Free,0);
    Axes->SetAngularSwing2Limit(ACM_Free,0);
    Axes->SetConstraintReferenceFrame(EConstraintFrame::Frame1, FTransform::Identity);
    Axes->SetConstraintReferenceFrame(EConstraintFrame::Frame2, DriveBase);
    Axes->SetLinearDriveAccelerationMode(false);
    Axes->SetLinearPositionDrive(true,true,true);
    Axes->SetLinearVelocityDrive(true,true,true);
    // Effective XYZ axes, 2 kN per axis, finite rotational wrist actuator.
    // Values are demonstration parameters; the motor never writes body poses.
    Axes->SetLinearDriveParams(300000., 6000., 200000.);
    Axes->SetAngularDriveMode(EAngularDriveMode::SLERP);
    Axes->SetAngularDriveAccelerationMode(false);
    Axes->SetOrientationDriveSLERP(true);
    Axes->SetAngularVelocityDriveSLERP(true);
    Axes->SetAngularDriveParams(65000.*10000., 3000.*10000., 1000.*10000.);
    Next(EPhase::RaiseEmpty);
    return true;
}

void FFactoryModuleStation::Next(EPhase NewPhase)
{
    Phase = NewPhase;
    Elapsed = Stable = 0;
    BestGoalDistanceCm=TNumericLimits<double>::Max();
    NoProgressSeconds=0;
    static const TCHAR* Steps[] = {TEXT("빈 공구 상승"),TEXT("다음 공급대 상부로 이동"),TEXT("공급 대기점 하강"),
        TEXT("공급대 접근"),TEXT("접촉·파지 확인"),TEXT("부품 들어 올리기"),
        TEXT("개구부 접근"),TEXT("개구부 통과"),TEXT("장착 자세 정렬"),TEXT("안착 검사"),
        TEXT("그리퍼 해제 후 유지 검사"),TEXT("툴 후퇴"),TEXT("공구 상부 대기"),TEXT("완료"),TEXT("실패")};
    Status = PartId + TEXT(" · ") + Steps[static_cast<uint8>(Phase)];
    UE_LOG(LogTemp,Display,TEXT("MODULE_STATION %s"),*Status);
}

EFactoryModuleStep FFactoryModuleStation::Fail(const FString& Reason)
{
    Error = Status.IsEmpty()?Reason:Status+TEXT(" · ")+Reason;
    Phase = EPhase::Fault;
    Hold();
    return EFactoryModuleStep::Failed;
}

void FFactoryModuleStation::Drive(const FTransform& Goal, double Speed, double Dt)
{
    CommandSpeedLimitCmS=Speed;
    if (!Axes.IsValid() || !Tool.IsValid()) return;
    const FTransform Actual = Tool->Body->GetComponentTransform();
    // Limit command lead so a blocked tool cannot charge the spring over the
    // entire path. The solver transmits motor force/contact to its payload.
    const FVector Step = (Goal.GetLocation()-Reference.GetLocation()).GetClampedToMaxSize(Speed*Dt);
    Reference.SetLocation(Actual.GetLocation() +
        (Reference.GetLocation()+Step-Actual.GetLocation()).GetClampedToMaxSize(bSeatServo?.45:2.));
    const double Angle = Reference.GetRotation().AngularDistance(Goal.GetRotation());
    const double Alpha = Angle > UE_SMALL_NUMBER ? FMath::Min(1.,FMath::DegreesToRadians(bSeatServo?5.:18.)*Dt/Angle) : 1.;
    Reference.SetRotation(FQuat::Slerp(Reference.GetRotation(),Goal.GetRotation(),Alpha).GetNormalized());
    const double Lead=Actual.GetRotation().AngularDistance(Reference.GetRotation());
    if (bSeatServo && Lead>FMath::DegreesToRadians(.8))
        Reference.SetRotation(FQuat::Slerp(Actual.GetRotation(),Reference.GetRotation(),FMath::DegreesToRadians(.8)/Lead).GetNormalized());
    const FTransform Local = Reference.GetRelativeTransform(DriveBase);
    Axes->SetLinearPositionTarget(Local.GetLocation());
    Axes->ConstraintInstance.SetAngularOrientationTarget(Local.GetRotation());
    Tool->Body->WakeAllRigidBodies();
}

void FFactoryModuleStation::Hold()
{
    if (bHoldingStop || !Tool.IsValid() || !Axes.IsValid()) return;
    bHoldingStop = true;
    // Restore finite standstill drive to carry gravity after the run stops
    // feeding compensation forces. Capture the measured pose before holding.
    Axes->SetLinearDriveParams(300000.,6000.,200000.);
    Axes->SetAngularDriveParams(65000.*10000.,3000.*10000.,1000.*10000.);
    bSeatServo=false;
    Reference = Tool->Body->GetComponentTransform();
    Drive(Reference,0.,0.);
}

uint32 FFactoryModuleStation::ToolInstanceId() const
{
    return Tool.IsValid() ? Tool->GetUniqueID() : 0;
}

void FFactoryModuleStation::FinishJob()
{
    check(Phase == EPhase::Done);
    FFactoryModuleStation NextJob;
    NextJob.Arm=Arm;
    NextJob.Tool = Tool;
    NextJob.Axes = Axes;
    NextJob.DriveBase = DriveBase;
    NextJob.bReusingTool = true;
    *this = MoveTemp(NextJob);
}

void FFactoryModuleStation::Clear()
{
    CommandSpeedLimitCmS=0.;ActiveSpeedFraction=1.;
    auto* Axis = Axes.Get();
    AFactoryPhysicsBody::Release(Axis);
    if (Tool.IsValid()) Tool->Destroy();
    if(Arm.IsValid()){Arm->ClearAperture();Arm->DisplayPose(Arm->Home());}
    *this = FFactoryModuleStation();
}

EFactoryModuleStep FFactoryModuleStation::Step(AActor* Owner, AFactoryPhysicsBody& Vehicle,
    FFactoryChaosPart& Part, double Dt, double Clock, double MaxAge, double VacuumPa)
{
    if (Phase == EPhase::Done) return EFactoryModuleStep::Complete;
    if (Phase == EPhase::Fault) return EFactoryModuleStep::Failed;
    if (!Part.Rigid.IsValid() || !Part.Rigid->HasFiniteState()
        || Part.SampleTime < 0 || Clock-Part.SampleTime > MaxAge
        || !Part.Measured.IsValid() || !Part.MeasuredTarget.IsValid() || !FMath::IsFinite(Dt) || Dt <= 0)
        return Fail(Part.Id + TEXT(" · 부품/계측 상태 무효"));
    if (PartId.IsEmpty() && !Initialize(Owner, Vehicle, Part))
        return Fail(Error.IsEmpty()?FString(TEXT("공급 지지·패드 접촉면·구동기 초기화 실패")):FString(Error));
    if (PartId != Part.Id || !Tool.IsValid() || !Axes.IsValid() || !Tool->HasFiniteState())
        return Fail(TEXT("작업 부품 또는 구동기 소실"));
    const auto MeasuredShoe=Tool->Body->GetComponentTransform();
    if(!Arm.IsValid() || !Arm->Tracks(MeasuredShoe))
        return Fail(TEXT("측정된 손목이 설비 가동 범위를 벗어났습니다."));
    Arm->DisplayPose(MeasuredShoe);
    FString Obstacle;
    if(!Arm->LoadPathClear(MeasuredShoe,Tool.Get(),Obstacle))return Fail(TEXT("로봇 링크 간섭 · ")+Obstacle);
    const auto ContactDetails = [&]()
    {
        const auto& Rigid=*Part.Rigid.Get();
        if (Rigid.LastContactTimeSeconds<0) return FString(TEXT("기록된 접촉 없음"));
        const auto Frame=Vehicle.VisualPose();
        const auto Point=Frame.InverseTransformPosition(Rigid.LastContactWorldCm);
        const auto Normal=Frame.InverseTransformVectorNoScale(Rigid.LastContactNormalWorld);
        const double Age=Rigid.GetWorld()->GetTimeSeconds()-Rigid.LastContactTimeSeconds;
        const auto Delta=Part.Measured.GetRelativeTransform(Part.MeasuredTarget);
        return FString::Printf(TEXT("%s · 차체 좌표 cm %s · 법선 %s · %.2f s 전 · 장착 오프셋 cm %s/회전 %s"),
            *Rigid.LastContact,*Point.ToCompactString(),*Normal.ToCompactString(),Age,
            *Delta.GetTranslation().ToCompactString(),*Delta.Rotator().ToCompactString());
    };
    const double Now=Owner->GetWorld()->GetTimeSeconds();
    const double ToolContactAge=Tool->LastContactTimeSeconds<0.?-1.:FMath::Max(0.,Now-Tool->LastContactTimeSeconds);
    const bool FreshWristObstacle=ToolContactAge>=0. && ToolContactAge<.2 && Tool->LastContact!=Part.Id;
    const auto ToolContactDetails=[&]()
    {
        if(ToolContactAge<0.)return FString(TEXT("툴 접촉 기록 없음"));
        const FTransform Frame=Vehicle.VisualPose();
        return FString::Printf(TEXT("%s · %.3f s 전 · %s · 차체 좌표 cm %s · 법선 %s"),*Tool->LastContact,ToolContactAge,
            FreshWristObstacle?TEXT("최근 외부 장애물"):Tool->LastContact==Part.Id?TEXT("파지 부품"):TEXT("과거 접촉"),
            *Frame.InverseTransformPosition(Tool->LastContactWorldCm).ToCompactString(),
            *Frame.InverseTransformVectorNoScale(Tool->LastContactNormalWorld).ToCompactString());
    };
    Elapsed += Dt;
    const auto& SeatRoute=IngressWaypoints(PartId);
    const bool Backrest=PartId.Contains(TEXT("Seat_Rear_Back"));
    const int32 BackrestLead=SeatRoute.Num()-3;
    const bool PrecisionBack=Backrest && ((Phase==EPhase::Traverse&&SeatWaypoint>=BackrestLead)
        || Phase==EPhase::Upright||Phase==EPhase::Seat);
    const double PhaseRate=Phase>=EPhase::Retreat?Part.Settings.Return:
        (Phase==EPhase::Approach||Phase==EPhase::Seat)?Part.Settings.Approach:Part.Settings.Travel;
    ActiveSpeedFraction=PhaseRate;
    if (Elapsed > (PrecisionBack?240.:45.)/PhaseRate)
        return Fail(FString::Printf(TEXT("이동 시간 초과 · 오차 %.1f mm · 부품 접촉 %s · 툴 접촉 %s"),
            Part.ErrorMm,*ContactDetails(),*ToolContactDetails()));
    const bool Glass = IsGlass(PartId);
    const bool SeatSet = PartId.EndsWith(TEXT("_Row"));
    const bool Held = Phase >= EPhase::Lift && Phase <= EPhase::Seat;
    // Four 30 mm vacuum cups; the collision/pose model uses one equivalent contact shoe.
    // Seat clamp and bolted interface use finite aggregate capacities.
    const double CapacityN = Glass ? FMath::Min(VacuumPa,Part.Settings.VacuumPa) * 4. * PI * .03 * .03 : Part.Settings.GripN*Part.Settings.Friction;
    if (Held)
    {
        if (UFactoryPhysicsConstraint::Broken(Part.Grip) || !FMath::IsFinite(CapacityN) || CapacityN <= 0)
            return Fail(FString::Printf(TEXT("파지 연결 또는 유지력 소실 · 경유점 %d · 파지 최대 충격량 %.2f N·s/%.2f N·m·s · 부품 접촉 %s · 툴 접촉 %s"),
                SeatWaypoint,PeakGripLinearImpulseNs,PeakGripAngularImpulseNms,*ContactDetails(),*ToolContactDetails()));
        FVector Linear,Angular;
        Part.Grip->GetConstraintForce(Linear,Angular);
        PeakGripLinearImpulseNs=FMath::Max(PeakGripLinearImpulseNs,Linear.Size()/100.);
        PeakGripAngularImpulseNms=FMath::Max(PeakGripAngularImpulseNms,Angular.Size()/10000.);
    }
    const bool FrontDocking=Held && PartId.Contains(TEXT("Seat_Front")) &&
        ((Phase==EPhase::Traverse && SeatWaypoint>=SeatRoute.Num()-3) || Phase>=EPhase::Upright);
    const bool Seating=Held && (FrontDocking || PrecisionBack || Phase>=EPhase::Upright || (Phase==EPhase::Traverse && Part.ErrorMm<100.));
    if (Seating)
    {
        // Vertical gravity feed-forward and a separate finite correction budget
        // approximate a load-limited Cartesian manipulator. All wrench is applied
        // to the actual wrist. The part receives it through the finite grip.
        const double Gravity=FMath::Abs(Owner->GetWorld()->GetGravityZ());
        const double WeightN=Part.Rigid->MassKg*Gravity/100.;
        const FVector ToolCOM=Tool->Body->GetCenterOfMass();
        const FVector PartCOM=Part.Rigid->Body->GetCenterOfMass();
        const FVector PartLift=FVector::UpVector*Part.Rigid->MassKg*Gravity;
        const double MomentNm=FVector::CrossProduct(PartCOM-ToolCOM,PartLift).Size()/10000.;
        const double ForceRoom=CapacityN*.8-WeightN;
        const double TorqueRoom=CapacityN*.20*.8-MomentNm;
        if (ForceRoom<=0 || TorqueRoom<=0)
            return Fail(FString::Printf(TEXT("정적 하중 여유 부족 · 중량 %.1f N · 손목 모멘트 %.1f Nm"),WeightN,MomentNm));
        const double AxisN=FMath::Min(ForceRoom*.5/FMath::Sqrt(3.),200.);
        const double TorqueNm=FMath::Min(TorqueRoom*.65,120.);
        if (!bSeatServo || FMath::Abs(AxisN-SeatAxisLimitN)>.5 || FMath::Abs(TorqueNm-SeatTorqueLimitNm)>.1)
        {
            SeatAxisLimitN=AxisN; SeatTorqueLimitNm=TorqueNm;
            Axes->SetLinearDriveParams(140000.,4500.,AxisN*100.);
            Axes->SetAngularDriveParams(10000.*10000.,1000.*10000.,TorqueNm*10000.);
        }
        Tool->Body->AddForce(FVector::UpVector*Tool->MassKg*Gravity);
        Tool->Body->AddForceAtLocation(PartLift,PartCOM);
    }
    else if (bSeatServo)
    {
        Axes->SetLinearDriveParams(300000.,6000.,200000.);
        Axes->SetAngularDriveParams(65000.*10000.,3000.*10000.,1000.*10000.);
    }
    bSeatServo=Seating;
    if(SeatSet && Held && !Seating)
    {
        // Counterbalance the single-sided mass on the wrist throughout the
        // carry, including the first lift. The load still hangs on its joint.
        const double Gravity=FMath::Abs(Owner->GetWorld()->GetGravityZ());
        const FVector PayloadLift=FVector::UpVector*Part.Rigid->MassKg*Gravity;
        const FVector ArmToLoad=Part.Rigid->Body->GetCenterOfMass()-Tool->Body->GetCenterOfMass();
        if(PayloadLift.Size()>CapacityN*80. || FVector::CrossProduct(ArmToLoad,PayloadLift).Size()>CapacityN*.20*8000.)
            return Fail(TEXT("시트 세트 하중 또는 손목 모멘트가 치구 허용 범위를 초과했습니다."));
        Tool->Body->AddForce(FVector::UpVector*Tool->MassKg*Gravity);
        Tool->Body->AddForceAtLocation(PayloadLift,Part.Rigid->Body->GetCenterOfMass());
    }
    const FTransform Actual = Tool->Body->GetComponentTransform();
    const FVector Out = Vehicle.VisualPose().TransformVectorNoScale(ApproachInVehicle(PartId));
    if (Phase <= EPhase::RackStandoff)
    {
        MeasuredRackTravelCm += FVector::Distance(PreviousToolPosition,Actual.GetLocation());
        PreviousToolPosition = Actual.GetLocation();
    }
    const FTransform Target = Part.MeasuredTarget;
    FTransform Goal;
    if (Held && (DampingTime > 0 || Part.SpeedMps > .85))
    {
        if (DampingTime <= 0)
        {
            if (++DampingAttempts > 2 || Part.SpeedMps > 1.5) return Fail(TEXT("외란 복구 범위 초과"));
            Reference = Actual;
        }
        DampingTime += Dt;
        Drive(Reference,0,Dt);
        CalmTime = Stationary(*Tool.Get()) && Stationary(*Part.Rigid.Get()) ? CalmTime+Dt : 0.;
        if (CalmTime >= .25) { DampingTime = CalmTime = 0; }
        else if (DampingTime > 4) return Fail(TEXT("외란 감쇠 시간 초과"));
        return EFactoryModuleStep::Running;
    }
    if (Phase >= EPhase::Retain && UFactoryPhysicsConstraint::Broken(Part.Mount))
        return Fail(TEXT("장착 연결 유지 실패"));
    const bool RearPiece = IsRearPiece(PartId);
    const bool GuidedBolster=PartId.Contains(TEXT("Seat_Rear_Bolster"));
    const bool RearPane=PartId.EndsWith(TEXT("RearGlass"));
    const double Side = SeatSide(PartId);
    const FVector PartCenter = Part.Rigid->ShapeInVisual.GetLocation();
    const FVector Vertical=Vehicle.VisualPose().GetUnitAxis(EAxis::Z);
    const FVector CenterDelta=Part.Measured.TransformPosition(PartCenter)-Target.TransformPosition(PartCenter);
    const double AxialCm=FVector::DotProduct(CenterDelta,Vertical);
    const double CrossTrackCm=(CenterDelta-AxialCm*Vertical).Size();
    const double AttitudeDeg=FMath::RadiansToDegrees(Part.Measured.GetRotation().AngularDistance(Target.GetRotation()));
    const bool BracketAligned=CrossTrackCm<=.05 && AttitudeDeg<=.10;
    const bool PrecisionBolster=GuidedBolster && (Phase==EPhase::Upright || Phase==EPhase::Seat);
    const bool GuidedPath=PrecisionBack || (RearPane && Phase>=EPhase::Traverse && Phase<=EPhase::Seat);
    // Verified lower bounds on continuous source-surface clearance, in cm,
    // for each curved backrest segment (installed neighbors and brackets).
    // Bound angular error by the furthest possible point on this workpiece.
    const bool LeftBack=PartId.EndsWith(TEXT("_L"));
    // Smaller of raw CAD and collision proxy swept lower bounds. The
    // left backrest uses the locally surface-preserving return geometry.
    double GapCm=Phase>=EPhase::Upright ? (LeftBack?.030:.019) :
        SeatWaypoint>=BackrestLead+2 ? (LeftBack?.020:.030) : (LeftBack?.25:.030);
    if (PrecisionBack && !LeftBack && Phase==EPhase::Traverse && SeatWaypoint==BackrestLead+1)
    {
        // Simultaneous lower bounds from the original surfaces and the cooked
        // sweeps with the left backrest installed. Start narrowing five percent
        // before each tighter interval so its bound is met on entry.
        if (GuideFraction<.30)
            GapCm=FMath::Lerp(.20,.10,FMath::Clamp((GuideFraction-.25)/.05,0.,1.));
        else if (GuideFraction<.70)
            GapCm=FMath::Lerp(.10,.05,FMath::Clamp((GuideFraction-.65)/.05,0.,1.));
        else
            GapCm=FMath::Lerp(.05,.03,FMath::Clamp((GuideFraction-.85)/.05,0.,1.));
    }
    const double RadiusCm=FMath::Max(1.,Part.Rigid->Body->GetUnscaledBoxExtent().Size());
    const double PathCenterLimitCm=PrecisionBack?FMath::Min(.025,.16*GapCm):.025;
    const double PathAngleLimitDeg=PrecisionBack?FMath::Min(.038,FMath::RadiansToDegrees(.20*GapCm/RadiusCm)):.038;
    // Compliance is measured from the wrist AND carried workpiece each sample.
    // Limit correction relative to the captured frame so a bad reading can't
    // cause an unlimited movement or substitute for a secure grip.
    FTransform LoadedTCP=ToolInPart;
    if (FrontDocking || Phase==EPhase::Seat || PrecisionBolster || GuidedPath)
    {
        const FTransform CurrentTCP=Actual.GetRelativeTransform(Part.Measured);
        LoadedTCP.AddToTranslation((CurrentTCP.GetTranslation()-ToolInPart.GetTranslation()).GetClampedToMaxSize(2.));
        const double Angle=ToolInPart.GetRotation().AngularDistance(CurrentTCP.GetRotation());
        if (Angle>UE_SMALL_NUMBER)
            LoadedTCP.SetRotation(FQuat::Slerp(ToolInPart.GetRotation(),CurrentTCP.GetRotation(),
                FMath::Min(1.,FMath::DegreesToRadians(1.5)/Angle)).GetNormalized());
    }
    double Speed = 30.;
    switch (Phase)
    {
        case EPhase::RaiseEmpty:
        case EPhase::Park:
            Goal = ParkPose;
            break;
        case EPhase::CrossAisle:
            Goal = AboveSupply;
            Speed = 40.;
            break;
        case EPhase::RackStandoff:
            Goal = PickupStandoff;
            break;
        case EPhase::Approach:
        case EPhase::Capture:
            Goal = ToolInPart * Part.Measured;
            Speed = 6.;
            break;
        case EPhase::Lift:
            Goal = ToolInPart * Translated(Supply,FVector(0,0,RearPiece?130.:16.));
            break;
        case EPhase::Entry:
        {
            const FTransform Entry = Glass ? Translated(Target,Out*65.)
                : SeatPose(SeatRoute[0],Vehicle.VisualPose(),Target,PartCenter,Side);
            Goal = ToolInPart * (RearPiece?Translated(Entry,FVector(0,0,130)):Entry);
            break;
        }
        case EPhase::Traverse:
        {
            const FTransform Inside = RearPane ? SeatPose(RearPaneApproach[SeatWaypoint],Vehicle.VisualPose(),Target,PartCenter,Side)
                : Glass ? Translated(Target,Out*8.)
                : SeatPose(SeatRoute[SeatWaypoint],Vehicle.VisualPose(),Target,PartCenter,Side);
            Goal = LoadedTCP * Inside;
            Speed = 14.;
            break;
        }
        case EPhase::Upright:
            Goal = LoadedTCP * (RearPane ? SeatPose(RearPaneApproach.Last(),Vehicle.VisualPose(),Target,PartCenter,Side) : (RearPiece || SeatSet || PartId.Contains(TEXT("Seat_Front_"))) ?
                SeatPose(SeatRoute.Last(),Vehicle.VisualPose(),Target,PartCenter,Side):
                Translated(Target,Glass ? Out*5. : FVector(0,0,5)));
            Speed = 7.;
            break;
        case EPhase::Seat:
        {
            Goal = LoadedTCP * Target;
            Speed = 3.;
            if (GuidedBolster && !bBackingOff)
            {
                // 0.44 degrees at the loaded part brought the lower side bracket
                // inside the two 0.2 mm contact skins in the source CAD audit.
                // First center the part at +20 mm. Only lower the finite-force
                // wrist while measured center and attitude stay in that corridor.
                Speed=.8;
                if (BracketAligned)
                    BolsterDescentHeightCm=FMath::Max3(0.,BolsterDescentHeightCm-Speed*Dt,AxialCm-.05);
                else
                    BolsterDescentHeightCm=FMath::Max(BolsterDescentHeightCm,AxialCm);
                Goal=LoadedTCP*Translated(Target,Vertical*BolsterDescentHeightCm);
            }
            break;
        }
        case EPhase::Retain:
            Goal = ReleasePose;
            break;
        case EPhase::Retreat:
            if (RearPiece)
            {
                const FVector Lane=Vehicle.VisualPose().GetUnitAxis(EAxis::Y)*Side;
                const FVector Forward=Vehicle.VisualPose().GetUnitAxis(EAxis::X);
                const FVector Inside=Out*7.+Forward*22.;
                Goal=Translated(ReleasePose,RetreatWaypoint==0?Out*7.:
                    RetreatWaypoint==1?Inside:Inside+Lane*160.);
            }
            else if (PartId.Contains(TEXT("Seat_Front_")) && !SeatSet)
            {
                const FTransform Face=FTransform(FVector(0,0,-1))*ReleasePose;
                Goal=FTransform(FVector(0,0,1))*FrontWithdrawal(Face,Vehicle.VisualPose(),
                    Target.TransformPosition(PartCenter),Side,RetreatWaypoint);
            }
            else Goal = Translated(ReleasePose,Out*(Glass?35.:145.));
            break;
        default:
            return Fail(TEXT("정의되지 않은 공정 단계"));
    }
    Goal.SetScale3D(FVector::OneVector);
    if(SeatSet && Held)
        Speed=FMath::Min(Speed,FMath::Clamp(12.*Elapsed,1.,18.));
    if (bBackingOff)
    {
        // Return the carried workpiece to the last independently measured,
        // settled lead-in. This can be a horizontal entry around a seat
        // bracket or a surface-normal glazing entry, in either vehicle pose.
        const FTransform VehicleNow=Vehicle.VisualPose();
        const FTransform Previous=LeadInPartInVehicle*VehicleNow;
        const FTransform Start=RetryStartPartInVehicle*VehicleNow;
        const FVector Origin=Start.TransformPosition(PartCenter);
        const FVector Segment=Previous.TransformPosition(PartCenter)-Origin;
        const FVector Moved=Part.Rigid->VisualPose().TransformPosition(PartCenter)-Origin;
        const double Separated=FVector::DotProduct(Moved,Segment.GetSafeNormal());
        const bool Cleared=Part.Rigid->LastContact!=RetryCollider
            || Owner->GetWorld()->GetTimeSeconds()-Part.Rigid->LastContactTimeSeconds>.15;
        const FTransform BackoffGoal=LeadInToolInVehicle*VehicleNow;
        Drive(BackoffGoal,2.,Dt);
        const bool AtLeadIn=Close(Part.Measured,Previous,.55,1.) &&
            Part.Rigid->InCaptureRegion(FTransform::Identity,Previous,.55,1.) &&
            Close(Actual,BackoffGoal,.65,1.) && Stationary(*Tool.Get()) && Stationary(*Part.Rigid.Get());
        Stable=AtLeadIn && Separated>=FMath::Max(0.,Segment.Size()-.55) && Cleared ? Stable+Dt : 0.;
        if (Stable>=.25)
        {
            bBackingOff=false;
            DockPositionIntegralCm=DockRotationIntegralRad=FVector::ZeroVector;
            if (GuidedBolster) BolsterDescentHeightCm=FMath::Max(AxialCm,0.);
            if (GuidedPath) GuideFraction=0.;
            Elapsed=Stable=NoProgressSeconds=0;
            BestGoalDistanceCm=TNumericLimits<double>::Max();
            UE_LOG(LogTemp,Display,TEXT("MODULE_BACKOFF_CLEARED %s travelled=%.1fmm segment=%.1fmm"),
                *PartId,Separated*10.,Segment.Size()*10.);
        }
        else if (Elapsed>RetryTimeout)
            return Fail(FString::Printf(TEXT("이전 진입 자세로 물리 후퇴 실패 · 실제 이탈 %.1f/%.1f mm · 후퇴 오차 %.1f mm · 원접촉 %s · 현재 %s"),
                Separated*10.,Segment.Size()*10.,FVector::Distance(Previous.GetLocation(),Part.Measured.GetLocation())*10.,
                *RetryCause,*ContactDetails()));
        return EFactoryModuleStep::Running;
    }
    // The guidance waypoint tracks the load. Evaluate progress against the
    // fixed job pose rather than the sub-millimetre servo target.
    const bool FollowingGuide=GuidedPath && ((Phase==EPhase::Traverse && SeatWaypoint>(RearPane?0:BackrestLead))||Phase==EPhase::Seat);
    const FTransform GuidedPartGoal=(GuidedPath || FrontDocking) ? LoadedTCP.Inverse()*Goal : FTransform::Identity;
    FTransform GuideStart=GuidedPartGoal;
    if(FollowingGuide)
    {
        const auto& Guide=RearPane?RearPaneApproach:SeatRoute;
        const int32 StartIndex=Phase==EPhase::Seat?Guide.Num()-1:SeatWaypoint-1;
        GuideStart=SeatPose(Guide[StartIndex],Vehicle.VisualPose(),Target,PartCenter,Side);
    }
    const FTransform GuideTarget=FollowingGuide?BlendAtCenter(GuideStart,GuidedPartGoal,PartCenter,GuideFraction):GuidedPartGoal;
    const double GuideTrackingCm=GuidedPath?FVector::Distance(Part.Measured.TransformPosition(PartCenter),GuideTarget.TransformPosition(PartCenter)):0.;
    const double GuideTrackingDeg=GuidedPath?FMath::RadiansToDegrees(Part.Measured.GetRotation().AngularDistance(GuideTarget.GetRotation())):0.;
    double GoalDistance=FVector::Distance(Actual.GetLocation(),Goal.GetLocation())+
        12.*Actual.GetRotation().AngularDistance(Goal.GetRotation());
    if(PrecisionBolster)
        GoalDistance=CrossTrackCm+FMath::Abs(AxialCm-(Phase==EPhase::Upright?2.:0.))+FMath::DegreesToRadians(AttitudeDeg)*45.;
    else if(GuidedPath || FrontDocking)
        GoalDistance=FVector::Distance(Part.Measured.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter))+
            RadiusCm*Part.Measured.GetRotation().AngularDistance(GuidedPartGoal.GetRotation());
    const double SignificantProgressCm=GuidedPath?FMath::Min(.02,.5*PathCenterLimitCm):.02;
    // At a change of corridor width the load can move back to the new segment
    // start before travelling towards its end. Measure that alignment against
    // the currently commanded guide. Each advance below requires an actual
    // fresh load measurement within both limits and has a bounded lookahead.
    const bool InsideGuide=FollowingGuide && GuideTrackingCm<=PathCenterLimitCm && GuideTrackingDeg<=PathAngleLimitDeg;
    const bool AdvancingGuide=InsideGuide && GuideFraction<1.;
    const double ProgressDistance=FollowingGuide && GuideFraction<1.
        ?GuideTrackingCm+RadiusCm*FMath::DegreesToRadians(GuideTrackingDeg):GoalDistance;
    if(AdvancingGuide || ProgressDistance<BestGoalDistanceCm-SignificantProgressCm)
    {
        BestGoalDistanceCm=AdvancingGuide?TNumericLimits<double>::Max():ProgressDistance;
        NoProgressSeconds=0;
    }
    else NoProgressSeconds+=Dt;
    if (NoProgressSeconds>3. && Phase!=EPhase::Retain)
    {
        if(Phase==EPhase::Capture && PartId.Contains(TEXT("Seat_Front_")) && !SeatSet && RejectedSeatPads.Num()<4)
        {
            const FTransform Pad=FTransform(FVector(0,0,-1))*Actual;
            const auto Reading=ProbeShoe(*Part.Rigid.Get(),Pad,false);
            UE_LOG(LogTemp,Display,TEXT("MODULE_GRIP_REPROBE %s contacts=%d sectors=%d gap_mm=%.2f"),
                *PartId,Reading.Near,Reading.Quadrants,GoalDistance*10.);
            RejectedSeatPads.Add(GripInPart.GetLocation());
            bBackingAwayFromPad=true;
            Next(EPhase::RackStandoff);
            return EFactoryModuleStep::Running;
        }
        // Only a small seated offset is recoverable. Back out under load
        // along the most recent physical approach, then repeat the same real
        // surface/fit checks. A remote blockage cannot create a connection.
        if (Phase==EPhase::Seat && bHasLeadIn && ContactRetries==0 && Part.ErrorMm<12. && Held)
        {
            ++ContactRetries;
            RetryStartPartInVehicle=Part.Rigid->VisualPose().GetRelativeTransform(Vehicle.VisualPose());
            const double BackoffCm=FVector::Distance(LeadInPartInVehicle.TransformPosition(PartCenter),
                RetryStartPartInVehicle.TransformPosition(PartCenter));
            const double BackoffDegrees=FMath::RadiansToDegrees(LeadInPartInVehicle.GetRotation().AngularDistance(RetryStartPartInVehicle.GetRotation()));
            RetryTimeout=FMath::Min(25.,4.+2.*FMath::Max(BackoffCm/2.,BackoffDegrees/5.));
            RetryCollider=Part.Rigid->LastContact;
            RetryCause=FString::Printf(TEXT("장착 오차 %.2f mm · %s"),Part.ErrorMm,*ContactDetails());
            bBackingOff=true;
            Stable=Elapsed=0;
            UE_LOG(LogTemp,Display,TEXT("MODULE_BACKOFF_START %s %s distance=%.1fmm"),*PartId,*RetryCause,BackoffCm*10.);
            return EFactoryModuleStep::Running;
        }
        FString Alignment;
        if(FrontDocking)Alignment=FString::Printf(TEXT(" · 앞좌석 중심 추종 %.2f mm/회전 %.3f°"),
            10.*FVector::Dist(Part.Measured.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter)),
            FMath::RadiansToDegrees(Part.Measured.GetRotation().AngularDistance(GuidedPartGoal.GetRotation())));
        if(PrecisionBolster)Alignment=FString::Printf(TEXT(" · 가이드 횡오차 %.2f mm · 높이 %.2f mm · 경사 %.3f°"),CrossTrackCm*10.,AxialCm*10.,AttitudeDeg);
        if(GuidedPath)Alignment=FString::Printf(TEXT(" · 진입 %.1f%% · 부품 추종 %.3f/%.3f mm · 회전 %.4f/%.4f°"),
            GuideFraction*100.,GuideTrackingCm*10.,PathCenterLimitCm*10.,GuideTrackingDeg,PathAngleLimitDeg);
        if(FrontDocking || GuidedPath)
        {
            const FTransform WorldToGrip=Actual.GetRelativeTransform(Part.Measured);
            const FVector LinearDemand=DriveBase.InverseTransformVectorNoScale(1400.*(Reference.GetLocation()-Actual.GetLocation())
                -45.*Tool->Body->GetPhysicsLinearVelocity());
            const FVector AngularDemand=10000.*SmallRotationVector(Reference.GetRotation()*Actual.GetRotation().Inverse())
                -1000.*Tool->Body->GetPhysicsAngularVelocityInRadians();
            Alignment+=FString::Printf(TEXT(" · 손목 명령-실제 %.2f mm/%.4f° · 적분 %.3f mm/%.4f° · 파지 변형 %.2f mm/%.3f° · 추정 보정 명령 %.1f N(최대축)/%.1f Nm"),
                10.*FVector::Dist(Reference.GetLocation(),Actual.GetLocation()),
                FMath::RadiansToDegrees(Reference.GetRotation().AngularDistance(Actual.GetRotation())),
                10.*DockPositionIntegralCm.Size(),FMath::RadiansToDegrees(DockRotationIntegralRad.Size()),
                10.*FVector::Dist(WorldToGrip.GetLocation(),ToolInPart.GetLocation()),
                FMath::RadiansToDegrees(WorldToGrip.GetRotation().AngularDistance(ToolInPart.GetRotation())),
                LinearDemand.GetAbsMax(),AngularDemand.Size());
        }
        return Fail(FString::Printf(TEXT("%s · 경유점 %d · 제어 잔차 %.1f mm · 부품 %.1f mm%s · 보정 한도 %.0f N/축, %.1f Nm · 파지 최대 충격량 %.2f N·s/%.2f N·m·s · 접촉 %s / %s"),
            bSeatServo?TEXT("저하중 안착 중 정지"):TEXT("수렴 정지"),SeatWaypoint,GoalDistance*10.,Part.ErrorMm,*Alignment,
            SeatAxisLimitN,SeatTorqueLimitNm,PeakGripLinearImpulseNs,PeakGripAngularImpulseNms,
            *(ContactRetries?ContactDetails()+TEXT(" · 최초 ")+RetryCause:ContactDetails()),*ToolContactDetails()));
    }
    FTransform Command=Goal;
    if(FollowingGuide)
    {
        if(InsideGuide)
        {
            const double Cm=FVector::Distance(GuideStart.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter));
            const double Degrees=FMath::RadiansToDegrees(GuideStart.GetRotation().AngularDistance(GuidedPartGoal.GetRotation()));
            // Cap both the time-based feed (1 cm/s, 0.8 deg/s) and position
            // look-ahead. If actual tracking departs the corridor, hold the
            // current waypoint and continue applying bounded corrective force.
            const double LinearLeadCm=PrecisionBack?FMath::Min(.02,.22*GapCm):.02;
            const double AngleLeadDeg=PrecisionBack?FMath::Min(.015,FMath::RadiansToDegrees(.16*GapCm/RadiusCm)):.015;
            const double Segments=FMath::Max(Cm/FMath::Min(Dt,LinearLeadCm),Degrees/FMath::Min(Dt*.8,AngleLeadDeg));
            GuideFraction=FMath::Min(1.,GuideFraction+1./FMath::Max(1.,Segments));
        }
        Command=LoadedTCP*BlendAtCenter(GuideStart,GuidedPartGoal,PartCenter,GuideFraction);
    }
    const bool CarryingSeat=!Glass && Held && Phase>=EPhase::Entry && Phase<=EPhase::Upright && !PrecisionBolster && !PrecisionBack;
    if (CarryingSeat)
    {
        // Synchronise translation and rotation about the measured workpiece
        // centre. Interpolating only the TCP sweeps a long seat edge along a
        // different arc from the collision-checked workpiece path.
        const FTransform From=Part.Measured, To=LoadedTCP.Inverse()*Goal;
        const FVector Start=From.TransformPosition(PartCenter), End=To.TransformPosition(PartCenter);
        const double Duration=FMath::Max(FVector::Distance(Start,End)/Speed,
            From.GetRotation().AngularDistance(To.GetRotation())/FMath::DegreesToRadians(12.));
        const double Blend=Duration>UE_SMALL_NUMBER?FMath::Min(1.,.18/Duration):1.;
        FTransform NextPart=From;
        NextPart.SetRotation(FQuat::Slerp(From.GetRotation(),To.GetRotation(),Blend).GetNormalized());
        NextPart.SetTranslation(FMath::Lerp(Start,End,Blend)-NextPart.TransformVector(PartCenter));
        Command=LoadedTCP*NextPart;
    }
    if(FrontDocking || PrecisionBolster || GuidedPath)
    {
        // An unloaded contact-free prealignment can still settle ~0.12 deg off
        // target due to wrist/grip compliance. Relative TCP compensation alone
        // cannot reject a common tool + part attitude bias. Close a slow outer
        // loop on the sensed PART, keeping the same force/torque/command caps.
        FTransform CommandedPart=LoadedTCP.Inverse()*Command;
        const FVector WantedCenter=CommandedPart.TransformPosition(PartCenter);
        const FVector PositionError=WantedCenter-Part.Measured.TransformPosition(PartCenter);
        const FVector RotVector=SmallRotationVector(CommandedPart.GetRotation()*Part.Measured.GetRotation().Inverse());
        const double Angle=RotVector.Size();
        if(PositionError.Size()<=.8 && Angle<=FMath::DegreesToRadians(1.5))
        {
            const bool SurfaceContact=Part.Rigid->LastContactTimeSeconds>=0 && Part.Rigid->LastContact!=Tool->PartId
                && Owner->GetWorld()->GetTimeSeconds()-Part.Rigid->LastContactTimeSeconds<.2;
            if(!SurfaceContact && !FreshWristObstacle)
            {
                // Estimate the uncapped command of the configured inner drive
                // in N and Nm; never interpret the solver's impulse as force.
                // At saturation permit integral unwinding, not further loading.
                const FVector SpringN=1400.*(Reference.GetLocation()-Actual.GetLocation())-45.*Tool->Body->GetPhysicsLinearVelocity();
                const bool LinearLimit=DriveBase.InverseTransformVectorNoScale(SpringN).GetAbsMax()>=.85*SeatAxisLimitN;
                const FVector SpringNm=SmallRotationVector(Reference.GetRotation()*Actual.GetRotation().Inverse())*10000.
                    -1000.*Tool->Body->GetPhysicsAngularVelocityInRadians();
                if(!LinearLimit || FVector::DotProduct(PositionError,SpringN)<=0.)
                    DockPositionIntegralCm=(DockPositionIntegralCm+PositionError*(.75*Dt)).GetClampedToMaxSize(.12);
                if(SpringNm.Size()<.85*SeatTorqueLimitNm || FVector::DotProduct(RotVector,SpringNm)<=0.)
                    DockRotationIntegralRad=(DockRotationIntegralRad+RotVector*(.75*Dt)).GetClampedToMaxSize(FMath::DegreesToRadians(.45));
            }
            else
            {
                DockPositionIntegralCm*=FMath::Exp(-2.*Dt);
                DockRotationIntegralRad*=FMath::Exp(-2.*Dt);
            }
            const FVector Trim=(DockRotationIntegralRad+.35*RotVector).GetClampedToMaxSize(FMath::DegreesToRadians(.5));
            CommandedPart=RotateAtCenter(CommandedPart,PartCenter,SmallRotationQuat(Trim));
            CommandedPart.AddToTranslation((DockPositionIntegralCm+.35*PositionError).GetClampedToMaxSize(.15));
            Command=LoadedTCP*CommandedPart;
        }
    }
    if(!Arm->Tracks(Command))return Fail(TEXT("작업 경로가 로봇 링크 도달 범위를 벗어났습니다."));
    Speed*=PhaseRate;
    Drive(Command,bSeatServo?FMath::Min(Speed,2.):ContactRetries>0?FMath::Min(Speed,3.):Speed,Dt);
    const bool Arrived = Close(Actual,Goal,.55,1.) && Stationary(*Tool.Get(),1.5);
    bool Ready = Arrived;
    if(FrontDocking)
    {
        // The rail feet move with the measured seat, not the commanded wrist.
        // Keep the existing TCP gate and also settle the load before descent.
        Ready &= FVector::Dist(Part.Measured.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter))<=.15
            && Part.Measured.GetRotation().AngularDistance(GuidedPartGoal.GetRotation())<=FMath::DegreesToRadians(.25)
            && Stationary(*Part.Rigid.Get(),.3);
    }
    if(GuidedPath)
    {
        const double CenterErrorCm=FVector::Distance(Part.Measured.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter));
        Ready &= (!FollowingGuide || GuideFraction>=1.) && CenterErrorCm<=PathCenterLimitCm
            && Part.Measured.GetRotation().AngularDistance(GuidedPartGoal.GetRotation())<=FMath::DegreesToRadians(PathAngleLimitDeg)
            && Stationary(*Part.Rigid.Get(),.3);
    }
    if (PrecisionBolster)
        Ready &= BracketAligned && FMath::Abs(AxialCm-(Phase==EPhase::Upright?2.:0.))<=.05
            && Stationary(*Part.Rigid.Get(),.3) && Part.Rigid->Body->GetPhysicsAngularVelocityInDegrees().Size()<=.3;
    if (Phase == EPhase::Capture)
    {
        const FTransform Pad = FTransform(FVector(0,0,-1)) * Actual;
        // Independent plant-side check plus a second short ray at the actual
        // shoe face so an incorrect measured position cannot create a grip.
        const FShoeContact Contact=ProbeShoe(*Part.Rigid.Get(),Pad,false);
        Ready &= Contact.Near>=3 && Contact.Quadrants>=(Glass?4:2)
            && Part.Rigid->InCaptureRegion(GripInPart,Pad,.65,2.);
    }
    if (Phase >= EPhase::Seat && Phase <= EPhase::Park)
    {
        const bool Fit = Part.ErrorMm <= Part.Settings.PositionMm && Close(Part.Measured,Target,Part.Settings.PositionMm*.1,Part.Settings.AngleDeg)
            && Part.Rigid->InCaptureRegion(FTransform::Identity,Part.MountInVehicle*Vehicle.VisualPose(),Part.Settings.PositionMm*.1,Part.Settings.AngleDeg);
        Ready &= Fit && Part.SpeedMps <= .01;
        if (Phase >= EPhase::Retain && !Fit && Elapsed>.4) return Fail(TEXT("해제 후 장착 자세 이탈"));
        const auto Datums=FFactorySeatDatumInspection::Measure(Part,&Vehicle,Clock,MaxAge);
        if(Datums.Count>0)
        {
            if(!Datums.bValid)return Fail(Datums.Failure());
            Ready &= Datums.Passed();
            if(Datums.Count==2)
                CushionAnchorErrorMm=FVector2D(Datums.Points[0].SensedMm,Datums.Points[1].SensedMm);
            if(Phase>=EPhase::Retain&&!Datums.Passed()&&Elapsed>.4)return Fail(Datums.Failure());
            if(Datums.Count==4&&Ready&&Stable+Dt>=(Phase==EPhase::Retain?.5:.20))
                UE_LOG(LogTemp,Display,TEXT("MODULE_FRONT_RAIL_FIT part=%s stage=%d feet=4 worst_set=%d worst_mm=%.4f"),
                    *PartId,int32(Phase),Datums.Points[Datums.Worst].RigidSet,Datums.Points[Datums.Worst].ErrorMm());
        }
    }
    Stable = Ready ? Stable+Dt : 0.;
    if (Stable < (Phase==EPhase::Retain?.5:.20)) return EFactoryModuleStep::Running;
    if(Phase==EPhase::RackStandoff && bBackingAwayFromPad)
    {
        bBackingAwayFromPad=false;
        bReusingTool=true;
        if(!Initialize(Owner,Vehicle,Part))return Fail(Error.IsEmpty()?FString(TEXT("재측정 가능한 파지면 없음")):FString(Error));
        return EFactoryModuleStep::Running;
    }
    if (PrecisionBolster)
        UE_LOG(LogTemp,Display,TEXT("MODULE_BOLSTER_GUIDE %s phase=%s transverse_mm=%.3f height_mm=%.3f attitude_deg=%.4f"),
            *Part.Id,Phase==EPhase::Upright?TEXT("prealign"):TEXT("seated"),CrossTrackCm*10.,AxialCm*10.,AttitudeDeg);
    if (Phase == EPhase::Capture)
    {
        if (!FMath::IsFinite(CapacityN) || CapacityN <= 0) return Fail(TEXT("툴의 파지 유지력 없음"));
        Part.Grip = AFactoryPhysicsBody::Connect(Owner,Part.Rigid->Body,Tool->Body,Actual,CapacityN,CapacityN*.20);
        if (!IsValid(Part.Grip)) return Fail(TEXT("물리 파지 구속 생성 실패"));
        ToolInPart = Actual.GetRelativeTransform(Part.Rigid->VisualPose());
        if(SeatSet)Reference=Actual;
        AFactoryPhysicsBody::Release(Part.Supply);
    }
    else if (Phase == EPhase::Seat)
    {
        Part.Mount = Part.CreateAssemblyMount(Owner,Vehicle,Target);
        if (!IsValid(Part.Mount)) return Fail(TEXT("장착 구속 생성 실패"));
        AFactoryPhysicsBody::Release(Part.Grip);
        ReleasePose = Actual;
    }
    else if (Phase == EPhase::Retain)
    {
        Part.bMounted = true;
    }
    if ((Phase==EPhase::Traverse || Phase==EPhase::Upright) && Part.ErrorMm<=150.
        && Stationary(*Part.Rigid.Get(),1.5))
    {
        const bool OtherContact=Part.Rigid->LastContactTimeSeconds>=0 && Part.Rigid->LastContact!=Tool->PartId
            && Owner->GetWorld()->GetTimeSeconds()-Part.Rigid->LastContactTimeSeconds<=.15;
        if (!OtherContact)
        {
            LeadInPartInVehicle=Part.Rigid->VisualPose().GetRelativeTransform(Vehicle.VisualPose());
            LeadInToolInVehicle=Actual.GetRelativeTransform(Vehicle.VisualPose());
            bHasLeadIn=true;
        }
    }
    if (Phase==EPhase::Retreat && (RearPiece && RetreatWaypoint<2 || PartId.Contains(TEXT("Seat_Front_")) && !SeatSet && RetreatWaypoint<3))
    {
        ++RetreatWaypoint;
        Elapsed=Stable=NoProgressSeconds=0;
        BestGoalDistanceCm=TNumericLimits<double>::Max();
        return EFactoryModuleStep::Running;
    }
    if (Phase==EPhase::Retreat)
    {
        // Exit the aperture on the measured retreat first, then ascend in
        // place. Rail release requires an actually parked wrist on the last job.
        ParkPose = Translated(Actual,FVector::UpVector *
            FMath::Max(0.,AboveSupply.GetLocation().Z-Actual.GetLocation().Z));
    }
    if (!Glass && Phase==EPhase::Entry) SeatWaypoint=RearPiece?0:1;
    if (Phase==EPhase::Traverse && ((!Glass && SeatWaypoint+1<SeatRoute.Num()) || (RearPane && SeatWaypoint+1<RearPaneApproach.Num())))
    {
        ++SeatWaypoint;
        GuideFraction=0.;
        Elapsed=Stable=0;
        BestGoalDistanceCm=TNumericLimits<double>::Max();
        NoProgressSeconds=0;
        UE_LOG(LogTemp,Display,TEXT("MODULE_STATION_WAYPOINT %s index=%d"),*Part.Id,SeatWaypoint);
        return EFactoryModuleStep::Running;
    }
    GuideFraction=0.;
    Next(static_cast<EPhase>(static_cast<uint8>(Phase)+1));
    return Phase==EPhase::Done ? EFactoryModuleStep::Complete : EFactoryModuleStep::Running;
}

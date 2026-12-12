#include "FactoryModuleStation.h"
#include "FactoryAssemblyPathPlanner.h"
#include "FactoryCabinArm.h"
#include "FactorySeatClearance.h"
#include "FactoryRuntime.h"
#include "FactoryChaosSimulation.h"
#include "FactoryCollisionShape.h"
#include "FactoryPhysicsBody.h"
#include "FactoryPhysicsConstraint.h"
#include "VehicleProcessTest.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "StaticMeshResources.h"
#include "Engine/World.h"
#include "Engine/OverlapResult.h"
#include "CollisionShape.h"
#include "Misc/CommandLine.h"
#include "Misc/Crc.h"
#include "Misc/Parse.h"
#include "PhysicsEngine/BodySetup.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"
#include "HAL/FileManager.h"
#include "Algo/Reverse.h"
#include "Async/Async.h"
#include "Dom/JsonObject.h"

namespace
{
constexpr double RailGuideStepCm=.05;
constexpr double RailGuideStepDeg=.04;

bool IsGlass(const FString& Id)
{
    return Id.EndsWith(TEXT("Windshield")) || Id.EndsWith(TEXT("RearGlass"));
}

double SeatSide(const FString& Id) { return Id.EndsWith(TEXT("_R")) ? 1. : -1.; }
bool IsRearPiece(const FString& Id) { return Id.StartsWith(TEXT("module:Seat_Rear_")) && !Id.EndsWith(TEXT("_Row")); }
bool PlanSeatLinks(const FString& Id)
{
    return Id==TEXT("module:Seat_Front_L") || Id==TEXT("module:Seat_Front_R") ||
        Id.StartsWith(TEXT("module:Seat_Rear_Back_")) || Id.StartsWith(TEXT("module:Seat_Rear_Bolster_")) ||
        Id==TEXT("module:Seat_Rear_Cushion") || Id==AFactoryFoldingBench::PartId;
}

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

// Bound both ends of each interpolation by the current swept span and its
// neighbours. A narrowing therefore slows the feed before the boundary;
// at either waypoint we return to the clearance of the entire stroke.
double BolsterTrackingGap(const TArray<double>& Sections, double Fraction, double StrokeGap)
{
    const int32 Count=Sections.Num();
    const double Position=FMath::Clamp(Fraction,0.,1.)*Count;
    const int32 Span=FMath::Clamp(FMath::FloorToInt(Position),0,Count-1);
    const auto BoundaryGap=[&](int32 Boundary)
    {
        if(Boundary==0 || Boundary==Count)return StrokeGap;
        double Gap=Sections[Boundary];
        for(int32 I=FMath::Max(0,Boundary-2);I<=FMath::Min(Count-1,Boundary+1);++I)
            Gap=FMath::Min(Gap,Sections[I]);
        return FMath::Max(StrokeGap,Gap);
    };
    return FMath::Lerp(BoundaryGap(Span),BoundaryGap(Span+1),Position-Span);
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

int32 BackrestControlLead(const TArray<FTransform>& Path)
{
    const int32 BracketApproach=FMath::Max(1,Path.Num()-3);
    for(int32 I=2;I<BracketApproach;++I)
        if(Path[I-1].GetRotation().AngularDistance(Path[I].GetRotation())>FMath::DegreesToRadians(18.))
            return I-1;
    return BracketApproach;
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

// Speed in cm/s or rad/s given usable distance, worst-case reaction time
// and available deceleration. The same inequality is used for a loaded
// interval and for a transition to a non-zero speed at its far end.
double TravelSpeedBeforeStop(double Room,double Brake,double Delay,double Exit=0.)
{
    if(!(Room>0.) || !(Brake>0.) || !(Delay>=0.) || !(Exit>=0.))return 0.;
    const double Reaction=Brake*Delay;
    return FMath::Sqrt(Reaction*Reaction+Exit*Exit+2.*Brake*Room)-Reaction;
}

// Parameterize translation and rotation on the same rigid-body interval. The
// farthest point travels at most Length cm over it. Bound the reference lead
// against the measured pose even when two successive intervals share a tangent.
struct FSeatRouteSpan
{
    double Length,MeasuredFraction,TurnRadians;
    FVector LinearPerCm,TurnEdgePerCm;

    FSeatRouteSpan(const FTransform& From,const FTransform& To,const FTransform& Measured,
        const FVector& Centre,double Radius,bool NormalizedLinearRotation=false)
    {
        const FVector Start=From.TransformPosition(Centre);
        const FVector Line=To.TransformPosition(Centre)-Start;
        const FVector Turn=SmallRotationVector(To.GetRotation()*From.GetRotation().Inverse())*Radius;
        const FVector MeasuredTurn=SmallRotationVector(Measured.GetRotation()*From.GetRotation().Inverse())*Radius;
        Length=Line.Size()+Turn.Size();
        TurnRadians=Turn.Size()/Radius;
        LinearPerCm=Line/FMath::Max(Length,UE_SMALL_NUMBER);
        TurnEdgePerCm=Turn/FMath::Max(Length,UE_SMALL_NUMBER);
        const double Norm=Line.SizeSquared()+Turn.SizeSquared();
        double RotationalProgress=MeasuredTurn.Dot(Turn);
        if(NormalizedLinearRotation && TurnRadians>1.e-4)
        {
            // Empty-tool IK and its servo both use FTransform::Blend (nlerp).
            // The measured angle fraction differs from its translation fraction
            // on large rotations. Invert the normalized quaternion chord.
            const double Half=.5*TurnRadians;
            const double Angle=Half*FMath::Clamp(RotationalProgress/Turn.SizeSquared(),0.,1.);
            const double SinAngle=FMath::Sin(Angle);
            RotationalProgress=Turn.SizeSquared()*SinAngle/(SinAngle+FMath::Sin(Half-Angle));
        }
        MeasuredFraction=Norm>UE_SMALL_NUMBER?FMath::Clamp(((Measured.TransformPosition(Centre)-Start).Dot(Line)
            +RotationalProgress)/Norm,0.,1.):1.;
    }

    double Advance(double Fraction,double Dt,double Cruise,double TurnLimitDegS,double Accel,double LeadCm,double& Feed,
        double EndFeed=0.) const
    {
        if(Length<UE_KINDA_SMALL_NUMBER){Feed=0.;return 1.;}
        const double Remaining=Length*(1.-Fraction);
        // Leave one command interval for braking at the end of a short span.
        const double Brake=TravelSpeedBeforeStop(Remaining,Accel,Dt,EndFeed);
        const double AngularLimit=TurnRadians>UE_SMALL_NUMBER?FMath::DegreesToRadians(TurnLimitDegS)*Length/TurnRadians:Cruise;
        Feed=FMath::Min3(Feed+Accel*Dt,FMath::Min(Cruise,AngularLimit),Brake);
        const double Next=FMath::Clamp(FMath::Min(Fraction+Feed*Dt/Length,MeasuredFraction+LeadCm/Length),Fraction,1.);
        Feed=(Next-Fraction)*Length/Dt;
        return Remaining<.006 && MeasuredFraction+LeadCm/Length>=1.?1.:Next;
    }
};

// Vehicle-relative tool planning waypoints derived from the Camry shell and
// seat point clouds (2 cm voxel search). Individual poses remain subject to
// full Chaos collision and measured arrival; these are not clearance proofs.
const TArray<FSeatWaypoint>& DefaultIngressWaypoints(const FString& Id)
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
    static const TArray<FSeatWaypoint> FoldedBench={
        {0,160,14,0,0},{0,150,10,0,20},{0,100,10,0,20},{0,65,10,0,20},
        {0,32,10,0,20},{0,0,10,0,20},{0,0,5,0,10},{0,0,1,0,2},{0,0,.2,0,0}};
    if(Id==AFactoryFoldingBench::PartId)return FoldedBench;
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
        // Reversed hard-base CAD path about the cushion AABB centre. Y is
        // outboard on the left. Full upholstery, links and neighbours still
        // participate in both preflight and the physical assembly.
        {5.650290,-.106032,11.367700,.391409,-13.501400,-.419229},
        {3.512830,.985365,11.329100,.555187,-16.796500,-2.019470},
        {3.035180,.334344,9.467900,-2.071100,-16.370600,2.798560},
        {-.189211,.042959,5.772160,-2.835640,-12.564600,1.024260},
        // End free motion 15% along the last CAD segment. The following
        // measured, force-limited insertion travels the remaining 8.66 mm.
        {-.028382,.006444,.865824,-.408683,-1.887631,.113097}};
    if (Id.Contains(TEXT("Rear_Bolster"))) return Bolster;
    if (Id.EndsWith(TEXT("Rear_Back_L"))) return BackLeft;
    if (Id.EndsWith(TEXT("Rear_Back_R"))) return BackRight;
    if (Id.EndsWith(TEXT("Rear_Cushion"))) return Cushion;
    if(Id.EndsWith(TEXT("Seat_Rear")))return Rear;
    return Id.EndsWith(TEXT("_L"))?FrontL:FrontR;
}

const TArray<FSeatWaypoint>& IngressWaypoints(const FString& Id)
{
    if(!IsRearPiece(Id) && Id!=AFactoryFoldingBench::PartId)return DefaultIngressWaypoints(Id);
    // Guides are commissioning inputs in car axes. A stored IK route or a new
    // plan still has to clear the as-built car, including its installed parts.
    static TMap<FString,TArray<FSeatWaypoint>> Guides;
    if(!Guides.Contains(Id))
    {
        TArray<FSeatWaypoint>& Guide=Guides.Add(Id);
        const FString File=FPaths::ProjectContentDir()/TEXT("DigitalTwin/Routes")/(TEXT("seat_")+Id.RightChop(7)+TEXT(".guide"));
        TArray<FString> Lines;
        if(FFileHelper::LoadFileToStringArray(Lines,*File) && !Lines.IsEmpty())
        {
            bool Valid=Lines[0]==TEXT("vehicle-centre-cm-xyz-deg-v1") && Lines.Num()>=4 && Lines.Num()<=81;
            const double Side=SeatSide(Id);
            for(int32 I=1;Valid && I<Lines.Num();++I)
            {
                TArray<FString> Fields;Lines[I].ParseIntoArrayWS(Fields);
                double V[6]={};
                Valid=Fields.Num()==6;
                for(int32 J=0;Valid && J<6;++J)Valid=Fields[J].IsNumeric() && LexTryParseString(V[J],*Fields[J]) &&
                    FMath::IsFinite(V[J]) && FMath::Abs(V[J])<=(J<3?400.:180.);
                if(Valid)Guide.Add({V[0],Side*V[1],V[2],-Side*V[3],V[4],V[5]});
            }
            if(!Valid){Guide.Reset();UE_LOG(LogTemp,Error,TEXT("Invalid rear seat guide: %s"),*File);}
            else UE_LOG(LogTemp,Display,TEXT("FACTORY_SEAT_GUIDE %s poses=%d"),*Id,Guide.Num());
        }
    }
    const auto& Guide=Guides.FindChecked(Id);
    return Guide.IsEmpty()?DefaultIngressWaypoints(Id):Guide;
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

struct FSeatObstruction
{
    int32 Segment=INDEX_NONE;
    int32 Sample=0;
    bool Link=false;
};

double SeatTransferHeight(const AFactoryPhysicsBody& Vehicle,const AFactoryPhysicsBody& Load,const FTransform& Start,const FTransform& Stand)
{
    const FTransform Car=Vehicle.VisualPose();
    const bool AcrossCar=Car.InverseTransformPosition(Start.GetTranslation()).Y*Car.InverseTransformPosition(Stand.GetTranslation()).Y<0.;
    // A cross-car empty stroke must clear the roof with its spindle (27 cm),
    // articulated distal link (82 cm) and the upper-link half width (9 cm).
    const double Clearance=AcrossCar?125.:40.;
    return FMath::Max3(Start.GetLocation().Z,Stand.GetLocation().Z,
        Clearance+FMath::Max(Vehicle.Body->Bounds.GetBox().Max.Z,Load.Body->Bounds.GetBox().Max.Z));
}

bool SeatCylinderIntersects(double Radius,double HalfLength,TFunctionRef<bool(double,FVector)> Hit)
{
    if(!Hit(0.,FVector(Radius,Radius,HalfLength)))return false;
    constexpr int32 Strips=8;
    const double HalfWidth=Radius/Strips;
    for(int32 I=0;I<Strips;++I)
    {
        const double Mid=-Radius+(2*I+1)*HalfWidth;
        const double Near=FMath::Max(0.,FMath::Abs(Mid)-HalfWidth);
        if(Hit(Mid,FVector(HalfWidth,FMath::Sqrt(Radius*Radius-Near*Near),HalfLength)))return true;
    }
    return false;
}

bool SeatWristClears(const AFactoryPhysicsBody& Part,const AFactoryPhysicsBody& Vehicle,
    const FTransform& Mounted,const FTransform& Contact,const AFactoryPhysicsBody* Wrist,AFactoryCabinArm& Arm,
    FString& Blocker,FSeatObstruction& Last,const FFactorySeatClearance& Scene,TArray<FTransform>& ExitInVehicle,
    const TArray<FTransform>& Ingress,const TArray<AFactoryCabinArm::FElbowSample>& Hints,
    int32 ProbePoint=INDEX_NONE,const TArray<AFactoryCabinArm::FElbowSample>* Recorded=nullptr)
{
    const FTransform InSeat=Contact.GetRelativeTransform(Part.VisualPose());
    const FVector Center=Part.ShapeInVisual.GetLocation();
    const FTransform Car=Vehicle.VisualPose();
    TArray<FTransform> Poses;
    const double Side=SeatSide(Part.PartId);
    for(const auto& Point:Ingress)Poses.Add(Point*Car);
    Poses.Add(Mounted);
    const FTransform ReleasedFace=InSeat*Mounted;
    const int32 Unloaded=Poses.Num();
    const bool Rear=IsRearPiece(Part.PartId);
    if(Part.PartId==AFactoryFoldingBench::PartId)
    {
        const FVector Lane=Car.GetUnitAxis(EAxis::Y)*Side;
        Poses.Add(Translated(ReleasedFace,ReleasedFace.GetUnitAxis(EAxis::Z)*8.));
        Poses.Add(Translated(ReleasedFace,Lane*55.));
        Poses.Add(Translated(ReleasedFace,Lane*145.));
    }
    else if(Rear)
    {
        const FVector Out=Car.TransformVectorNoScale(ApproachInVehicle(Part.PartId));
        const FVector Inside=Out*7.+Car.GetUnitAxis(EAxis::X)*22.;
        Poses.Add(Translated(ReleasedFace,Out*7.));
        Poses.Add(Translated(ReleasedFace,Inside));
        Poses.Add(Translated(ReleasedFace,Inside+Car.GetUnitAxis(EAxis::Y)*Side*160.));
    }
    else for(int32 K=0;K<4;++K)
        Poses.Add(FrontWithdrawal(ReleasedFace,Car,Mounted.TransformPosition(Center),Side,K));

    struct FTarget{FTransform Shoe,Load;int32 Leg;};
    TArray<FTarget> Program;
    bool Gather=false;

    auto Blocked=[&](const FTransform& Pose,double Axial,const FVector& Extent,double Margin,const FTransform* Payload,double CargoMargin,double StripCenter=0.)
    {
        const FTransform Box(Pose.GetRotation(),Pose.TransformPosition(FVector(StripCenter,0,Axial)));
        if(Payload && Scene.HitsPart(Box,Extent+FVector(CargoMargin),*Payload)){Blocker=Part.PartId;return true;}
        return Scene.Blocked(Box,Extent+FVector(Margin),nullptr,Blocker);
    };
    auto CheckSegment=[&](int32 I,int32 OnlySample,bool Links,TArray<AFactoryCabinArm::FElbowSample>& Samples)
    {
        const bool Empty=I>=Unloaded;
        const FVector Pivot=Empty?FVector::ZeroVector:Center;
        const auto Start=I==Unloaded?ReleasedFace:I==0 && Rear?Translated(Poses[0],FVector::UpVector*130.):Poses[FMath::Max(0,I-1)];
        const auto& End=Poses[I];
        const double Travel=FVector::Distance(Start.TransformPosition(Pivot),End.TransformPosition(Pivot));
        const double Angle=Start.GetRotation().AngularDistance(End.GetRotation());
        const int32 Steps=FMath::Max(1,FMath::CeilToInt(FMath::Max(Travel/(Links?8.:3.),FMath::RadiansToDegrees(Angle)/(Links?5.:2.))));
        // Bound the entire swept interval between its midpoint and endpoints.
        // The two boxes circumscribe the real 12×2 cm shoe and 6×26 cm wrist.
        const double Radius=(Empty?0.:(InSeat.GetLocation()-Center).Size())+29.;
        const int32 First=OnlySample==INDEX_NONE?0:FMath::Clamp(OnlySample,0,Steps-1);
        const int32 EndSample=OnlySample==INDEX_NONE?Steps:First+1;
        for(int32 J=First;J<EndSample;++J)
        {
            const FTransform Interpolated=BlendAtCenter(Start,End,Pivot,(J+(Links?1.:.5))/Steps);
            const FTransform Face=Empty?Interpolated:InSeat*Interpolated;
            if(Links)
            {
                const FTransform Shoe=FTransform(FVector(0,0,1))*Face;
                const int32 Leg=Empty?1000+I-Unloaded:100+I;
                if(Gather){Program.Add({Shoe,Empty?Mounted:Interpolated,Leg});continue;}
                const AFactoryCabinArm::FElbowSample* Hint=nullptr;
                if(Recorded)
                {
                    const auto Local=Shoe.GetRelativeTransform(Arm.WorkFrame());
                    double Best=TNumericLimits<double>::Max();
                    for(const auto& S:*Recorded)if(S.Leg==Leg)
                    {
                        const double Cost=FVector::Dist(Local.GetLocation(),S.Shoe.GetLocation())+
                            27.*Local.GetRotation().AngularDistance(S.Shoe.GetRotation());
                        if(Cost<Best){Best=Cost;Hint=&S;}
                    }
                }
                if(Arm.PlanElbow(Shoe,Wrist,Part,Empty?Mounted:Interpolated,Samples,Blocker,Scene,Leg,Hint))continue;
                Last={I,J,true};
                Blocker+=FString::Printf(TEXT(" · %s 경유점 %d/%d · 손목 차체 좌표 cm %s"),
                    Empty?TEXT("퇴피"):TEXT("반입"),I+1,Poses.Num(),*Car.InverseTransformPosition(Shoe.GetLocation()).ToCompactString());
                return false;
            }
            auto CylinderBlocked=[&](const FTransform& At,const FTransform& Load,double Margin,double Axial,double RadiusCm,double HalfLength)
            {
                // During the initial normal separation the pad may still touch
                // its measured grip face. The shank always clears the payload.
                const FTransform* Payload=Axial>2. ? (Empty?&Mounted:&Load)
                    : (I>Unloaded?&Mounted:nullptr);
                return SeatCylinderIntersects(RadiusCm,HalfLength,[&](double Mid,FVector Extent)
                {return Blocked(At,Axial,Extent,Margin,Payload,Empty?Margin:0.,Mid);});
            };
            // A coarse swept envelope touching a pillar is only a possible
            // collision. Subdivide until each subinterval clears, or stop at
            // actual contact / an unresolved sub-millimetre clearance.
            TArray<FVector2D,TInlineAllocator<12>> Spans;
            Spans.Emplace(double(J)/Steps,double(J+1)/Steps);
            while(!Spans.IsEmpty())
            {
                const auto Span=Spans.Pop(EAllowShrinking::No);
                const double Mid=.5*(Span.X+Span.Y),Half=.5*(Span.Y-Span.X);
                const FTransform Load=BlendAtCenter(Start,End,Pivot,Mid);
                const FTransform At=Empty?Load:InSeat*Load;
                const double Margin=Travel*Half+2.*Radius*FMath::Sin(Angle*Half*.5);
                const bool PadBlocked=CylinderBlocked(At,Load,Margin,1.,6.,1.);
                if(!PadBlocked && !CylinderBlocked(At,Load,Margin,15.,3.,13.))continue;
                if(Margin>.08 && !CylinderBlocked(At,Load,0.,1.,6.,1.) && !CylinderBlocked(At,Load,0.,15.,3.,13.))
                {
                    Spans.Emplace(Mid,Span.Y);
                    Spans.Emplace(Span.X,Mid);
                    continue;
                }
                Last={I,J,false};
                Blocker+=FString::Printf(TEXT(" · %s · 경유점 %d/%d (%.0f%%) · 차체 좌표 cm %s"),
                    PadBlocked?TEXT("파지 패드"):TEXT("손목"),I+1,Poses.Num(),100.*Mid,
                    *Car.InverseTransformPosition(At.GetLocation()).ToCompactString());
                return false;
            }
        }
        return true;
    };
    TArray<AFactoryCabinArm::FElbowSample> Samples;
    if(ProbePoint!=INDEX_NONE)
    {
        // Keep the previous waypoint fixed so both adjacent transitions use one connected elbow solution.
        const FTransform First=Poses[ProbePoint-1];
        const FTransform Shoe=FTransform(FVector(0,0,1))*InSeat*First;
        const AFactoryCabinArm::FElbowSample* Seed=nullptr;
        if(Recorded)for(int32 J=Recorded->Num()-1;J>=0;--J)
            if((*Recorded)[J].Leg==99+ProbePoint){Seed=&(*Recorded)[J];break;}
        if(!Arm.PlanElbow(Shoe,Wrist,Part,First,Samples,Blocker,Scene,99+ProbePoint,Seed))return false;
        for(int32 I=ProbePoint;I<=ProbePoint+1;++I)
            if(!CheckSegment(I,INDEX_NONE,false,Samples) || !CheckSegment(I,INDEX_NONE,true,Samples))return false;
        return true;
    }
    // Neighboring faces often meet the very same pillar. Reject at that
    // measured pose first; accepting a face still requires the complete path.
    if(Last.Segment>=0 && Last.Segment<Unloaded)
    {
        if(!CheckSegment(Last.Segment,Last.Sample,Last.Link,Samples))return false;
        Samples.Reset();
    }
    for(int32 I=0;I<Unloaded;++I)
        if(!CheckSegment(I,INDEX_NONE,false,Samples))return false;
    Gather=true;
    const FTransform Rack=Part.VisualPose();
    const FTransform ShoeInPart=FTransform(FVector(0,0,1))*InSeat;
    const FTransform RackShoe=ShoeInPart*Rack;
    const FTransform Stand=Translated(RackShoe,Contact.GetUnitAxis(EAxis::Z)*12.);
    const FTransform StartShoe=Wrist?Wrist->Body->GetComponentTransform():Arm.Home();
    const double TravelHeight=SeatTransferHeight(Vehicle,Part,StartShoe,Stand);
    auto Above=[&](FTransform P){P.AddToTranslation(FVector::UpVector*(TravelHeight-P.GetLocation().Z));return P;};
    FTransform From=StartShoe;
    auto Connect=[&](const FTransform& To,const FTransform& Load,bool Carry,int32 Leg)
    {
        const int32 Steps=FMath::Max(1,FMath::CeilToInt(FMath::Max(FVector::Dist(From.GetLocation(),To.GetLocation())/6.,
            FMath::RadiansToDegrees(From.GetRotation().AngularDistance(To.GetRotation()))/4.)));
        for(int32 I=1;I<=Steps;++I)
        {
            FTransform Shoe;
            Shoe.Blend(From,To,double(I)/Steps);
            Program.Add({Shoe,Carry?ShoeInPart.Inverse()*Shoe:Load,Leg});
        }
        From=To;
        return true;
    };
    if(!Connect(StartShoe,Rack,false,0) || !Connect(Above(StartShoe),Rack,false,0) ||
        !Connect(Above(Stand),Rack,false,0) || !Connect(Stand,Rack,false,0) || !Connect(RackShoe,Rack,false,0) ||
        !Connect(Translated(RackShoe,FVector::UpVector*(Rear?130.:16.)),Rack,true,1) ||
        !Connect(ShoeInPart*(Rear?Translated(Poses[0],FVector::UpVector*130.):Poses[0]),Rack,true,1))return false;
    for(int32 I=0;I<Unloaded;++I)
    {
        if(!CheckSegment(I,INDEX_NONE,true,Samples))return false;
    }
    const int32 LoadedSamples=Program.Num();
    auto SolveRange=[&](int32 Begin,int32 End,int32 Increment)
    {
        for(int32 I=Begin;I!=End;I+=Increment)
        {
            const FTarget& Target=Program[I];
            const int32 HintIndex=Target.Leg-100;
            if(Arm.PlanElbow(Target.Shoe,Wrist,Part,Target.Load,Samples,Blocker,Scene,Target.Leg,
                Hints.IsValidIndex(HintIndex)?&Hints[HintIndex]:nullptr))continue;
            const int32 L=Target.Leg;
            Last={L>=100 && L<1000?L-100:INDEX_NONE,0,true};
            const TCHAR* Stage=L==0?TEXT("공급대 접근"):L==1?TEXT("개구부 접근"):L==4?TEXT("공구 상부 복귀"):
                L>=1000?TEXT("공구 퇴피"):TEXT("시트 반입");
            Blocker+=FString::Printf(TEXT(" · %s 경유점 %d · 손목 차체 좌표 cm %s"),Stage,
                L>=1000?L-999:L>=100?L-99:0,*Car.InverseTransformPosition(Target.Shoe.GetLocation()).ToCompactString());
            return false;
        }
        return true;
    };
    if(!SolveRange(0,LoadedSamples,1))
    {
        Samples.Reset();
        if(!SolveRange(LoadedSamples-1,-1,-1))return false;
        Algo::Reverse(Samples);
    }
    const auto LoadedPlan=Samples;
    auto TryExit=[&]()
    {
        Program.SetNum(LoadedSamples,EAllowShrinking::No);
        for(int32 I=Unloaded;I<Poses.Num();++I)
            if(!CheckSegment(I,INDEX_NONE,false,Samples) || !CheckSegment(I,INDEX_NONE,true,Samples))return false;
        From=FTransform(FVector(0,0,1))*Poses.Last();
        if(!Connect(Above(From),Mounted,false,4) || !Connect(Above(Arm.Home()),Mounted,false,4) ||
            !Connect(Arm.Home(),Mounted,false,4))return false;
        Samples=LoadedPlan;
        if(!SolveRange(LoadedSamples,Program.Num(),1))return false;
        ExitInVehicle.Reset();
        for(int32 I=Unloaded;I<Poses.Num();++I)
            ExitInVehicle.Add((FTransform(FVector(0,0,1))*Poses[I]).GetRelativeTransform(Car));
        Arm.UseElbowRoute(MoveTemp(Samples));
        return true;
    };
    if(TryExit())return true;
    // The unloaded tool may leave through either still-open door. A face on
    // the front of the backrest cannot be pulled backwards through the seat.
    const FVector Lane=Car.GetUnitAxis(EAxis::Y)*Side;
    const FVector Up=Car.GetUnitAxis(EAxis::Z);
    const FVector Forward=Car.GetUnitAxis(EAxis::X);
    const FTransform Detached=Translated(ReleasedFace,ReleasedFace.GetUnitAxis(EAxis::Z)*8.);
    for(double Rise:{0.,12.,-8.,25.})
        for(double Advance:{0.,15.,-15.})
            for(bool Turn:{false,true})
            {
                Poses.SetNum(Unloaded,EAllowShrinking::No);
                Poses.Add(Detached);
                FTransform AtDoor=Translated(Detached,Up*Rise+Forward*Advance);
                Poses.Add(AtDoor);
                if(Turn)
                {
                    AtDoor.SetRotation(FRotationMatrix::MakeFromZX(Lane,Up).ToQuat());
                    Poses.Add(AtDoor);
                }
                Poses.Add(Translated(AtDoor,Lane*150.));
                if(TryExit())return true;
            }
    return false;
}

bool OnLowerFrame(const AFactoryPhysicsBody& Part,const FVector& Point,const TArray<FFactorySeatMountPoint>& Feet)
{
    // Only use the imported metal frame. A surface on upholstery at the
    // same height does not provide a structural clamp location.
    if(!Part.Visual.IsValid() || Feet.Num()!=4)return false;
    const FTransform Mounted=Part.VisualPose();
    for(const auto& Foot:Feet)
    {
        const FVector Bolt=Mounted.TransformPosition(Foot.Position);
        if(FMath::PointDistToSegmentSquared(Point,Bolt,Bolt+FVector::UpVector*10.)<FMath::Square(8.))return false;
    }
    TInlineComponentArray<UStaticMeshComponent*> Meshes(Part.Visual->GetOwner());
    for(auto* Component:Meshes)
    {
        const UStaticMesh* Mesh=Component->GetStaticMesh();
        if(!Mesh || !Component->IsVisible() || !Mesh->GetName().Contains(TEXT("MetalDark")))continue;
        const auto LOD=UFactoryCollisionShape::ReadableLOD0(Mesh);
        if(!LOD)continue;
        const FVector P=Component->GetComponentTransform().InverseTransformPosition(Point);
        const auto Indices=LOD->IndexBuffer.GetArrayView();
        const auto& Positions=LOD->VertexBuffers.PositionVertexBuffer;
        for(int32 I=0;I+2<Indices.Num();I+=3)
        {
            const FVector A(Positions.VertexPosition(Indices[I])),B(Positions.VertexPosition(Indices[I+1])),C(Positions.VertexPosition(Indices[I+2]));
            const FBox Bounds(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C));
            if(Bounds.ComputeSquaredDistanceToPoint(P)<=.25 && FVector::DistSquared(P,FMath::ClosestPointOnTriangleToPoint(P,A,B,C))<=.25)return true;
        }
    }
    return false;
}

bool ClearSeatIngress(const AFactoryPhysicsBody& Part,const FTransform& Car,const FTransform& Mounted,
    const FFactorySeatClearance& Scene,FVector Offset,double Yaw,TArray<FTransform>& Path,FString& Issue)
{
    const double Side=SeatSide(Part.PartId);
    const FVector Center=Part.ShapeInVisual.GetLocation();
    Path.Reset();
    for(const auto& W:IngressWaypoints(Part.PartId))
    {
        FTransform P=SeatPose(W,Car,Mounted,Center,Side);
        const double Weight=FMath::SmoothStep(0.,1.,(155.-W.Outward)/85.)*
            FMath::SmoothStep(0.,1.,FMath::Max(FMath::Abs(W.Forward),W.Outward)/35.);
        P=RotateAtCenter(P,Center,FQuat(Car.GetUnitAxis(EAxis::Z),FMath::DegreesToRadians(Side*Yaw*Weight)));
        P.AddToTranslation(Car.TransformVectorNoScale(FVector(Offset.X,Side*Offset.Y,Offset.Z))*Weight);
        const FTransform Prev=Path.IsEmpty()?P:Path.Last()*Car;
        if(FFactoryModuleStation::TracksRigidSeat(Part.PartId) && Path.Num()>0 && Path.Num()<IngressWaypoints(Part.PartId).Num()-3 &&
            !Scene.HasTransitGap(Prev,P,Center,.8,Issue))return false;
        const int32 Count=FMath::Max(1,FMath::CeilToInt(FMath::Max(FVector::Dist(P.TransformPosition(Center),Prev.TransformPosition(Center))/2.,
            FMath::RadiansToDegrees(P.GetRotation().AngularDistance(Prev.GetRotation()))/2.)));
        for(int32 I=1;I<=Count;++I)
        {
            const FTransform Load=BlendAtCenter(Prev,P,Center,double(I)/Count);
            if(Scene.CargoBlocked(Load,Issue))
            {
                Issue+=FString::Printf(TEXT(" · 좌석 경유점 %d · 중심 차체 좌표 cm %s"),Path.Num()+1,
                    *Car.InverseTransformPosition(Load.TransformPosition(Center)).ToCompactString());
                return false;
            }
        }
        Path.Add(P.GetRelativeTransform(Car));
    }
    return true;
}

// Search offsets and whole-seat rotations at successive cross-sections of the
// rear-door passage. Each edge moves the solid seat about its physical centre.
using FSeatReachTest=TFunctionRef<bool(const FTransform&,int32,const AFactoryCabinArm::FElbowSample*,AFactoryCabinArm::FElbowSample&)>;
bool RepairSeatPath(const TArray<FTransform>& Guide,const FTransform& Car,const FVector& Center,bool RigidSeat,
    const FFactorySeatClearance& Scene,bool Reverse,TArray<FTransform>& Path,FString& Issue,const FTransform* Grip,
    FSeatReachTest Reach,TArray<AFactoryCabinArm::FElbowSample>* Hints=nullptr)
{
    auto Obstructed=[&](const FTransform& Pose)
    {
        if(Scene.CargoBlocked(Pose,Issue))return true;
        if(!Grip)return false;
        const FTransform Face=*Grip*Pose;
        for(double Axial:{1.,15.})
        {
            const auto Shape=Axial==1.?FVector(6.,6.,1.):FVector(3.,3.,13.);
            const auto Box=FTransform(FVector(0,0,Axial))*Face;
            if(Scene.Blocked(Box,Shape+FVector(.15),Axial>2.?&Pose:nullptr,Issue))return true;
        }
        return false;
    };
    struct FNode
    {
        FTransform Pose;
        FIntVector Pos=FIntVector::ZeroValue,Rot=FIntVector::ZeroValue;
        double Cost=0.;
        int32 Parent=INDEX_NONE;
        AFactoryCabinArm::FElbowSample Elbow;
    };
    TArray<FNode> Nodes;
    TArray<int32> Frontier;
    const int32 Start=Reverse?Guide.Num()-1:0,Step=Reverse?-1:1;
    auto NominalPose=[&](int32 Index){return Guide[Index]*Car;};
    const auto Initial=NominalPose(Start);
    if(Obstructed(Initial))
    {
        Scene.CargoBlocked(Initial,Issue,true);
        Issue+=TEXT(" · 탐색 시작 자세");return false;
    }
    Nodes.Add({Initial});
    if(!Reach(Initial,Start,nullptr,Nodes[0].Elbow))return false;
    Frontier.Add(0);
    for(int32 Layer=1;Layer<Guide.Num();++Layer)
    {
        const int32 Index=Start+Step*Layer;
        const auto Nominal=NominalPose(Index);
        TArray<FNode> Next;
        TSet<uint64> Accepted,Blocked;
        for(int32 Parent:Frontier)
        {
            const FNode& From=Nodes[Parent];
            // Preserve, recentre, translate in each axis, or change roll,
            // pitch or yaw. Carry the residual to the next cross-section.
            for(int32 Move=0;Move<14;++Move)
            {
                auto P=From.Pos,R=From.Rot;
                if(Move==1 || Layer==Guide.Num()-1){P=R=FIntVector::ZeroValue;}
                else if(Move>=2)
                {
                    const int32 Axis=(Move-2)/2,Delta=Move%2?1:-1;
                    if(Axis<3)P[Axis]+=Delta;else R[Axis-3]+=Delta;
                }
                if(P.GetAbsMax()>6 || R.GetAbsMax()>4)continue;
                uint64 Key=0;
                for(int32 D:{P.X,P.Y,P.Z,R.X,R.Y,R.Z})Key=Key*16+(D+7);
                if(Accepted.Contains(Key)||Blocked.Contains(Key))continue;
                const FQuat Turn=Car.GetRotation()*FRotator(R.Y*7.,R.Z*8.,R.X*7.).Quaternion()*Car.GetRotation().Inverse();
                FTransform Pose=RotateAtCenter(Nominal,Center,Turn);
                Pose.AddToTranslation(Car.TransformVectorNoScale(FVector(P.X*3.,P.Y*3.,P.Z*3.)));
                if(Obstructed(Pose)){Blocked.Add(Key);continue;}
                const int32 N=FMath::Max(1,FMath::CeilToInt(FMath::Max(
                    FVector::Distance(From.Pose.TransformPosition(Center),Pose.TransformPosition(Center))/2.,
                    FMath::RadiansToDegrees(From.Pose.GetRotation().AngularDistance(Pose.GetRotation()))/2.)));
                bool Valid=true;
                for(int32 J=1;J<N && Valid;++J)
                    Valid=!Obstructed(BlendAtCenter(From.Pose,Pose,Center,double(J)/N));
                if(!Valid)continue;
                const int32 Edge=FMath::Max(Index,Index-Step);
                if(RigidSeat && Edge<Guide.Num()-3 &&
                    !Scene.HasTransitGap(From.Pose,Pose,Center,.8,Issue))continue;
                const double Cost=.15*From.Cost+FVector(P).SizeSquared()+.9*FVector(R).SizeSquared()+
                    .1*(FVector(P-From.Pos).SizeSquared()+FVector(R-From.Rot).SizeSquared());
                FNode Candidate{Pose,P,R,Cost,Parent};
                if(!Reach(Pose,Index,&From.Elbow,Candidate.Elbow))continue;
                Accepted.Add(Key);
                Next.Add(MoveTemp(Candidate));
            }
        }
        if(Next.IsEmpty())
        {
            Issue+=FString::Printf(TEXT(" · %s 탐색 경유점 %d/%d"),
                Reverse?TEXT("역방향"):TEXT("정방향"),Index+1,Guide.Num());
            return false;
        }
        Next.Sort([](const FNode& A,const FNode& B){return A.Cost<B.Cost;});
        Frontier.Reset();
        const int32 Keep=FMath::Min(Next.Num(),36);
        for(int32 J=0;J<Keep;++J)
        {
            // Include distant alternatives before entering a narrow opening.
            const int32 Pick=J<Keep/2?J:Keep/2+(J-Keep/2)*(Next.Num()-Keep/2)/FMath::Max(1,Keep-Keep/2);
            Frontier.Add(Nodes.Add(Next[Pick]));
        }
    }
    Path.SetNum(Guide.Num());
    if(Hints)Hints->SetNum(Guide.Num());
    int32 Current=Frontier[0];
    for(int32 I=Guide.Num()-1;I>=0;--I)
    {
        Path[Start+Step*I]=Nodes[Current].Pose.GetRelativeTransform(Car);
        if(Hints)(*Hints)[Start+Step*I]=Nodes[Current].Elbow;
        Current=Nodes[Current].Parent;
    }
    return true;
}

bool RepairSeatIngress(const AFactoryPhysicsBody& Part,const FTransform& Car,const FTransform& Mounted,
    const FFactorySeatClearance& Scene,bool Reverse,TArray<FTransform>& Path,FString& Issue,const FTransform* Grip=nullptr,
    AFactoryCabinArm* Arm=nullptr,const AActor* Wrist=nullptr,TArray<AFactoryCabinArm::FElbowSample>* Hints=nullptr,
    const TArray<FTransform>* PriorIngress=nullptr)
{
    const auto& Guide=IngressWaypoints(Part.PartId);
    const double Side=SeatSide(Part.PartId);
    const FVector Center=Part.ShapeInVisual.GetLocation();
    TArray<FTransform> Nominal;
    if(PriorIngress && PriorIngress->Num()==Guide.Num())Nominal=*PriorIngress;
    else for(const auto& W:Guide)Nominal.Add(SeatPose(W,Car,Mounted,Center,Side).GetRelativeTransform(Car));
    auto Reach=[&](const FTransform& Pose,int32 Leg,const AFactoryCabinArm::FElbowSample* Prev,AFactoryCabinArm::FElbowSample& Out)
    {
        if(!Arm || !Grip)return true;
        TArray<AFactoryCabinArm::FElbowSample> Pair;
        if(Prev)Pair.Add(*Prev);
        if(!Arm->PlanElbow(FTransform(FVector(0,0,1))*(*Grip)*Pose,Wrist,Part,Pose,Pair,Issue,Scene,100+Leg,nullptr,Prev!=nullptr))return false;
        Out=Pair.Last();
        return true;
    };
    return RepairSeatPath(Nominal,Car,Center,FFactoryModuleStation::TracksRigidSeat(Part.PartId),Scene,Reverse,Path,Issue,Grip,Reach,Hints);
}

FTransform CushionGoal(const FTransform& Mount,const FTransform& Car,FVector Offset,double Pitch)
{
    FTransform Result=Mount;
    if(Pitch!=0.)
    {
        static const auto Anchors=[](){
            TArray<FFactorySeatMountPoint> Points;
            FFactorySeatDatumInspection::AppendPoints(TEXT("Seat_Rear_Cushion"),FVector::ZeroVector,FTransform::Identity,Points);
            return Points;
        }();
        const FVector Pivot=(Anchors[0].Position+Anchors[1].Position)*.5;
        const FVector Axis=Mount.TransformVectorNoScale((Anchors[1].Position-Anchors[0].Position).GetSafeNormal());
        Result=RotateAtCenter(Mount,Pivot,FQuat(Axis,FMath::DegreesToRadians(Pitch)));
    }
    return Translated(Result,Car.TransformVectorNoScale(Offset));
}

struct FCorridor{TArray<FTransform> Route;FSeatObstruction Last;TArray<AFactoryCabinArm::FElbowSample> Hints;TOptional<FVector> CushionOffset;double Pitch=0.;};

bool BackrestPocketClear(const TArray<FTransform>& Route,const FTransform& Car,const FTransform& Mount,
    const FVector& Centre,const FFactorySeatClearance& Scene,FString& Issue)
{
    if(Route.Num()<5)return false;
    if(!Scene.HasTransitGap(Route.Last()*Car,Mount,Centre,.006,Issue))return false;
    for(int32 J=Route.Num()-4;J<Route.Num();++J)
        if(!Scene.HasTransitGap(Route[J-1]*Car,Route[J]*Car,Centre,.018,Issue))return false;
    return true;
}

// Align the whole seat, including the far side of both hinge brackets. Small
// changes of grip attitude at a fixed centre can move that edge several mm.
// Work outwards from the mount so each retained node has a verified exit.
bool FitBackrestPocket(FCorridor& Corridor,const FTransform& Car,const FTransform& Mount,const FVector& Centre,
    const FFactorySeatClearance& Scene)
{
    FString Issue;
    auto& Route=Corridor.Route;
    if(BackrestPocketClear(Route,Car,Mount,Centre,Scene,Issue))return true;
    if(Route.Num()<5)return false;
    struct FNode {FTransform Pose;int32 Next;};
    TArray<FNode> Layers[4];
    const int32 First=Route.Num()-4;
    for(int32 K=3;K>=0;--K)
    {
        const auto Nominal=Route[First+K];
        FRandomStream Random(1244+K);
        auto Try=[&](const FVector& Move,const FVector& Turn)
        {
            const double A=Turn.Size();
            auto Pose=RotateAtCenter(Nominal,Centre,A>UE_SMALL_NUMBER?FQuat(Turn/A,FMath::DegreesToRadians(A)):FQuat::Identity);
            Pose.AddToTranslation(Move);
            const auto World=Pose*Car;
            if(Scene.CargoBlocked(World,Issue,false,.018))return;
            if(K==0 && !Scene.HasTransitGap(Route[First-1]*Car,World,Centre,.018,Issue))return;
            int32 Parent=INDEX_NONE;
            if(K==3)
            {
                if(!Scene.HasTransitGap(World,Mount,Centre,.006,Issue))return;
            }
            else
            {
                const auto& Next=Layers[K+1];
                for(int32 J=0;J<Next.Num();++J)
                    if(Scene.HasTransitGap(World,Next[J].Pose*Car,Centre,.018,Issue)){Parent=J;break;}
                if(Parent==INDEX_NONE)return;
            }
            Layers[K].Add({Pose,Parent});
        };
        Try(FVector::ZeroVector,FVector::ZeroVector);
        // Include coupled rotations/translations at every scale before filling
        // the beam. A straight lift or a single-axis translation can hit a peg.
        for(int32 N=0;N<210 && Layers[K].Num()<(K==0?1:14);++N)
        {
            const double Scales[]={.12,.4,.9,1.8,3.};
            const double Scale=Scales[N%UE_ARRAY_COUNT(Scales)];
            FVector Axis=FVector::ZeroVector;Axis[(N/5)%3]=(N/15)%2?1.:-1.;
            if(N<30)Try(Axis*Scale,FVector::ZeroVector);
            else if(N<60)Try(FVector::ZeroVector,Axis*Scale);
            else Try(Random.VRand()*Scale,Random.VRand()*(1.5*Scale));
        }
        if(Layers[K].IsEmpty())return false;
    }
    int32 Parent=0;
    for(int32 K=0;K<4;++K)
    {
        const auto& Node=Layers[K][Parent];
        Route[First+K]=Node.Pose;
        Parent=Node.Next;
    }
    Corridor.Hints.Reset();
    return true;
}

static bool WidenBackrestApproach(FCorridor& Candidate,const FTransform& Car,const FTransform& Mount,const FVector& Centre,
    const FFactorySeatClearance& Scene)
{
    const int32 K=Candidate.Route.Num()-2;
    if(K<1)return false;
    const auto Before=Candidate.Route[K-1]*Car;
    const auto Original=Candidate.Route[K];
    FString Issue;
    // Keep the fastener datum fixed. Both the bracket lead-in and the preceding
    // seam crossing can move. Certify every complete stroke, including the last.
    TArray<FTransform,TInlineAllocator<8>> Ends;
    for(double Lateral:{0.,-.06,.06,-.14,.14}) for(double Lift:{0.,.08,-.08})
    {
        auto End=Translated(Candidate.Route.Last(),FVector(0.,Lateral,Lift))*Car;
        if(Ends.Num()<8 && Scene.HasTransitGap(End,Mount,Centre,.012,Issue))Ends.Add(End);
    }
    for(double Gap:{.08,.05,.03}) for(const auto& End:Ends)
        for(double Lateral:{0.,-.12,.12,-.26,.26}) for(double Roll:{0.,-.25,.25,-.55,.55})
        {
            auto Next=RotateAtCenter(Original,Centre,FQuat(FVector::ForwardVector,FMath::DegreesToRadians(Roll)));
            Next.AddToTranslation(FVector::RightVector*Lateral);
            const auto Mid=Next*Car;
            const auto Entry=BlendAtCenter(Before,Mid,Centre,.55);
            const auto Exit=BlendAtCenter(Mid,End,Centre,.45);
            if(!Scene.HasTransitGap(Entry,Mid,Centre,Gap,Issue) ||
                !Scene.HasTransitGap(Mid,Exit,Centre,Gap,Issue) ||
                !Scene.HasTransitGap(Before,Entry,Centre,.03,Issue) ||
                !Scene.HasTransitGap(Exit,End,Centre,.019,Issue))continue;
            Candidate.Route[K]=Next;
            Candidate.Route.Last()=End.GetRelativeTransform(Car);
            Candidate.Hints.Reset();
            UE_LOG(LogTemp,Display,TEXT("SEAT_BACK_CLEARANCE waypoint=%d lateral_mm=%.1f roll_deg=%.2f gap_mm=%.2f"),
                K,10.*Lateral,Roll,10.*Gap);
            return true;
        }
    return false;
}
bool ClearCushionFinish(const TArray<FTransform>& Path,const FTransform& Car,const FTransform& Mount,
    const FVector& Centre,const FFactorySeatClearance& Scene,double Tolerance,FString& Issue,bool DockChecked=false)
{
    if(Path.Num()<6 || (!DockChecked && !Scene.CheckCushionDock(Path.Last()*Car,Mount,Centre,Tolerance,Issue)))return false;
    for(int32 I=Path.Num()-1;I>=Path.Num()-5;--I)
        if(Scene.TransitGapCm(Path[I-1]*Car,Path[I]*Car,Centre,true)<=0.)
        {
            Issue=FString::Printf(TEXT("방석 전체 형상 연속 여유 0.30 mm 미확보 · 경유점 %d"),I);
            return false;
        }
    return true;
}

bool PlanCushionFinish(FCorridor& Candidate,const FTransform& Car,const FTransform& Mount,const FVector& Centre,
    const FFactorySeatClearance& Scene,double Tolerance,FString& Issue)
{
    if(ClearCushionFinish(Candidate.Route,Car,Mount,Centre,Scene,Tolerance,Issue))return true;
    if(Candidate.Route.Num()<6)return false;
    // The guide for the hard base does not prescribe the upholstered part's
    // last approach. Try levelling in the cabin, then settling vertically.
    const int32 First=Candidate.Route.Num()-5;
    const FTransform InCar=Mount.GetRelativeTransform(Car);
    for(double DockHeight:{1.,2.,.5,3.})
    {
        const FTransform Dock=Translated(InCar,FVector::UpVector*DockHeight);
        if(!Scene.CheckCushionDock(Dock*Car,Mount,Centre,Tolerance,Issue))continue;
        for(double Lift:{0.,3.,6.,9.}) for(double Lateral:{0.,-3.,3.}) for(double Forward:{0.,3.,-3.})
        {
            TArray<FTransform> Trial=Candidate.Route;
            for(int32 I=First;I<Trial.Num();++I)
            {
                const double T=double(I-First+1)/(Trial.Num()-First);
                Trial[I]=BlendAtCenter(Trial[First-1],Dock,Centre,T);
                Trial[I].AddToTranslation(FVector(Forward,Lateral,Lift)*FMath::Sin(PI*T));
            }
            if(!ClearCushionFinish(Trial,Car,Mount,Centre,Scene,Tolerance,Issue,true))continue;
            Candidate.Route=MoveTemp(Trial);
            Candidate.Hints.Reset();
            return true;
        }
    }
    return false;
}

struct FSeatSearch
{
    TOptional<FVector> CushionOffset;
    double Pitch=0.;
    TArray<FTransform> PriorIngress;
    TArray<FTransform> PreparedIngress;
    TOptional<FFactorySeatClearance> Scene;
    TArray<FCorridor> Corridors;
    FString CargoFailure;
    TArray<FTransform> Tested;
    bool Survey=true;
};

bool ProbeContact(AFactoryPhysicsBody& Part,const FVector& Outward,bool Glass,FTransform& Contact,
    const AFactoryPhysicsBody& Vehicle,const FTransform& Mounted,const AFactoryPhysicsBody* Wrist,
    AFactoryCabinArm& Arm,const TArray<FVector>& Rejected,FString& Diagnostic,bool Study,TArray<FTransform>& ExitInVehicle,
    TArray<FTransform>& IngressInVehicle,FSeatSearch& Search,const FFactoryRobotSettings& Settings,bool LowerFrame=false)
{
    // Query this specific workpiece's cooked collision; unrelated product
    // roots frequently share a CAD origin. Never infer the surface from it.
    // The bench's clamp pads belong to the carrier rail. The backrest angle
    // changes the load bounds and COM, but does not move the pads.
    const FVector Center = Part.PartId==AFactoryFoldingBench::PartId ?
        Part.VisualPose().GetLocation() : Part.Body->GetComponentLocation();
    const double Radius = Part.Body->Bounds.SphereRadius + 10;
    const FVector Right = FVector::CrossProduct(Outward, FVector::UpVector).GetSafeNormal();
    const FVector Up = FVector::CrossProduct(Right, Outward).GetSafeNormal();
    struct FOption{double Score;FTransform Face;FShoeContact Sample;};
    TArray<FOption,TInlineAllocator<49>> Options;
    FShoeContact Selected;
    const bool FrontSeat=Part.PartId.Contains(TEXT("Seat_Front_")) && !Part.PartId.EndsWith(TEXT("_Row"));
    const TArray<double> Grid=FrontSeat?TArray<double>{0,-4,4,-8,8,-12,12,-16,16,-20,20,-24,24}
        :TArray<double>{0,-8,8,-16,16,-24,24};
    TArray<FFactorySeatMountPoint> Feet;
    if(FrontSeat && Part.Visual.IsValid())
        if(const auto* Module=Cast<AVehicleProcessModule>(Part.Visual->GetOwner()))
            FFactorySeatDatumInspection::AppendPoints(Module->ModuleId.ToString(),Module->MeshOffsetCm,FTransform::Identity,Feet);
    const TArray<double> Heights=LowerFrame?TArray<double>{-30.,-34.,-38.,-42.,-46.}:Grid;
    for (double Height : Heights)
    {
        for (double Lateral : Grid)
        {
            const FVector Aim = Center + Right * Lateral + Up * Height;
            FHitResult Hit;
            FCollisionQueryParams Params;
            if (Part.Body->LineTraceComponent(Hit, Aim + Outward * Radius, Aim - Outward * Radius, Params)
                && FVector::DotProduct(Hit.ImpactNormal, Outward) > .45)
            {
                if(LowerFrame && !OnLowerFrame(Part,Hit.ImpactPoint,Feet))continue;
                const FVector Local=Part.VisualPose().InverseTransformPosition(Hit.ImpactPoint);
                if(Part.PartId==AFactoryFoldingBench::PartId &&
                    (FMath::Abs(Local.Y)<56.5 || FMath::Abs(Local.X)>16.1 || FMath::Abs(Local.Z)>1.5))continue;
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
                    const FVector Normal=Part.VisualPose().InverseTransformVectorNoScale(Face.GetUnitAxis(EAxis::Z));
                    // The opposite seat may offer a homologous support patch.
                    // Only rank an actual ray-tested surface on that workpiece.
                    const double Side=SeatSide(Part.PartId);
                    const bool MeasuredPickup=FrontSeat &&
                        FVector::DistSquared(Local,FVector(-11.97,-Side*22.09,4.02))<1. &&
                        Normal.Dot(FVector(.66,Side*.62,.42))>.995;
                    const FVector RearNormal=FVector(-.80,Side*.60,-.08).GetSafeNormal();
                    const bool RearFacePickup=FrontSeat &&
                        FVector::DistSquared(Local,FVector(-36.32,Side*20.02,20.00))<1. &&
                        Normal.Dot(RearNormal)>.995;
                    const double RearPatchScore=RearFacePickup?120.-1.e4*FVector::DistSquared(Normal,RearNormal):0.;
                    const double Score=RearPatchScore+(MeasuredPickup?100.:0.)+(AuditedPatch?2.:0.)+(FrontSeat?Candidate.Flat*3.:0.)+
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
    auto& Scene=Search.Scene;
    auto& Corridors=Search.Corridors;
    if(!Search.PreparedIngress.IsEmpty() && !Scene.IsSet())
    {
        const auto Car=Vehicle.VisualPose();
        Scene.Emplace(Part,Wrist,Mounted);
        const auto& Path=Search.PreparedIngress;
        const auto Centre=Part.ShapeInVisual.GetLocation();
        bool Clear=true;
        for(int32 I=0;I<=Path.Num() && Clear;++I)
        {
            const FTransform From=Path[FMath::Max(0,I-1)]*Car;
            const FTransform To=I==Path.Num()?Mounted:Path[I]*Car;
            Clear=I>0&&I<Path.Num()-3 ? Scene->HasTransitGap(From,To,Centre,.8,Blocker) :
                Scene->HasTransitGap(From,To,Centre,0.,Blocker);
        }
        if(Clear)Corridors.AddDefaulted_GetRef().Route=Path;
        else {Search.PreparedIngress.Reset();Scene.Reset();}
    }
    if(PlanSeatLinks(Part.PartId) && !Scene.IsSet())
    {
        Scene.Emplace(Part,Wrist,Mounted);
        const double Variants[][4]={{0,0,0,0},{0,-6,0,-12},{0,6,0,12},{0,-10,4,16},{0,10,3,-16},
            {4,-4,-3,-20},{-4,4,4,20},{0,0,0,20},{0,0,0,-20},{0,-8,1,0},{0,4,2,0},{4,0,-3,0}};
        FString FirstIssue;
        for(const auto& V:Variants)
        {
            FCorridor C;
            if(ClearSeatIngress(Part,Vehicle.VisualPose(),Mounted,*Scene,FVector(V[0],V[1],V[2]),V[3],C.Route,Blocker))
                Corridors.Add(MoveTemp(C));
            else if(FirstIssue.IsEmpty())FirstIssue=Blocker;
        }
        if(Study)UE_LOG(LogTemp,Display,TEXT("SEAT_CARGO_CORRIDORS %s clear=%d/%d first=%s"),*Part.PartId,Corridors.Num(),UE_ARRAY_COUNT(Variants),*FirstIssue);
        if(!Search.PriorIngress.IsEmpty())
        {
            FCorridor C;
            if(RepairSeatIngress(Part,Vehicle.VisualPose(),Mounted,*Scene,false,C.Route,Blocker,nullptr,nullptr,nullptr,nullptr,&Search.PriorIngress))
                Corridors.Insert(MoveTemp(C),0);
        }
        if(Corridors.IsEmpty() || !Search.PriorIngress.IsEmpty())
        {
            for(bool Reverse:{false,true})
            {
                FCorridor C;
                if(RepairSeatIngress(Part,Vehicle.VisualPose(),Mounted,*Scene,Reverse,C.Route,Blocker))Corridors.Add(MoveTemp(C));
                if(Study)UE_LOG(LogTemp,Display,TEXT("SEAT_CARGO_SEARCH %s reverse=%d candidates=%d last=%s"),*Part.PartId,Reverse,Corridors.Num(),*Blocker);
            }
        }
        if(Part.PartId==TEXT("module:Seat_Rear_Cushion"))
        {
            const double Fit=.1*FMath::Min(Settings.PositionMm,FFactorySeatDatumInspection::LimitMm);
            for(int32 I=Corridors.Num()-1;I>=0;--I)
                if(!PlanCushionFinish(Corridors[I],Vehicle.VisualPose(),Mounted,Part.ShapeInVisual.GetLocation(),*Scene,
                    Fit,Blocker))
                    Corridors.RemoveAt(I);
            if(Corridors.IsEmpty())
            {
                const auto Car=Vehicle.VisualPose();
                const auto Centre=Part.ShapeInVisual.GetLocation();
                const auto Mount=Mounted.GetRelativeTransform(Car);
                TArray<FTransform> Seed=Search.PriorIngress;
                if(Seed.IsEmpty())for(const auto& W:IngressWaypoints(Part.PartId))
                    Seed.Add(SeatPose(W,Car,Mounted,Centre,SeatSide(Part.PartId)).GetRelativeTransform(Car));
                FString DockIssue;
                // Survey the real mounting pocket. Small translations keep
                // the design attitude and leave tolerance for both fixtures.
                TArray<FVector> Offers;
                Offers.Add(FVector::ZeroVector);
                if(!Scene->CheckCushionDock(Mounted,Mounted,Centre,Fit,DockIssue))
                    Blocker=TEXT("방석 명목 장착 자세의 간섭 · ")+DockIssue;
                const FString NominalIssue=Blocker;
                for(double FitFraction:{.2,.45,.7})
                    for(const FVector& Dir:{FVector(0,1,0),FVector(0,-1,0),FVector(1,0,0),FVector(-1,0,0),
                        FVector(1,1,0),FVector(1,-1,0),FVector(-1,1,0),FVector(-1,-1,0),FVector(0,0,1),FVector(0,0,-1)})
                        Offers.Add(Dir.GetSafeNormal()*(FitFraction*Fit));
                int32 ClearTerminals=0,ClearDocks=0;
                const double Angle=FMath::Min(Settings.AngleDeg,1.);
                int32 Checked=0;
                for(double Pitch:{0.,.35*Angle,-.35*Angle,.75*Angle,-.75*Angle}) for(const FVector& Offset:Offers)
                {
                    if(!Corridors.IsEmpty())break;
                    const auto Seat=CushionGoal(Mount,FTransform::Identity,Offset,Pitch);
                    const auto WorldSeat=Seat*Car;
                    const double Room=Fit-FMath::Max(Offset.Size(),FVector::Dist(Mount.GetLocation(),Seat.GetLocation()));
                    if(Room<.15*Fit)continue;
                    ++Checked;
                    if(!Scene->CheckCushionDock(WorldSeat,WorldSeat,Centre,Room,DockIssue))continue;
                    ++ClearTerminals;
                    // Generate pocket entries even when the legacy hard-base
                    // endpoint is blocked by a previously installed bolster.
                    const int32 First=Seed.Num()-5;
                    const FTransform Above=Seed[First-1];
                    // Reverse the final stroke about the leading hook axis or the centre.
                    // With both bolsters fitted, raising the cushion vertically snags the
                    // rear corners. Also test sliding forward while the front edge rises.
                    for(double Height:{1.,.4,2.,3.}) for(double Forward:{1.,2.,-.5,0.,3.})
                    for(double Tilt:{-2.,0.,2.,-5.,5.}) for(double Lateral:{0.,-.5,.5})
                    {
                        if(!Corridors.IsEmpty())break;
                        auto Dock=RotateAtCenter(Seat,Centre,FQuat(FVector::RightVector,FMath::DegreesToRadians(Tilt)));
                        Dock.AddToTranslation(FVector(Forward,Lateral,Height));
                        if(Scene->CargoBlocked(Dock*Car,DockIssue,false,.03))continue;
                        if(!Scene->CheckCushionDock(Dock*Car,WorldSeat,Centre,Room,DockIssue))continue;
                        ++ClearDocks;
                        for(int32 I=First;I<Seed.Num();++I)
                            Seed[I]=BlendAtCenter(Above,Dock,Centre,double(I-First+1)/(Seed.Num()-First));
                        for(bool Reverse:{true,false})
                        {
                            FCorridor NewPath;
                            if(RepairSeatIngress(Part,Car,Mounted,*Scene,Reverse,NewPath.Route,Blocker,nullptr,nullptr,nullptr,nullptr,&Seed) &&
                                PlanCushionFinish(NewPath,Car,WorldSeat,Centre,*Scene,Room,Blocker))
                            {NewPath.CushionOffset=Offset;NewPath.Pitch=Pitch;Corridors.Add(MoveTemp(NewPath));break;}
                        }
                    }
                }
                if(Corridors.IsEmpty())Blocker=FString::Printf(TEXT("%s · 허용 끝자세 %d/%d개 · 연결 가능한 최종 진입 %d개 · %s"),
                    *NominalIssue,ClearTerminals,Checked,ClearDocks,*DockIssue);
                if(Study)UE_LOG(LogTemp,Display,TEXT("CUSHION_POCKET_SEARCH routes=%d result=%s"),Corridors.Num(),*Blocker);
            }
        }
        if(Part.PartId==TEXT("module:Seat_Rear_Back_R")&&!Corridors.IsEmpty())
        {
            auto Wider=Corridors[0];
            if(WidenBackrestApproach(Wider,Vehicle.VisualPose(),Mounted,Part.ShapeInVisual.GetLocation(),*Scene))
                Corridors.Insert(MoveTemp(Wider),0);
        }
        if(Part.PartId.Contains(TEXT("Seat_Rear_Back_")) && !Corridors.IsEmpty())
        {
            const auto Car=Vehicle.VisualPose();
            const auto Centre=Part.ShapeInVisual.GetLocation();
            TArray<FCorridor> Accepted;
            for(auto& C:Corridors)
            {
                if(!BackrestPocketClear(C.Route,Car,Mounted,Centre,*Scene,Blocker))continue;
                Accepted.Add(MoveTemp(C));
            }
            if(Accepted.IsEmpty())
                for(int32 I=0;I<FMath::Min(4,Corridors.Num());++I)
                    if(FitBackrestPocket(Corridors[I],Car,Mounted,Centre,*Scene))
                    {Accepted.Add(MoveTemp(Corridors[I]));break;}
            Corridors=MoveTemp(Accepted);
            if(Study)UE_LOG(LogTemp,Display,TEXT("SEAT_BACK_POCKET %s certified=%d last=%s"),*Part.PartId,Corridors.Num(),*Blocker);
            if(Corridors.IsEmpty())Blocker=TEXT("등받이 브래킷 연속 진입 여유 부족 · ")+Blocker;
        }
        Search.CargoFailure=FirstIssue+TEXT(" · ")+Blocker;
    }
    if(Scene.IsSet() && Corridors.IsEmpty()){Diagnostic=Search.CargoFailure;return false;}
    int32 CandidateIndex=0;
    TArray<FTransform,TInlineAllocator<4>> Representatives;
    for(const auto& Option:Options)
    {
        if(Scene.IsSet())
        {
            if(Search.Tested.ContainsByPredicate([&](const FTransform& P){return Close(P,Option.Face,.04,.4);}))continue;
            if(Search.Survey && Representatives.ContainsByPredicate([&](const FTransform& P){return Close(P,Option.Face,7.,25.);}))continue;
            if(Search.Survey && Representatives.Num()==4)break;
            if(Search.Survey)Representatives.Add(Option.Face);
            Search.Tested.Add(Option.Face);
        }
        ++CandidateIndex;
        bool Clear=!Scene.IsSet();
        const FTransform FaceInPart=Option.Face.GetRelativeTransform(Part.VisualPose());
        const FVector COM=Part.VisualPose().InverseTransformPosition(Part.Body->GetCenterOfMass());
        const double WeightN=Part.MassKg*FMath::Abs(Part.GetWorld()->GetGravityZ())*.01;
        const double CapacityN=Settings.GripN*Settings.Friction;
        double PeakNm=0.;
        if(LowerFrame)
        {
            const FVector Base=FaceInPart.GetLocation(),ShaftEnd=FaceInPart.TransformPosition(FVector(0,0,28));
            const bool MasksBolt=Feet.ContainsByPredicate([&](const FFactorySeatMountPoint& Foot)
            {
                FVector OnShaft,OnBolt;
                FMath::SegmentDistToSegmentSafe(Base,ShaftEnd,Foot.Position,Foot.Position+FVector::UpVector*10.,OnShaft,OnBolt);
                return FVector::DistSquared(OnShaft,OnBolt)<FMath::Square(5.);
            });
            if(Feet.Num()!=4 || MasksBolt){Blocker=TEXT("하부 체결 공구 접근 공간");continue;}
        }
        auto FitsBudget=[&](const TArray<FTransform>& Route)
        {
            PeakNm=0.;
            const FVector Flange=FaceInPart.TransformPosition(FVector(0,0,28));
            for(const auto& InVehicle:Route)
                PeakNm=FMath::Max(PeakNm,((InVehicle*Vehicle.VisualPose()).TransformVectorNoScale(COM-Flange)).Size2D()*.01*WeightN);
            return WeightN<=CapacityN*.8 && PeakNm<=CapacityN*.20*.8;
        };
        for(auto& C:Corridors)
        {
            if(!FitsBudget(C.Route))
            {Blocker=FString::Printf(TEXT("정적 하중 여유 부족 · %.1f N, %.1f N·m"),WeightN,PeakNm);continue;}
            const auto Seated=CushionGoal(Mounted,Vehicle.VisualPose(),C.CushionOffset.Get(FVector::ZeroVector),C.Pitch);
            if(SeatWristClears(Part,Vehicle,Seated,Option.Face,Wrist,Arm,Blocker,C.Last,Scene.GetValue(),ExitInVehicle,C.Route,C.Hints))
            {IngressInVehicle=C.Route;Search.CushionOffset=C.CushionOffset;Search.Pitch=C.Pitch;Clear=true;break;}
        }
        // Teach with the shoe in the search state when a cargo-only passage
        // fails. Preserve promising routes for neighboring contact patches.
        if(!Clear && (CandidateIndex==1 || (LowerFrame && CandidateIndex==Options.Num())))
        {
            // A narrow passage for the wrist alone is a useful seed for the
            // full connected IK solver. A greedy partial elbow branch may
            // die before reaching a pose reachable from the opposite end.
            for(int32 SearchMode=0;SearchMode<4 && !Clear;++SearchMode)
            {
                const bool Reverse=SearchMode%2==0, WithArm=SearchMode>=2;
                FCorridor Alternative;
                if(!RepairSeatIngress(Part,Vehicle.VisualPose(),Mounted,*Scene,Reverse,Alternative.Route,Blocker,&FaceInPart,
                    WithArm?&Arm:nullptr,Wrist,WithArm?&Alternative.Hints:nullptr))continue;
                if(Part.PartId==TEXT("module:Seat_Rear_Cushion") &&
                    !PlanCushionFinish(Alternative,Vehicle.VisualPose(),Mounted,Part.ShapeInVisual.GetLocation(),*Scene,
                        .1*FMath::Min(Settings.PositionMm,FFactorySeatDatumInspection::LimitMm),Blocker))continue;
                if(Part.PartId.Contains(TEXT("Seat_Rear_Back_")) &&
                    !BackrestPocketClear(Alternative.Route,Vehicle.VisualPose(),Mounted,Part.ShapeInVisual.GetLocation(),*Scene,Blocker))continue;
                if(FitsBudget(Alternative.Route) && SeatWristClears(Part,Vehicle,Mounted,Option.Face,Wrist,Arm,Blocker,Alternative.Last,*Scene,ExitInVehicle,Alternative.Route,Alternative.Hints))
                {IngressInVehicle=Alternative.Route;Clear=true;break;}
                Corridors.Add(MoveTemp(Alternative));
            }
        }
        if(!Clear)
        {
            if(Study && (CandidateIndex==1 || CandidateIndex%64==0))
                UE_LOG(LogTemp,Display,TEXT("SEAT_PLAN_REJECT %s candidate=%d/%d normal=%s reason=%s"),
                    *Part.PartId,CandidateIndex,Options.Num(),*Outward.ToCompactString(),*Blocker);
            continue;
        }
        Contact=Option.Face;
        Selected=Option.Sample;
        if(Scene.IsSet())UE_LOG(LogTemp,Display,TEXT("SEAT_GRASP_BUDGET %s lower_frame=%d mass_kg=%.2f weight_N=%.1f grip_N=%.1f mu=%.3f peak_flange_static_Nm=%.1f available_Nm=%.1f"),
            *Part.PartId,LowerFrame,Part.MassKg,WeightN,Settings.GripN,Settings.Friction,PeakNm,CapacityN*.20*.8);
        break;
    }
    if(!Selected.Near && !Blocker.IsEmpty())
        Diagnostic=FString::Printf(TEXT("시트 반입·공구 퇴피 공간 부족 · 접촉면 후보 %d개 · 간섭 설비 %s"),Options.Num(),*Blocker);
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
    return FString::Printf(TEXT("좌석 장착 기준점 %d 이탈 · 계측 %.2f mm · 물리 %.2f mm"),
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
        Point.TargetWorld=Installed.TransformPosition(Local);
        Point.SensedMm=10.*FVector::Distance(Part.Measured.TransformPosition(Local),Part.MeasuredTarget.TransformPosition(Local));
        Point.PhysicalMm=10.*FVector::Distance(Physical.TransformPosition(Local),Installed.TransformPosition(Local));
        if(!FMath::IsFinite(Point.SensedMm)||!FMath::IsFinite(Point.PhysicalMm))return Out;
        if(Point.ErrorMm()>Out.Points[Out.Worst].ErrorMm())Out.Worst=I;
    }
    Out.bValid=true;
    return Out;
}

TArray<FString> FFactoryModuleStation::DefaultPorts(bool Glass, bool AssembleRearSeatAsRow)
{
    if(Glass)return {TEXT("module:Windshield"),TEXT("module:RearGlass")};
    TArray<FString> Ports={TEXT("module:Seat_Front_L"),TEXT("module:Seat_Front_R")};
    if(AssembleRearSeatAsRow)Ports.Add(AFactoryFoldingBench::PartId);
    else FFactoryRearSeatParts::Jobs(Ports);
    return Ports;
}
bool FFactoryModuleStation::TracksRigidSeat(const FString& Id)
{
    return Id==TEXT("module:Seat_Front_L") || Id==TEXT("module:Seat_Front_R") || Id==AFactoryFoldingBench::PartId;
}
bool FFactoryModuleStation::Handles(const FString& Id)
{
    return Id == AFactoryFoldingBench::PartId || Id == TEXT("module:Seat_Front_Row") || Id == TEXT("module:Seat_Rear_Row")
        || Id == TEXT("module:Seat_Front_L") || Id == TEXT("module:Seat_Front_R")
        || (IsRearPiece(Id) && !Id.EndsWith(TEXT("Fixtures")))
        || Id == TEXT("module:Seat_Rear") || Id == TEXT("module:Windshield") || Id == TEXT("module:RearGlass");
}

namespace
{
FString P2SeatRoute(const FString& Id,bool WithFrontSeats=true)
{
    FString Directory=FPaths::ProjectContentDir()/TEXT("DigitalTwin/Routes/P2");
    // Commissioned with both measured front seats in place. The original
    // route remains an independently checkable alternative for other setups.
    if(WithFrontSeats && Id==AFactoryFoldingBench::PartId)Directory/=TEXT("InstalledFrontSeats");
    return Directory/(TEXT("seat_")+FPaths::MakeValidFileName(Id.RightChop(7))+TEXT(".route"));
}

bool CommissionFrontSeat()
{
    return FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest")) &&
        FParse::Param(FCommandLine::Get(),TEXT("FactoryPlanSeatIngress"));
}

}

FTransform FFactoryModuleStation::SupplyPose(const FString& Id, const FTransform& Dock, const FTransform& Mount,
    const AFactoryPhysicsBody* Load)
{
    // Separate side racks also leave a clear aisle for the product transfer.
    FVector Offset;
    if (IsGlass(Id))
        // Both racks stay alongside the cabin dock. Extending the rear-glass
        // rack along -X put it inside the upstream wheel robot's supply path.
        Offset = FVector(Id.EndsWith(TEXT("Windshield")) ? 15 : 80, 350, 65);
    else if (Id==AFactoryFoldingBench::PartId)
        // A separate rack leaves the full 35 cm inlet stroke and the front-left
        // seat's loaded pickup aisle clear when all suppliers start together.
        Offset=FVector(-45.,-480.,14.);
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
    FTransform Rack=Translated(Mount * Dock, Dock.TransformVectorNoScale(Offset));
    // The physical fixture owns its pose. A trajectory recorded for an earlier
    // fixture may seed the planner, but cannot rotate the delivered seat.
    int32 Rank=INDEX_NONE;
    if(Load && Id==TEXT("module:Seat_Front_L") && CommissionFrontSeat() &&
        FParse::Value(FCommandLine::Get(),TEXT("FactorySeatFixtureRank="),Rank))
    {
        // Explicit commissioning experiments can still evaluate tilted nests.
        const auto& Guide=IngressWaypoints(Id);
        struct FAttitude { FQuat Q;double Cost; };
        TArray<FAttitude> Options;
        for(const auto& W:Guide)
        {
            const auto Q=SeatPose(W,Dock,Mount*Dock,Load->ShapeInVisual.GetLocation(),SeatSide(Id)).GetRotation();
            if(Options.ContainsByPredicate([&](const auto& O){return Q.AngularDistance(O.Q)<.001;}))continue;
            double Cost=0.;
            for(const auto& Inside:Guide)if(Inside.Outward>=30. && Inside.Outward<=70.)
                Cost+=Q.AngularDistance(SeatPose(Inside,Dock,Mount*Dock,Load->ShapeInVisual.GetLocation(),SeatSide(Id)).GetRotation());
            Options.Add({Q,Cost});
        }
        Options.StableSort([](const auto& A,const auto& B){return A.Cost<B.Cost;});
        if(Options.IsValidIndex(Rank))
        {
            const FVector Pivot=Load->ShapeInVisual.GetLocation(),Extent=Load->Body->GetUnscaledBoxExtent();
            const double Before=FBox(-Extent,Extent).TransformBy(Load->ShapeInVisual*Rack).Min.Z;
            Rack=RotateAtCenter(Rack,Pivot,Options[Rank].Q*Rack.GetRotation().Inverse());
            const double After=FBox(-Extent,Extent).TransformBy(Load->ShapeInVisual*Rack).Min.Z;
            Rack.AddToTranslation(FVector::UpVector*(Before-After));
            UE_LOG(LogTemp,Display,TEXT("SEAT_FIXTURE_SELECTION rank=%d/%d rotation=%s rack=%s"),Rank,Options.Num(),
                *Rack.GetRelativeTransform(Dock).Rotator().ToCompactString(),*Rack.GetRelativeTransform(Dock).GetLocation().ToCompactString());
        }
    }
    return Rack;
}

namespace
{
FString SeatRouteFile(const FString& Directory,const FString& PartId)
{
    return Directory/(TEXT("seat_")+FPaths::MakeValidFileName(PartId.RightChop(7))+TEXT(".route"));
}

bool ReadWriteSeatSetup(FArchive& Ar,const FFactoryChaosPart& Part,const FTransform& Rack,const FTransform& Vehicle,
    const FTransform& Start,const FTransform& Base,bool* SettingsMatch=nullptr,bool* StartMatch=nullptr)
{
    uint32 Format=0x53454137;
    const UBodySetup* Shape=Part.Rigid->Body->GetBodySetup();
    if(!Shape)return false;
    const FGuid ExpectedGeometry=Part.FoldingSeat.IsValid()?Part.FoldingSeat->TransportGeometry(Shape->BodySetupGuid):Shape->BodySetupGuid;
    FGuid Geometry=ExpectedGeometry;
    FTransform Frames[]={Rack.GetRelativeTransform(Base),Vehicle.GetRelativeTransform(Base),
        Start.GetRelativeTransform(Base),Part.MountInVehicle};
    const auto& S=Part.Settings;
    const double LoadKg=Part.FoldingSeat.IsValid()?AFactoryFoldingBench::TransportMassKg:Part.Rigid->MassKg;
    const double Expected[]={S.Travel,S.Approach,S.Return,S.PositionMm,S.AngleDeg,S.Friction,S.GripN,S.VacuumPa,LoadKg};
    Ar<<Format<<Geometry;
    if(Format!=0x53454137)return false;
    if(!UFactoryCollisionShape::MatchesSourceGeometry(ExpectedGeometry,Geometry))
    {
        // Keep only the car-relative seed after a new collision cook.
        // The current body, grip, neighbours and connected IK are replanned.
        if(!SettingsMatch)return false;
        *SettingsMatch=false;
    }
    for(int32 I=0;I<UE_ARRAY_COUNT(Frames);++I)
    {
        const auto& Frame=Frames[I];
        FTransform Stored=Frame;
        Ar<<Stored;
        if(!Stored.IsValid() || !Stored.GetScale3D().Equals(Frame.GetScale3D(),.0001))return false;
        if(!Close(Stored,Frame,.3,.25))
        {
            // Changing the rack, dock or previous wrist stop invalidates the
            // full program. The loaded ingress is stored in the car frame and
            // can still seed a new collision and IK search for the same mount.
            if(!SettingsMatch || I==3)return false;
            if(I==2 && StartMatch)*StartMatch=false;
            else *SettingsMatch=false;
        }
    }
    for(double Setting:Expected)
    {
        double V=Setting;
        Ar<<V;
        if(!FMath::IsFinite(V))return false;
        if(!FMath::IsNearlyEqual(V,Setting,1.e-8))
        {
            if(!StartMatch)return false;
            // Revalidate the stored geometric corridor and solve the approach
            // for the current load, drive rate and grip settings.
            *StartMatch=false;
        }
    }
    return !Ar.IsError();
}
}

bool FFactoryModuleStation::SaveCycleSeatRoute(const FFactoryChaosPart& Part,const FString& File) const
{
    return Phase==EPhase::Done && Part.bHomeConfirmed && Arm.IsValid() && PlanSeatLinks(Part.Id) && !ExitInVehicle.IsEmpty() && WriteRoute(Part,File);
}

bool FFactoryModuleStation::CanResumeCheckpoint(FString& Why) const
{
    if((bSetupCompleted && (!Tool.IsValid() || !Arm.IsValid())) ||
        (Tool.IsValid() && (!Tool->HasFiniteState() || !Axes.IsValid() || UFactoryPhysicsConstraint::Broken(Axes.Get()))))
    {Why=TEXT("손목 구동기 연결 또는 물리 계측을 확인하세요.");return false;}
    return true;
}

bool FFactoryModuleStation::ResumeCheckpoint(bool Replacement,FString& Why)
{
    if(!CanResumeCheckpoint(Why))return false;
    if(Replacement || (!bSetupCompleted && !PartId.IsEmpty()))
    {
        // Keep the actual wrist and drive when retrying at a new feed.
        FFactoryModuleStation Fresh;
        Fresh.Tool=Tool;Fresh.Axes=Axes;Fresh.Arm=Arm;Fresh.DriveBase=DriveBase;
        Fresh.bReusingTool=Tool.IsValid() && Axes.IsValid();
        *this=MoveTemp(Fresh);return true;
    }
    if(FaultPhase.IsSet())
    {
        const auto At=FaultPhase.GetValue();FaultPhase.Reset();Next(At);
    }
    bReplanAfterPause=Phase==EPhase::Traverse && bTimedSeatRoute && SeatWaypoint>0 &&
        (PartId==TEXT("module:Seat_Front_L") || PartId==TEXT("module:Seat_Front_R"));
    bHoldingStop=false;Error.Reset();Stable=Elapsed=NoProgressSeconds=MountDeviationSeconds=0.;
    BestGoalDistanceCm=TNumericLimits<double>::Max();
    DepthHoldStarted=-1.;DepthVia.Reset();
    SeatReplan.Reset();ReplansAtKnot=0;LastReplanClock=-1.;
    DampingAttempts=0;ContactRetries=0;LastLinkTime=-1.;
    if(Tool.IsValid())Reference=Tool->Body->GetComponentTransform();
    return true;
}

bool FFactoryModuleStation::SaveVerifiedRoute(const FFactoryChaosPart& Part) const
{
    if(!Arm.IsValid() || !Part.bMounted || Part.Grip || ExitInVehicle.IsEmpty() ||
        !FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest")))return false;
    FString Directory=FPaths::ProjectSavedDir()/TEXT("BakedFactoryRoutes");
    if(bTimedSeatRoute && (Part.Id==TEXT("module:Seat_Front_L") || Part.FoldingSeat.IsValid()) &&
        (CommissionFrontSeat() || IFileManager::Get().FileSize(*P2SeatRoute(Part.Id))>0))
    {
        FString Tag;
        FParse::Value(FCommandLine::Get(),TEXT("FactoryReportTag="),Tag);
        Directory/=TEXT("P2");
        Directory/=FPaths::MakeValidFileName(Tag);
    }
    double ComparisonSpeed=1.;
    if(FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleTravelRatio="),ComparisonSpeed))
        Directory/=FString::Printf(TEXT("travel_%.3f"),ComparisonSpeed);
    return WriteRoute(Part,SeatRouteFile(Directory,Part.Id));
}

bool FFactoryModuleStation::WriteRoute(const FFactoryChaosPart& Part,const FString& File) const
{
    const auto& Samples=Arm->GetElbowRoute();
    const auto Base=Arm->WorkFrame();
    TArray<uint8> Data;
    FMemoryWriter Out(Data);
    if(!ReadWriteSeatSetup(Out,Part,Supply,PlanningVehicle,PlanningStart,Base))return false;
    FTransform Grip=GripInPart;
    Out<<Grip;
    int32 Count=Samples.Num();
    Out<<Count;
    for(const auto& S:Samples)
    {
        if(!S.Direction.IsUnit() || !S.Distal.IsUnit())return false;
        int32 Leg=S.Leg;
        const FTransform& Frame=Leg<=1?Supply:PlanningVehicle;
        auto Shoe=(S.Shoe*Base).GetRelativeTransform(Frame);
        auto Cargo=S.Payload.GetRelativeTransform(Frame);
        FVector D=S.Direction,Tip=S.Distal;
        Out<<Leg<<Shoe<<D<<Cargo<<Tip;
    }
    Count=ExitInVehicle.Num();
    Out<<Count;
    for(auto Pose:ExitInVehicle)Out<<Pose;
    Count=IngressInVehicle.Num();
    Out<<Count;
    for(auto Pose:IngressInVehicle)Out<<Pose;
    if(CushionOffsetInVehicle.IsSet()){auto Offset=CushionOffsetInVehicle.GetValue();double Pitch=CushionPitchDegrees;Out<<Offset<<Pitch;}
    return !Out.IsError() && IFileManager::Get().MakeDirectory(*FPaths::GetPath(File),true) && FFileHelper::SaveArrayToFile(Data,*File);
}

namespace
{
struct FStoredSeatProgram
{
    FTransform Grip;
    TArray<AFactoryCabinArm::FElbowSample> Samples;
    TArray<FTransform> Exit,Ingress;
    TOptional<FVector> DockOffset;
    double DockPitch=0.;
    bool SettingsMatch=true,StartMatch=true;
};

bool LoadSeatProgram(const FString& File,const FFactoryChaosPart& Part,const FTransform& Supply,const FTransform& PlanningVehicle,
    const FTransform& PlanningStart,const FTransform& Base,FStoredSeatProgram& Program,bool VariableIngress=false,TArray<uint8>* Header=nullptr)
{
    const int64 Size=IFileManager::Get().FileSize(*File);
    if(Size<=0 || Size>2*1024*1024)return false;
    TArray<uint8> Data;
    if(!FFileHelper::LoadFileToArray(Data,*File))return false;
    FMemoryReader In(Data);
    if(!ReadWriteSeatSetup(In,Part,Supply,PlanningVehicle,PlanningStart,Base,&Program.SettingsMatch,&Program.StartMatch))return false;
    if(Header){Header->Reset();Header->Append(Data.GetData(),int32(In.Tell()));}
    auto& Grip=Program.Grip;
    int32 Count=0;
    In<<Grip<<Count;
    if(!Grip.IsValid() || Count<2 || Count>8192)return false;
    auto& Samples=Program.Samples;
    Samples.Reserve(Count);
    for(int32 I=0;I<Count;++I)
    {
        AFactoryCabinArm::FElbowSample S;
        In<<S.Leg<<S.Shoe<<S.Direction<<S.Payload<<S.Distal;
        if(In.IsError() || !S.Shoe.IsValid() || !S.Payload.IsValid() || !S.Direction.IsUnit() || !S.Distal.IsUnit() || S.Leg<0 || S.Leg>1100)return false;
        const FTransform& Frame=S.Leg<=1?Supply:PlanningVehicle;
        S.Shoe=(S.Shoe*Frame).GetRelativeTransform(Base);
        S.Payload*=Frame;
        Samples.Add(S);
    }
    In<<Count;
    if(Count<1 || Count>64)return false;
    for(int32 I=0;I<Count;++I)
    {
        FTransform Pose;
        In<<Pose;
        if(!Pose.IsValid() || In.IsError())return false;
        Program.Exit.Add(Pose);
    }
    In<<Count;
    if(VariableIngress?(Count<5 || Count>96):Count!=IngressWaypoints(Part.Id).Num())return false;
    for(int32 I=0;I<Count;++I)
    {
        FTransform Pose;
        In<<Pose;
        if(!Pose.IsValid() || In.IsError())return false;
        Program.Ingress.Add(Pose);
    }
    if(Part.Id.EndsWith(TEXT("Rear_Cushion")) && !In.AtEnd())
    {
        FVector Offset;
        In<<Offset;
        if(Offset.ContainsNaN()||Offset.Size()>.071*FMath::Min(Part.Settings.PositionMm,FFactorySeatDatumInspection::LimitMm))return false;
        Program.DockOffset=Offset;
        if(!In.AtEnd())In<<Program.DockPitch;
        if(!FMath::IsFinite(Program.DockPitch)||FMath::Abs(Program.DockPitch)>.75*Part.Settings.AngleDeg)return false;
    }
    return In.AtEnd() && !In.IsError();
}
}

#include "FactoryFrontSeatPlanning.inl"

// Verify a short correction from the sensed workpiece pose. Include the carried
// hulls, wrist shoe and arm links over translation and rotation.
static bool ClearMeasuredSeatStroke(const FFactorySeatClearance& Scene,const AFactoryCabinArm& Arm,
    const AFactoryPhysicsBody& Load,const AFactoryPhysicsBody& Wrist,const FTransform& Grip,
    const FTransform& From,const FTransform& To,const FVector& Centre,double Radius,double Gap,FString& Blocker)
{
    if(!Scene.HasTransitGap(From,To,Centre,Gap,Blocker))return false;
    const double Arc=FVector::Dist(From.TransformPosition(Centre),To.TransformPosition(Centre))+
        Radius*From.GetRotation().AngularDistance(To.GetRotation());
    const int32 Steps=FMath::Max(1,FMath::CeilToInt(Arc/.75));
    for(int32 Sample=0;Sample<=Steps;++Sample)
    {
        const FTransform Pose=BlendAtCenter(From,To,Centre,double(Sample)/Steps);
        const FTransform Shoe=Grip*Pose;
        if(!Arm.LoadPathClear(Shoe,&Wrist,Blocker,&Load,&Pose) ||
            Scene.Blocked(FTransform(FVector(0,0,14))*Shoe,FVector(3.,3.,13.),nullptr,Blocker))return false;
    }
    return true;
}

// Reconnect the actual held seat to its next datum. The solver keeps the
// original grip and tries a direct edge before translation / attitude detours.
// Only advance a small slice per frame: scene queries access live UE objects.
struct FFactorySeatReplan
{
    FFactorySeatClearance Scene;
    FTransform From,To,Grip,Car,HoldPose;
    FVector Centre;
    double Radius,MinimumGap,UnsettledSeconds=0.;
    double ClearBrakeSeconds=0.,LastBrakeSample=-1.;
    int32 MeasuredRestarts=0;
    bool bSampledStart=false;
    int32 GoalIndex=INDEX_NONE;
    int32 Candidate=0,Edge=0,Sample=0,Steps=0;
    TOptional<FTransform> Via;
    double Gaps[2]={0.,0.};
    FString Blocker;
    FFactorySeatReplan(const FFactoryChaosPart& Part,const AFactoryPhysicsBody* Tool,const FTransform& Target,
        const FTransform& End,const FTransform& TCP,const FTransform& Vehicle,double Gap=.8)
        :Scene(*Part.Rigid.Get(),Tool,Target),From(Part.Measured),To(End),Grip(TCP),Car(Vehicle),HoldPose(Part.Rigid->VisualPose()),
         Centre(Part.Rigid->ShapeInVisual.GetLocation()),Radius(Part.Rigid->Body->GetUnscaledBoxExtent().Size()),MinimumGap(Gap){}

    void Resample()
    {
        Candidate=Edge=Sample=Steps=0;
        Via.Reset();
        Gaps[0]=Gaps[1]=0.;
        bSampledStart=false;
        ClearBrakeSeconds=0.;LastBrakeSample=-1.;
    }

    enum class EResult { Pending, Found, Blocked };
    EResult Advance(const AFactoryCabinArm& Arm,const AFactoryPhysicsBody& Load,const AFactoryPhysicsBody& Wrist)
    {
        int32 RemainingProbes=12;
        do
        {
            if(Candidate>=19)return EResult::Blocked;
            if(Sample==0 && Edge==0)
            {
                Via.Reset();
                if(Candidate>0)
                {
                    const int32 Option=Candidate-1, Axis=(Option/2)%3;
                    const double Sign=Option%2==0?1.:-1.;
                    auto Mid=BlendAtCenter(From,To,Centre,.5);
                    const FVector Direction=Car.GetUnitAxis(static_cast<EAxis::Type>(int32(EAxis::X)+Axis));
                    if(Option<12)Mid.AddToTranslation(Direction*(Sign*(Option<6?2.:5.)));
                    else Mid=RotateAtCenter(Mid,Centre,FQuat(Direction,FMath::DegreesToRadians(Sign*4.)));
                    Via=Mid;
                }
            }
            const FTransform A=Edge==0?From:Via.GetValue(), B=Edge==0&&Via.IsSet()?Via.GetValue():To;
            if(Sample==0)
            {
                Gaps[Edge]=0.;
                for(double Gap:{4.,2.,1.2,.8,.4,.2,.1})
                    if(Gap>=MinimumGap && Scene.HasTransitGap(A,B,Centre,Gap,Blocker)){Gaps[Edge]=Gap;break;}
                if(Gaps[Edge]==0.){++Candidate;Edge=0;continue;}
                const double Arc=FVector::Dist(A.TransformPosition(Centre),B.TransformPosition(Centre))+Radius*A.GetRotation().AngularDistance(B.GetRotation());
                Steps=FMath::Max(1,FMath::CeilToInt(Arc/1.5));
            }
            const auto Pose=BlendAtCenter(A,B,Centre,double(Sample)/Steps);
            const auto Shoe=Grip*Pose;
            if(!Arm.LoadPathClear(Shoe,&Wrist,Blocker,&Load,&Pose) ||
                Scene.Blocked(FTransform(FVector(0,0,14))*Shoe,FVector(3.,3.,13.),nullptr,Blocker))
            {++Candidate;Edge=Sample=0;continue;}
            if(++Sample>Steps)
            {
                if(Edge==1 || !Via.IsSet())return EResult::Found;
                ++Edge;Sample=0;
            }
        }while(--RemainingProbes>0);
        return EResult::Pending;
    }
};

struct FFactorySeatDockPlan
{
    // 2.5 mm is reserved beyond every certified gap. At use time the
    // translation and angular displacement of each obstacle must fit it.
    static constexpr double PoseReserveCm=.25;
    FTransform Dock,Rack,ArmBase;
    FString File;
    TArray<uint8> Header;
    FStoredSeatProgram Nominal;
    TSharedPtr<const FFactorySeatClearance> Scene;
    struct FResult {TArray<double> Gaps;TArray<FTransform> Path;double Seconds=0.,SavedTurnDeg=0.;bool bRepaired=false;};
    TFuture<FResult> Pending;
    FResult Result;
    bool Ready()
    {
        if(Pending.IsValid() && Pending.IsReady())Result=Pending.Consume();
        return !Result.Gaps.IsEmpty();
    }
    bool ReadyFor(const TArray<FTransform>& Path)
    {
        if(!Ready() || Result.Path.Num()!=Path.Num())return false;
        for(int32 I=0;I<Path.Num();++I)
            if(!Result.Path[I].Equals(Path[I],1.e-6))return false;
        return true;
    }
    bool Restore(const FString& Requested,const FFactoryChaosPart& Part,const FTransform& Pickup,const FTransform& Car,
        const FTransform& Start,const FTransform& Base,FStoredSeatProgram& Out) const
    {
        if(Requested!=File || Header.IsEmpty())return false;
        bool Settings=true,StartMatch=true;
        FMemoryReader In(Header);
        if(!ReadWriteSeatSetup(In,Part,Pickup,Car,Start,Base,&Settings,&StartMatch) || In.IsError())return false;
        Out=Nominal;
        Out.SettingsMatch=Settings;Out.StartMatch=StartMatch;
        for(auto& S:Out.Samples)
        {
            const auto& From=S.Leg<=1?Rack:Dock;
            const auto& To=S.Leg<=1?Pickup:Car;
            S.Shoe=(((S.Shoe*ArmBase).GetRelativeTransform(From))*To).GetRelativeTransform(Base);
            S.Payload=S.Payload.GetRelativeTransform(From)*To;
        }
        return true;
    }
};

namespace
{
constexpr double SeatClearanceBands[]={24.,12.,8.,4.,2.,1.2,.8};
// Larger required clearances contain every smaller margin. Only return an
// explicitly tested band; keep the full continuous sweep at the chosen margin.
double LargestSeatClearance(double Cap, TFunctionRef<bool(double)> Clear)
{
    int32 First=0, Last=UE_ARRAY_COUNT(SeatClearanceBands)-1;
    while(First<=Last && SeatClearanceBands[First]>Cap) ++First;
    if(First>Last) return 0.;
    if(Clear(SeatClearanceBands[First])) return SeatClearanceBands[First];
    ++First;
    double Result=0.;
    while(First<=Last)
    {
        const int32 Mid=(First+Last)/2;
        if(Clear(SeatClearanceBands[Mid])) { Result=SeatClearanceBands[Mid]; Last=Mid-1; }
        else First=Mid+1;
    }
    return Result;
}
}

void FFactoryModuleStation::PrepareAtDock(FFactoryChaosPart& Part,const FTransform& Dock,AFactoryCabinArm& Robot,
    const TMap<const AFactoryPhysicsBody*,FTransform>& BodyFrames,bool AllowRepair)
{
    const bool FrontLeft=Part.Id==TEXT("module:Seat_Front_L");
    const FString Legacy=SeatRouteFile(FPaths::ProjectContentDir()/TEXT("DigitalTwin/Routes"),Part.Id);
    auto Plan=MakeShared<FFactorySeatDockPlan>();
    auto& Program=Plan->Nominal;
    Plan->File=FrontLeft||Part.FoldingSeat.IsValid()?P2SeatRoute(Part.Id):Legacy;
    if(!LoadSeatProgram(Plan->File,Part,Part.SupplyDatum,Dock,Robot.Home(),Robot.WorkFrame(),Program,FrontLeft,&Plan->Header))
    {
        Program={};Plan->File=Legacy;Plan->Header.Reset();
        if(!LoadSeatProgram(Legacy,Part,Part.SupplyDatum,Dock,Robot.Home(),Robot.WorkFrame(),Program,false,&Plan->Header))
        {
            Program={};Plan->File.Reset();Plan->Header.Reset();
            for(const auto& W:IngressWaypoints(Part.Id))
                Program.Ingress.Add(SeatPose(W,Dock,Part.MountInVehicle*Dock,Part.Rigid->ShapeInVisual.GetLocation(),SeatSide(Part.Id)).GetRelativeTransform(Dock));
        }
    }
    Plan->Dock=Dock;Plan->Rack=Part.SupplyDatum;Plan->ArmBase=Robot.WorkFrame();
    Plan->Scene=MakeShared<FFactorySeatClearance>(*Part.Rigid.Get(),Part.SupplyDatum,Part.MountInVehicle*Dock,BodyFrames);
    const FVector Centre=Part.Rigid->ShapeInVisual.GetLocation();
    const bool Smooth=AllowRepair && Program.Samples.IsEmpty() && Part.Id.StartsWith(TEXT("module:Seat_Front_"));
    Plan->Pending=Async(EAsyncExecution::ThreadPool,[Scene=Plan->Scene,Path=Program.Ingress,Dock,Centre,AllowRepair,Smooth]()
    {
        FFactorySeatDockPlan::FResult Result;
        const double Start=FPlatformTime::Seconds();
        Result.Path=Path;
        FString Issue;
        if(AllowRepair)
            for(int32 I=1;I<Path.Num()-3;++I)
                if(!Scene->HasTransitGap(Path[I-1]*Dock,Path[I]*Dock,Centre,.8,Issue))
                {
                    auto CargoOnly=[](const FTransform&,int32,const AFactoryCabinArm::FElbowSample*,AFactoryCabinArm::FElbowSample&){return true;};
                    TArray<FTransform> Detour;
                    if(RepairSeatPath(Path,Dock,Centre,true,*Scene,true,Detour,Issue,nullptr,CargoOnly) ||
                        RepairSeatPath(Path,Dock,Centre,true,*Scene,false,Detour,Issue,nullptr,CargoOnly))
                    {Result.Path=MoveTemp(Detour);Result.bRepaired=true;}
                    break;
                }
        if(Smooth && !Result.bRepaired)
        {
            for(int32 I=2;I<Result.Path.Num()-4;++I)
            {
                const auto& A=Result.Path[I-1];auto& M=Result.Path[I];const auto& B=Result.Path[I+1];
                const double Turn=A.GetRotation().AngularDistance(M.GetRotation())+M.GetRotation().AngularDistance(B.GetRotation());
                const double Saving=FMath::RadiansToDegrees(Turn-A.GetRotation().AngularDistance(B.GetRotation()));
                if(Saving<3.)continue;
                // Keep the load centre on the commissioned translation path.
                const auto CentreAt=M.TransformPosition(Centre);
                auto Middle=M;Middle.SetRotation(FQuat::Slerp(A.GetRotation(),B.GetRotation(),.5).GetNormalized());
                Middle.SetLocation(CentreAt-Middle.TransformVector(Centre));
                if(Scene->HasTransitGap(A*Dock,Middle*Dock,Centre,1.2+FFactorySeatDockPlan::PoseReserveCm,Issue) &&
                    Scene->HasTransitGap(Middle*Dock,B*Dock,Centre,1.2+FFactorySeatDockPlan::PoseReserveCm,Issue))
                {M=Middle;Result.SavedTurnDeg+=Saving;++I;}
            }
        }
        Result.Gaps.Init(0.,Result.Path.Num());
        for(int32 I=1;I<Result.Path.Num()-1;++I)
        {
            FString Obstacle;
            const FTransform From=Result.Path[I-1]*Dock, To=Result.Path[I]*Dock;
            Result.Gaps[I]=LargestSeatClearance(SeatClearanceBands[0],[&](double Gap)
                {return Scene->HasTransitGap(From,To,Centre,Gap+FFactorySeatDockPlan::PoseReserveCm,Obstacle);});
        }
        Result.Seconds=FPlatformTime::Seconds()-Start;
        return Result;
    });
    Part.DockPlan=MoveTemp(Plan);
    UE_LOG(LogTemp,Display,TEXT("SEAT_DOCK_PREPLAN queued %s dock_cm=%s"),*Part.Id,*Dock.GetLocation().ToCompactString());
}
#include "FactoryGlassPlanning.inl"
#include "FactoryCabinReturn.inl"

bool FFactoryModuleStation::PrimeRepeatSeatStart(AActor* Owner,const AFactoryPhysicsBody& Vehicle,
    const FFactoryChaosPart& Previous,FString& Reason)
{
    auto* Factory=Cast<AFactoryRuntime>(Owner);
    auto* CabinArm=Factory?Factory->CabinArmFor(Previous.Id):nullptr;
    if(!CabinArm || !Previous.Rigid.IsValid())return false;
    FStoredSeatProgram PreviousProgram;
    const FString File=SeatRouteFile(FPaths::ProjectContentDir()/TEXT("DigitalTwin/Routes"),Previous.Id);
    const auto Base=CabinArm->WorkFrame();
    if(!LoadSeatProgram(File,Previous,Previous.Rigid->VisualPose(),Vehicle.VisualPose(),CabinArm->Home(),Base,PreviousProgram) ||
        PreviousProgram.Samples.IsEmpty() || PreviousProgram.Samples.Last().Leg!=4)
    {Reason=TEXT("직전 후석 작업의 검증된 퇴피 자세를 읽지 못함");return false;}
    const FTransform Park=PreviousProgram.Samples.Last().Shoe;
    CabinArm->SetInitialParkForTest(Park*Base);
    UE_LOG(LogTemp,Display,TEXT("SEAT_PREVIOUS_PRODUCT_PARK base_cm=%s rotation=%s"),*Park.GetLocation().ToCompactString(),*Park.Rotator().ToCompactString());
    return true;
}

bool FFactoryModuleStation::ReadRoute(const FFactoryChaosPart& Part,const AFactoryPhysicsBody& Vehicle,FTransform& Surface,const FString& File,TArray<FTransform>& PriorIngress,bool* Unchanged,bool VariableIngress)
{
    if(Unchanged)*Unchanged=false;
    const auto Base=Arm->WorkFrame();
    FStoredSeatProgram Program;
    const bool Prepared=Part.DockPlan && Part.DockPlan->Restore(File,Part,Supply,PlanningVehicle,PlanningStart,Base,Program);
    if(!Prepared && !LoadSeatProgram(File,Part,Supply,PlanningVehicle,PlanningStart,Base,Program,VariableIngress))return false;
    auto& [Grip,Samples,Exit,Ingress,DockOffset,DockPitch,SettingsMatch,StartMatch]=Program;
    PriorIngress=Ingress;
    if(Part.Id==TEXT("module:Seat_Rear_Back_R") && FParse::Param(FCommandLine::Get(),TEXT("FactorySeatSurvey")))
        return false;
    // Changed drive/contact settings require a new load and IK check. The
    // previous geometric corridor is still a useful search starting point.
    if(!SettingsMatch)return false;
    const FTransform Contact=Grip*Part.Rigid->VisualPose();
    const FTransform Stand=FTransform(FVector(0,0,13))*Contact;
    const double Height=SeatTransferHeight(Vehicle,*Part.Rigid.Get(),PlanningStart,Stand);
    double TaughtHeight=-TNumericLimits<double>::Max();
    for(const auto& S:Samples)if(S.Leg==0)TaughtHeight=FMath::Max(TaughtHeight,(S.Shoe*Base).GetLocation().Z);
    StartMatch &= FMath::Abs(Height-TaughtHeight)<=.4;
    const auto Patch=ProbeShoe(*Part.Rigid.Get(),Contact,true);
    FString Obstacle;
    if(Patch.Near<3 || Patch.Quadrants<2)return false;
    const bool Proven=FPaths::GetExtension(File).Equals(TEXT("route"),ESearchCase::IgnoreCase);
    const FFactorySeatClearance Scene(*Part.Rigid.Get(),Tool.Get(),Part.MountInVehicle*PlanningVehicle,Proven);
    if(Prepared && Part.AutomaticPath.Get(false) && Part.DockPlan->Ready() && Part.DockPlan->Result.SavedTurnDeg>0.)
    {
        const auto& Smoother=Part.DockPlan->Result.Path;
        FString Blocker;bool Clear=true;
        const auto Centre=Part.Rigid->ShapeInVisual.GetLocation();
        for(int32 I=1;I<Smoother.Num()-3 && Clear;++I)
            Clear=Scene.HasTransitGap(Smoother[I-1]*PlanningVehicle,Smoother[I]*PlanningVehicle,Centre,.8,Blocker);
        TArray<AFactoryCabinArm::FElbowSample> Hints;Hints.SetNum(Smoother.Num()+1);
        for(const auto& S:Samples)if(Hints.IsValidIndex(S.Leg-100))Hints[S.Leg-100]=S;
        FSeatObstruction Hit;TArray<FTransform> RevisedExit;
        const FFactorySeatClearance Links(*Part.Rigid.Get(),Tool.Get(),Part.MountInVehicle*PlanningVehicle);
        if(Clear && SeatWristClears(*Part.Rigid.Get(),Vehicle,Part.MountInVehicle*PlanningVehicle,Contact,Tool.Get(),*Arm.Get(),
            Blocker,Hit,Links,RevisedExit,Smoother,Hints))
        {
            IngressInVehicle=Smoother;ExitInVehicle=MoveTemp(RevisedExit);Surface=Contact;
            UE_LOG(LogTemp,Display,TEXT("SEAT_ROUTE_ROLL part=%s saved_deg=%.2f"),*Part.Id,Part.DockPlan->Result.SavedTurnDeg);
            return true;
        }
        UE_LOG(LogTemp,Display,TEXT("SEAT_ROUTE_KEEP part=%s blocked_shortcut=%s"),*Part.Id,*Blocker);
    }
    TOptional<FFactorySeatClearance> LiveObstacles;
    if(Part.DockPlan && Part.DockPlan->ReadyFor(Ingress))
    {
        LiveObstacles.Emplace(Scene);
        if(!LiveObstacles->ExcludeCertifiedBodies(*Part.DockPlan->Scene,Part.DockPlan->Dock,PlanningVehicle,FFactorySeatDockPlan::PoseReserveCm))
            LiveObstacles.Reset();
    }
    // A previous product can have different installed neighbors. Check the
    // carried solid through the actual stored ingress before using its IK.
    const FVector Centre=Part.Rigid->ShapeInVisual.GetLocation();
    const auto FinalInVehicle=CushionGoal(Part.MountInVehicle,FTransform::Identity,DockOffset.Get(FVector::ZeroVector),DockPitch);
    if(Part.Id.Contains(TEXT("Seat_Rear_Back_")) &&
        !BackrestPocketClear(Ingress,PlanningVehicle,FinalInVehicle*PlanningVehicle,Centre,Scene,Obstacle))
    {
        UE_LOG(LogTemp,Display,TEXT("SEAT_ROUTE_OBSTRUCTED %s bracket sweep obstacle=%s"),*Part.Id,*Obstacle);
        return false;
    }
    const double Footprint=FMath::Max(DockOffset.Get(FVector::ZeroVector).Size(),FVector::Dist(FinalInVehicle.GetLocation(),Part.MountInVehicle.GetLocation()));
    FTransform Previous=Ingress[0]*PlanningVehicle;
    for(int32 I=0;I<=Ingress.Num();++I)
    {
        const FTransform Next=(I<Ingress.Num()?Ingress[I]:FinalInVehicle)*PlanningVehicle;
        if(TracksRigidSeat(Part.Id) && I>0 && I<Ingress.Num()-3)
        {
            const bool Certified=LiveObstacles.IsSet() && Part.DockPlan->Result.Gaps[I]>=.8;
            if(!(Certified?LiveObstacles.GetValue():Scene).HasTransitGap(Previous,Next,Centre,.8,Obstacle))
            {
                UE_LOG(LogTemp,Display,TEXT("SEAT_ROUTE_OBSTRUCTED %s sweep waypoint=%d obstacle=%s"),*Part.Id,I,*Obstacle);
                return false;
            }
            // Continuous 8 mm clearance already includes every discrete pose.
            Previous=Next;
            continue;
        }
        if(I==Ingress.Num()&&Part.Id==TEXT("module:Seat_Rear_Cushion"))
        {
            if(!ClearCushionFinish(Ingress,PlanningVehicle,Next,Centre,Scene,.1*FMath::Min(Part.Settings.PositionMm,
                FFactorySeatDatumInspection::LimitMm)-Footprint,Obstacle))return false;
            break;
        }
        const double Cm=FVector::Dist(Previous.TransformPosition(Centre),Next.TransformPosition(Centre));
        const double Deg=FMath::RadiansToDegrees(Previous.GetRotation().AngularDistance(Next.GetRotation()));
        const int32 Steps=FMath::Max(1,FMath::CeilToInt(FMath::Max(Cm,Deg)/2.));
        for(int32 J=1;J<=Steps;++J)
            if(Scene.CargoBlocked(BlendAtCenter(Previous,Next,Centre,double(J)/Steps),Obstacle))
            {
                UE_LOG(LogTemp,Display,TEXT("SEAT_ROUTE_OBSTRUCTED %s cargo waypoint=%d obstacle=%s"),*Part.Id,I,*Obstacle);
                return false;
            }
        Previous=Next;
    }
    // Commission the door opening with the 3->4 attitude change
    // performed outboard. Derive the angle from the stored seat programme.
    // Replacing an in-door turn changes the swept load AND every robot link.
    const bool LeftStudy=Part.Id==TEXT("module:Seat_Front_L") &&
        FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest")) &&
        FParse::Param(FCommandLine::Get(),TEXT("FactoryTeachLeftOpening"));
    if(Proven && (Part.Id==TEXT("module:Seat_Front_R") || LeftStudy) && Ingress.Num()>8 &&
        (LeftStudy || FParse::Param(FCommandLine::Get(),TEXT("FactorySeatSurvey"))) &&
        Ingress[3].GetRotation().AngularDistance(Ingress[4].GetRotation())>FMath::DegreesToRadians(3.))
    {
        TArray<AFactoryCabinArm::FElbowSample> Hints;
        Hints.SetNum(Ingress.Num()+1);
        for(const auto& S:Samples)if(Hints.IsValidIndex(S.Leg-100))Hints[S.Leg-100]=S;
        const FFactorySeatClearance SearchScene(*Part.Rigid.Get(),Tool.Get(),Part.MountInVehicle*PlanningVehicle);
        const TArray<double> Fractions=LeftStudy?TArray<double>{1.,.75,.5}:TArray<double>{1.};
        const TArray<double> Shifts=LeftStudy?TArray<double>{.8,1.6,0.}:TArray<double>{0.};
        for(double Roll:Fractions)
        for(double Shift:Shifts)
        for(double ExtraOut:{0.,6.,12.})
        {
            auto Ahead=Ingress;
            for(int32 J:{2,3})
            {
                FVector Anchor=Ingress[J].TransformPosition(Centre);
                if(J==3)Anchor.Y+=SeatSide(Part.Id)*ExtraOut;
                Ahead[J].SetRotation(FQuat::Slerp(Ingress[J].GetRotation(),Ingress[4].GetRotation(),Roll).GetNormalized());
                Ahead[J].SetLocation(Anchor-Ahead[J].TransformVector(Centre));
            }
            bool Clear=true;
            if(LeftStudy)
            {
                constexpr double Blend[]={.5,1.,1.,1.,.6,.25};
                for(int32 J=2;J<=7;++J)Ahead[J].AddToTranslation(FVector(-Shift*Blend[J-2],0.,0.));
            }
            for(int32 J=2;J<=(LeftStudy?8:4) && Clear;++J)
                Clear=SearchScene.HasTransitGap(Ahead[J-1]*PlanningVehicle,Ahead[J]*PlanningVehicle,Centre,LeftStudy?1.05:.8,Obstacle);
            FSeatObstruction FirstHit;
            TArray<FTransform> RevisedExit;
            if(Clear && SeatWristClears(*Part.Rigid.Get(),Vehicle,FinalInVehicle*PlanningVehicle,Contact,Tool.Get(),*Arm.Get(),
                Obstacle,FirstHit,SearchScene,RevisedExit,Ahead,Hints,INDEX_NONE,LeftStudy?&Samples:nullptr))
            {
                IngressInVehicle=MoveTemp(Ahead);ExitInVehicle=MoveTemp(RevisedExit);Surface=Contact;
                UE_LOG(LogTemp,Display,TEXT("SEAT_OUTBOARD_TURN %s out_cm=%.1f advance=%.2f rear_cm=%.2f"),*Part.Id,ExtraOut,Roll,Shift);
                return true;
            }
        }
        UE_LOG(LogTemp,Display,TEXT("SEAT_OUTBOARD_TURN_REJECTED %s obstacle=%s"),*Part.Id,*Obstacle);
        if(LeftStudy)return false;
    }
    if(!StartMatch)
    {
        // The previous job ended at another wrist pose. Grip, mass, rack,
        // dock and settings still match; re-plan the actual approach and
        // connected links for this same measured cargo corridor.
        FSeatObstruction FirstHit;
        TArray<FTransform> RevisedExit;
        TArray<AFactoryCabinArm::FElbowSample> Hints;
        Hints.SetNum(Ingress.Num()+1);
        for(const auto& S:Samples)
            if(Hints.IsValidIndex(S.Leg-100))Hints[S.Leg-100]=S;
        const FFactorySeatClearance SearchScene(*Part.Rigid.Get(),Tool.Get(),Part.MountInVehicle*PlanningVehicle);
        if(!SeatWristClears(*Part.Rigid.Get(),Vehicle,FinalInVehicle*PlanningVehicle,Contact,Tool.Get(),*Arm.Get(),
            Obstacle,FirstHit,SearchScene,RevisedExit,Ingress,Hints))return false;
        ExitInVehicle=MoveTemp(RevisedExit);
        CushionOffsetInVehicle=DockOffset;
        CushionPitchDegrees=DockPitch;
        IngressInVehicle=MoveTemp(Ingress);
        Surface=Contact;
        UE_LOG(LogTemp,Display,TEXT("FACTORY_SEAT_RETARGETED_START %s"),*Part.Id);
        return true;
    }
    if(!Arm->ValidateRoute(Samples,Scene,Obstacle))
    {
        UE_LOG(LogTemp,Display,TEXT("SEAT_ROUTE_OBSTRUCTED %s link obstacle=%s"),*Part.Id,*Obstacle);
        // Keep the proven cargo corridor and contact patch if only the link
        // solution is obstructed. Re-solve the whole continuous joint path.
        TArray<AFactoryCabinArm::FElbowSample> Revised;
        Revised.Reserve(Samples.Num());
        const FFactorySeatClearance SearchScene(*Part.Rigid.Get(),Tool.Get(),Part.MountInVehicle*PlanningVehicle);
        for(const auto& S:Samples)
            if(!Arm->PlanElbow(S.Shoe*Base,Tool.Get(),*Part.Rigid.Get(),S.Payload,Revised,Obstacle,SearchScene,S.Leg,&S))return false;
        Samples=MoveTemp(Revised);
        UE_LOG(LogTemp,Display,TEXT("FACTORY_SEAT_REPLANNED_LINKS %s"),*Part.Id);
    }
    else if(Unchanged)*Unchanged=true;
    Arm->UseElbowRoute(MoveTemp(Samples));
    CushionOffsetInVehicle=DockOffset;
    CushionPitchDegrees=DockPitch;
    ExitInVehicle=MoveTemp(Exit);
    IngressInVehicle=MoveTemp(Ingress);
    Surface=Contact;
    return true;
}

AFactoryPhysicsBody* FFactoryModuleStation::CreateParkedTool(AActor* Owner, AFactoryCabinArm& Arm, const FTransform& DriveBase)
{
    FActorSpawnParameters Spawn;
    Spawn.Owner = Owner;
    Spawn.ObjectFlags |= RF_Transient;
    Spawn.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    auto* Tool = Owner->GetWorld()->SpawnActor<AFactoryPhysicsBody>(Spawn);
    if (!Tool) return nullptr;
    Tool->PartId = TEXT("module_station/tool");
    // The wrist origin is at the shoe center; the symmetric box is only its broad-phase envelope.
    const FVector DomeCentre=Arm.WristCamera->LensInWristCm;
    const double DomeRadius=50.*Arm.WristCamera->GetRelativeScale3D().GetAbsMax();
    const FVector ToolExtent=FVector(6,6,27).ComponentMax(DomeCentre.GetAbs()+FVector(DomeRadius));
    Tool->ConfigureBox(DriveBase, ToolExtent, 12., false);
    auto* Shape = Cast<UFactoryCollisionShape>(Tool->Body.Get());
    auto* MeshAsset = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    if (!Shape || !MeshAsset) { Tool->Destroy(); return nullptr; }
    auto AddCylinder = [&](const FName Name, double Diameter, double Length, double CenterZ)
    {
        auto* Mesh = NewObject<UStaticMeshComponent>(Tool,Name,RF_Transient);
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
    // A recessed camera occupies material already represented by the spindle.
    // Adding an overlapping volume would count its mass and inertia twice.
    const bool InSpindle=DomeCentre.Size2D()+DomeRadius<=3. && DomeCentre.Z-DomeRadius>=1. && DomeCentre.Z+DomeRadius<=27.;
    UStaticMeshComponent* CameraDome=nullptr;
    if(!InSpindle)
    {
        CameraDome=NewObject<UStaticMeshComponent>(Tool,TEXT("CameraHousing"),RF_Transient);
        Tool->AddInstanceComponent(CameraDome);CameraDome->SetupAttachment(Tool->Body);
        CameraDome->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        CameraDome->SetStaticMesh(Arm.WristCamera->GetStaticMesh());
        CameraDome->SetRelativeLocation(DomeCentre);
        CameraDome->SetRelativeScale3D(Arm.WristCamera->GetRelativeScale3D());
        CameraDome->RegisterComponent();
    }
    if (!Shape->UseComponentHulls(Tool->Body, FBox(-ToolExtent,ToolExtent))) { Tool->Destroy(); return nullptr; }
    if(CameraDome)CameraDome->SetVisibility(false);
    Tool->Body->SetMassOverrideInKg(NAME_None, 12., true);
    return Tool;
}

bool FFactoryModuleStation::Initialize(AActor* Owner, AFactoryPhysicsBody& Vehicle, FFactoryChaosPart& Part)
{
    bSetupCompleted=false;
    if (!IsValid(Owner) || !Handles(Part.Id) || !Part.Rigid.IsValid() || !IsValid(Part.Supply)
        || Part.bMounted || !Part.Rigid->Body->IsSimulatingPhysics()) return false;
    auto* Factory=Cast<AFactoryRuntime>(Owner);
    if(!Factory)return false;
    Arm=Factory->CabinArmFor(Part.Id);
    if(!Arm.IsValid()){Error=TEXT("담당 로봇 설비 누락");return false;}
    PartId = Part.Id;
    TransitGapsCm.Reset();
    CushionOffsetInVehicle.Reset();
    CushionPitchDegrees=0.;
    const bool FrontSeat=PartId.Contains(TEXT("Seat_Front_")) && !PartId.EndsWith(TEXT("_Row"));
    Supply = Part.SupplyDatum;
    FTransform Surface;
    const FTransform Car=Vehicle.VisualPose();
    const FTransform Mounted=Part.MountInVehicle*Car;
    PlanningVehicle=Car;
    PlanningStart=Tool.IsValid()?Tool->Body->GetComponentTransform():Arm->Home();
    const bool bStudy=FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest"));
    if(!Part.AutomaticPath.IsSet())
    {
        const bool CommissionSeat=!IsGlass(PartId) && bStudy && (CommissionFrontSeat() ||
            FParse::Param(FCommandLine::Get(),TEXT("FactorySeatSurvey")));
        Part.AutomaticPath=Factory->IsAutoPathPlanningEnabled() || CommissionSeat;
        UE_LOG(LogTemp,Display,TEXT("CABIN_PATH_MODE part=%s mode=%s"),*PartId,
            Part.AutomaticPath.GetValue()?TEXT("automatic"):TEXT("preset"));
    }
    const bool Automatic=Part.AutomaticPath.GetValue();
    FSeatSearch Search;
    auto FindContact=[&](const FVector& Direction,bool LowerFrame=false){
        Error.Reset();
        const double Started=FPlatformTime::Seconds();
        const bool Found=ProbeContact(*Part.Rigid.Get(),Car.TransformVectorNoScale(Direction),IsGlass(PartId),Surface,
            Vehicle,Mounted,Tool.Get(),*Arm.Get(),RejectedSeatPads,Error,bStudy,ExitInVehicle,IngressInVehicle,Search,Part.Settings,LowerFrame);
        Part.ContactPlanWallSeconds+=FPlatformTime::Seconds()-Started;
        return Found;
    };
    if(PlanSeatLinks(PartId))
    {
        const double Side=SeatSide(PartId);
        const FVector Opening=Mounted.TransformPosition(Part.Rigid->ShapeInVisual.GetLocation())+
            Car.TransformVectorNoScale(FVector(FrontSeat?-74.:20.,Side*54.,12.));
        // Search other reachable faces before requesting a tooling change. The
        // chosen face must pass the very same contact, ingress and exit gates.
        const FVector Directions[]={FrontSeat?FVector(0,Side,0):ApproachInVehicle(PartId),FrontSeat?ApproachInVehicle(PartId):FVector(0,Side,0),
            FrontSeat?FVector(1,0,0):FVector(-1,0,0),FVector(0,-Side,0)};
        FString FirstFailure;
        Arm->GuideForearmThrough(Opening,Side,FrontSeat);
        const double ReadStart=FPlatformTime::Seconds();
        Part.bUsedSeatRoute=false;
        const FString Legacy=SeatRouteFile(FPaths::ProjectContentDir()/TEXT("DigitalTwin/Routes"),Part.Id);
        const bool PlannedFront=Factory->bAssembleRearSeatAsRow && PartId==TEXT("module:Seat_Front_L");
        bool Found=Part.Verified.IsValid() && !Part.Verified->SeatFile.IsEmpty() && RejectedSeatPads.IsEmpty() &&
            ReadRoute(Part,Vehicle,Surface,Part.Verified->SeatFile,Search.PriorIngress,&Part.bUsedSeatRoute,PlannedFront);
        bReusedPickup=Found && Part.bUsedSeatRoute;
        if(Found)++Part.ReplayedLegs;
        const bool FreshSearch=CommissionFrontSeat() && PlannedFront;
        if(!Found && !FreshSearch && RejectedSeatPads.IsEmpty())
        {
            // Reuse the commissioned grip only after checking this measured rack, payload,
            // installed neighbours and wrist. A newly assigned arm receives a new pickup.
            if(PlannedFront || Part.FoldingSeat.IsValid())
                Found=ReadRoute(Part,Vehicle,Surface,P2SeatRoute(Part.Id),Search.PriorIngress,&Part.bUsedSeatRoute,PlannedFront);
            if(Part.FoldingSeat.IsValid())
            {
                if(Found){UE_LOG(LogTemp,Display,TEXT("SEAT_BENCH_PROGRAM installed_front_seats part=%s"),*Part.Id);}
                else Found=ReadRoute(Part,Vehicle,Surface,P2SeatRoute(Part.Id,false),Search.PriorIngress,&Part.bUsedSeatRoute);
            }
            if(!Found)Found=ReadRoute(Part,Vehicle,Surface,Legacy,Search.PriorIngress,&Part.bUsedSeatRoute);
        }
        if(!Found && PlannedFront && FParse::Param(FCommandLine::Get(),TEXT("FactoryModuleStationTest")) &&
            FParse::Param(FCommandLine::Get(),TEXT("FactoryTeachLeftOpening")))
        {Error=TEXT("외측 회전 시운전 · 차체와 로봇 링크의 연속 경로를 확인할 수 없습니다.");return false;}
        if(!Found && Automatic)
        {
            FStoredSeatProgram Seed;
            const bool HasSeed=LoadSeatProgram(Legacy,Part,Supply,PlanningVehicle,PlanningStart,Arm->WorkFrame(),Seed);
            if(Part.DockPlan && Part.DockPlan->Ready() && !FreshSearch)
                Search.PreparedIngress=Part.DockPlan->Result.Path;
            if(PlannedFront && HasSeed && Search.PreparedIngress.IsEmpty())
            {
                Found=PlanFrontIngress(Part,Vehicle,*Arm.Get(),Tool.Get(),Seed,RejectedSeatPads,Surface,IngressInVehicle,ExitInVehicle,Error);
                Part.SeatSearchSeconds+=FPlatformTime::Seconds()-ReadStart;
            }
            if(!Found && HasSeed)Search.PriorIngress=MoveTemp(Seed.Ingress);
        }
        if(!Automatic && !Found)
        {
            Error=PartId+TEXT(" · 저장 경로가 현재 랙·부품·로봇 조건을 통과하지 못함 · 자동 경로 탐색을 켜고 작업을 다시 시작하세요.");
            return false;
        }
        if(Part.bUsedSeatRoute)UE_LOG(LogTemp,Display,TEXT("FACTORY_SEAT_ROUTE_REUSED %s"),*Part.Id);
        const bool StudyCandidate=bStudy && FParse::Param(FCommandLine::Get(),TEXT("FactorySeatSurvey"));
        FString TrialName=TEXT("frame-grip-v2_")+FPaths::MakeValidFileName(Part.Id.RightChop(7));
        if(IsRearPiece(Part.Id))
        {
            const auto& Guide=IngressWaypoints(Part.Id);
            const uint32 GuideCRC=FCrc::MemCrc32(Guide.GetData(),Guide.Num()*static_cast<int32>(sizeof(FSeatWaypoint)));
            TrialName+=FString::Printf(TEXT("_%08x"),GuideCRC);
        }
        double ComparisonSpeed=1.;
        if(FParse::Value(FCommandLine::Get(),TEXT("FactoryModuleTravelRatio="),ComparisonSpeed))
            TrialName+=FString::Printf(TEXT("_travel_%d"),FMath::RoundToInt(ComparisonSpeed*1000.));
        const FString Trial=FPaths::ProjectSavedDir()/TEXT("FactorySeatTrials")/(TrialName+TEXT(".trial"));
        if(!Found && Automatic && StudyCandidate && RejectedSeatPads.IsEmpty() && ReadRoute(Part,Vehicle,Surface,Trial,Search.PriorIngress))
        {
            Found=true;
            UE_LOG(LogTemp,Display,TEXT("SEAT_COMMISSIONING_REPLAY %s"),*Part.Id);
        }
        const bool SaveTrial=bStudy && !Found;
        Part.ContactPlanWallSeconds+=FPlatformTime::Seconds()-ReadStart;
        // Commissioning examines every distinct observed face in score order.
        // A rapid survey limits each direction to spatially different patches.
        if(!Found)
        {
            Search.Survey=StudyCandidate || !bStudy;
            auto TryGrips=[&]()
            {
                for(int32 D=0;D<UE_ARRAY_COUNT(Directions) && !Found;++D)
                {
                    Arm->GuideForearmThrough(Opening,Side,FrontSeat);
                    if(FrontSeat && D<2)
                    {
                        Found=FindContact(Directions[D],true);
                        UE_LOG(LogTemp,Display,TEXT("SEAT_LOWER_FRAME_CHECK %s planned=%d result=%s"),*PartId,Found,*Error);
                        if(Found)break;
                    }
                    if(FindContact(Directions[D])){Found=true;break;}
                    if(FirstFailure.IsEmpty())FirstFailure=Error;
                }
            };
            TryGrips();
            if(!Found && !Search.PreparedIngress.IsEmpty())
            {
                Search.PreparedIngress.Reset();Search.Scene.Reset();Search.Corridors.Reset();Search.Tested.Reset();
                TryGrips();
            }
        }
        if(!Found)
        {
            const TCHAR* Scope=TEXT("4개 접근 방향 · 갠트리 역기구학");
            Error=FString::Printf(TEXT("%s · %s 검사 · 첫 간섭 [%s] · 마지막 간섭 [%s]"),
                *PartId,Scope,*FirstFailure,*Error);
            return false;
        }
        bTimedSeatRoute=Factory->bAssembleRearSeatAsRow && TracksRigidSeat(PartId);
        if(bTimedSeatRoute)UE_LOG(LogTemp,Display,TEXT("FACTORY_SEAT_TIMED_ROUTE %s loaded and empty paths validated"),*PartId);
        if(Search.CushionOffset.IsSet()){CushionOffsetInVehicle=Search.CushionOffset;CushionPitchDegrees=Search.Pitch;}
        if(SaveTrial)
        {
            GripInPart=Surface.GetRelativeTransform(Part.Rigid->VisualPose());
            WriteRoute(Part,Trial);
        }
        if(TracksRigidSeat(PartId) || IsRearPiece(PartId))
        {
            const double Started=FPlatformTime::Seconds();
            FFactorySeatClearance Scene(*Part.Rigid.Get(),Tool.Get(),Mounted);
            TOptional<FFactorySeatClearance> Remaining;
            const auto Plan=Part.DockPlan;
            if(Plan && Plan->ReadyFor(IngressInVehicle))
            {
                Remaining.Emplace(Scene);
                Part.DockMatchedBodies=Remaining->ExcludeCertifiedBodies(*Plan->Scene,Plan->Dock,Car,FFactorySeatDockPlan::PoseReserveCm);
                Part.DockWorkerSeconds=Plan->Result.Seconds;
            }
            const FVector Centre=Part.Rigid->ShapeInVisual.GetLocation();
            TransitGapsCm.Init(0.,IngressInVehicle.Num());
            BackDockGapCm=0.;
            if(PartId.Contains(TEXT("Seat_Rear_Back_")) && !IngressInVehicle.IsEmpty())
            {
                FString DockObstacle;
                for(double Gap:{.03,.019,.012,.006})
                    if(Scene.HasTransitGap(IngressInVehicle.Last()*Car,Mounted,Centre,Gap,DockObstacle))
                    {BackDockGapCm=Gap;break;}
            }
            SeatSectionGapsCm.SetNum(IngressInVehicle.Num());
            const bool Bolster=PartId.Contains(TEXT("Seat_Rear_Bolster_"));
            const bool RigidSeat=TracksRigidSeat(PartId);
            const int32 First=RigidSeat?1:PartId.Contains(TEXT("Rear_Bolster"))?2:
                PartId.EndsWith(TEXT("Rear_Cushion"))?FMath::Max(1,IngressInVehicle.Num()-6):BackrestControlLead(IngressInVehicle);
            const int32 End=RigidSeat?IngressInVehicle.Num()-(bTimedSeatRoute?1:3):IngressInVehicle.Num();
            for(int32 I=First;I<End;++I)
            {
                const FTransform From=IngressInVehicle[I-1]*Car,To=IngressInVehicle[I]*Car;
                if(RigidSeat)
                {
                    FString Obstacle;
                    // The planner has already certified 8 mm continuously.
                    // A wider corridor supports a larger loaded tracking error.
                    TransitGapsCm[I]=I<IngressInVehicle.Num()-3?.8:0.;
                    const double Prepared=Remaining.IsSet() && Part.DockMatchedBodies>0 ? Plan->Result.Gaps[I] : 0.;
                    if(Prepared>0.)++Part.DockPlannedSpans;
                    const double Cap=FMath::Min(bTimedSeatRoute?SeatClearanceBands[0]:2.,Prepared>0.?Prepared:SeatClearanceBands[0]);
                    const auto& Obstacles=Prepared>0.?Remaining.GetValue():Scene;
                    const double Verified=LargestSeatClearance(Cap,[&](double Gap){return Obstacles.HasTransitGap(From,To,Centre,Gap,Obstacle);});
                    if(Verified>0.) TransitGapsCm[I]=Verified;
                }
                else TransitGapsCm[I]=Scene.TransitGapCm(From,To,Centre);
                if(I>First && (PartId.Contains(TEXT("Seat_Rear_Back_")) || (Bolster && TransitGapsCm[I]>0.)))
                {
                    // The narrowest point near the bracket does not bound
                    // tracking throughout the preceding open-door passage.
                    constexpr int32 Sections=16;
                    FTransform A=From;
                    for(int32 J=1;J<=Sections;++J)
                    {
                        const auto B=BlendAtCenter(From,To,Centre,double(J)/Sections);
                        FString Obstacle;
                        const double Gap=Bolster && Scene.HasTransitGap(A,B,Centre,1.2,Obstacle)
                            ?1.2:Scene.TransitGapCm(A,B,Centre);
                        SeatSectionGapsCm[I].Add(Gap);
                        A=B;
                    }
                }
                UE_LOG(LogTemp,Display,TEXT("SEAT_TRANSIT_GAP %s index=%d whole_sweep_mm=%.2f"),*PartId,I,10.*TransitGapsCm[I]);
            }
            Part.ContactPlanWallSeconds+=FPlatformTime::Seconds()-Started;
            if(Plan)UE_LOG(LogTemp,Display,TEXT("SEAT_DOCK_PREPLAN used %s spans=%d matched=%d worker_s=%.4f live_band_s=%.4f"),
                *PartId,Part.DockPlannedSpans,Part.DockMatchedBodies,Part.DockWorkerSeconds,FPlatformTime::Seconds()-Started);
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
    const double TravelZ = PlanSeatLinks(PartId)?SeatTransferHeight(Vehicle,*Part.Rigid.Get(),PlanningStart,PickupStandoff):
        FMath::Max(Vehicle.Body->Bounds.GetBox().Max.Z,Part.Rigid->Body->Bounds.GetBox().Max.Z)+40.;
    AboveSupply = Translated(PickupStandoff,FVector::UpVector *
        FMath::Max(0.,TravelZ-PickupStandoff.GetLocation().Z));
    const auto Out=Car.TransformVectorNoScale(ApproachInVehicle(PartId));
    const auto Exit=ExitInVehicle.IsEmpty()?Translated(ToolInPart*Mounted,Out*(IsGlass(PartId)?35.:145.)):ExitInVehicle.Last()*Car;
    if(!PlanCabinHome(*Arm.Get(),Tool.Get(),*Part.Rigid.Get(),Mounted,Exit,TravelZ,HomeWaypoints,Error,Part.Verified.Get(),bReusedHome))
    {Error=PartId+TEXT(" · 장착 후 원위치 경로 간섭 · ")+Error;return false;}
    if(bReusedHome)++Part.ReplayedLegs;
    Part.Candidate.HomeInBase.Reset();
    for(const auto& Pose:HomeWaypoints)Part.Candidate.HomeInBase.Add(Pose.GetRelativeTransform(Arm->WorkFrame()));
    HomeIndex=0;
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
        bSetupCompleted=true;return true;
    }
    // Initial condition for a freshly initialized shop: parked at the first rack.
    DriveBase=Arm->Home();
    ParkPose=PlanSeatLinks(PartId)?Translated(DriveBase,FVector::UpVector*FMath::Max(0.,TravelZ-DriveBase.GetLocation().Z)):DriveBase;
    AboveSupply.SetLocation(FVector(AboveSupply.GetLocation().X,AboveSupply.GetLocation().Y,
        FMath::Max(DriveBase.GetLocation().Z,AboveSupply.GetLocation().Z)));
    PreviousToolPosition=DriveBase.GetLocation();
    RackDistanceCm=FVector::Dist(PreviousToolPosition,PickupStandoff.GetLocation());
    Reference = DriveBase;

    Tool = CreateParkedTool(Owner, *Arm.Get(), DriveBase);
    if (!Tool.IsValid()) return false;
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
    bSetupCompleted=true;return true;
}

void FFactoryModuleStation::Next(EPhase NewPhase)
{
    Phase = NewPhase;
    MeasuredSeatQuarter=0;LastSeatQuarterSeconds=0.;
    bEmptyStrokeStarted=false;
    EmptyStrokeFraction=0.;
    RouteFeedCmS=0.;
    Elapsed = Stable = MountDeviationSeconds = 0;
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
    if(Phase!=EPhase::Fault)FaultPhase=Phase;
    Error = Status.IsEmpty()?Reason:Status+TEXT(" · ")+Reason;
    Phase = EPhase::Fault;
    Hold();
    return EFactoryModuleStep::Failed;
}

void FFactoryModuleStation::Drive(const FTransform& Goal, double Speed, double Dt,double Rate,
    const FTransform* PreviousGuide,const FTransform* NextGuide)
{
    CommandSpeedLimitCmS=Speed;
    if (!Axes.IsValid() || !Tool.IsValid()) return;
    const FTransform Actual = Tool->Body->GetComponentTransform();
    // Limit command lead so a blocked tool cannot charge the spring over the
    // entire path. The solver transmits motor force/contact to its payload.
    const FVector Step = (Goal.GetLocation()-Reference.GetLocation()).GetClampedToMaxSize(Speed*Rate*Dt);
    const bool Timed=PreviousGuide && NextGuide && Dt>0.;
    const FVector Requested=Reference.GetLocation()+Step-Actual.GetLocation();
    FVector Limited=Requested.GetClampedToMaxSize(bSeatServo?.45:2.);
    // A measured, nearly straight interior span can carry part of its
    // forward velocity across the next command. Stop before a shared
    // crossing and retain the original lead for corners and final docking.
    const bool OpenSpan=Timed && bSeatServo && bTimedSeatRoute && Phase==EPhase::Traverse &&
        SeatWaypoint>0 && SeatWaypoint+3<IngressInVehicle.Num() && SeatWaypoint+1!=FrontStopBefore &&
        !SeatReplan && !DetourInVehicle.IsSet() && GuideFraction<.93 &&
        TransitGapsCm.IsValidIndex(SeatWaypoint) && TransitGapsCm[SeatWaypoint]>=1.5 &&
        PreviousGuide->GetRotation().AngularDistance(NextGuide->GetRotation())<FMath::DegreesToRadians(.08);
    if(Timed && bSeatServo && (Phase==EPhase::Entry || OpenSpan) && Requested.SizeSquared()>.45*.45)
    {
        // The held wrist has a 4.5 mm spring limit. Account for motion that
        // is already happening during this sample on an open transfer.
        // A stationary/blocked wrist, lateral error, detour or reversal
        // earns no extra travel. The actual motor force cap remains active.
        const FVector Nominal=NextGuide->GetLocation()-PreviousGuide->GetLocation();
        const FVector Axis=Nominal.GetSafeNormal();
        const FVector Vel=Tool->Body->GetPhysicsLinearVelocity();
        const double Along=Vel.Dot(Axis);
        const double Demand=Requested.Dot(Axis);
        const FVector SideError=Requested-Axis*Demand;
        if(Along>0. && Along<60. && Demand>0. && SideError.SizeSquared()<.15*.15 &&
            (Vel-Axis*Along).SizeSquared()<16. && !DepthVia.IsSet() && DepthHoldStarted<0.)
        {
            const double Coasting=OpenSpan?FMath::Min3(.15,.25*Along*Dt,.25*Nominal.Size()):
                FMath::Min3(.70,.55*Along*Dt,.55*Nominal.Size());
            const double Spring=FMath::Sqrt(FMath::Max(0.,.45*.45-SideError.SizeSquared()));
            Limited=SideError+Axis*FMath::Min(Demand,Spring+Coasting);
        }
    }
    Reference.SetLocation(Actual.GetLocation()+Limited);
    const double Angle = Reference.GetRotation().AngularDistance(Goal.GetRotation());
    const double TurnSpeed=Timed?(bSeatServo?65.:110.):(bSeatServo?8.:28.);
    const double Alpha = Angle > UE_SMALL_NUMBER ? FMath::Min(1.,FMath::DegreesToRadians(TurnSpeed)*Rate*Dt/Angle) : 1.;
    Reference.SetRotation(FQuat::Slerp(Reference.GetRotation(),Goal.GetRotation(),Alpha).GetNormalized());
    const double Lead=Actual.GetRotation().AngularDistance(Reference.GetRotation());
    if (bSeatServo && Lead>FMath::DegreesToRadians(.8))
        Reference.SetRotation(FQuat::Slerp(Actual.GetRotation(),Reference.GetRotation(),FMath::DegreesToRadians(.8)/Lead).GetNormalized());
    const FTransform Local = Reference.GetRelativeTransform(DriveBase);
    Axes->SetLinearPositionTarget(Local.GetLocation());
    Axes->ConstraintInstance.SetAngularOrientationTarget(Local.GetRotation());
    if(bTimedSeatRoute || IsGlass(PartId))
    {
        // Feed only the nominal path twist into the finite Chaos drives. The
        // sensed tracking correction remains in the bounded position servo.
        const FVector Linear=Timed?(NextGuide->GetLocation()-PreviousGuide->GetLocation())/Dt:FVector::ZeroVector;
        const FVector Turn=Timed?SmallRotationVector(NextGuide->GetRotation()*PreviousGuide->GetRotation().Inverse())/Dt:FVector::ZeroVector;
        Axes->SetLinearVelocityTarget(DriveBase.InverseTransformVectorNoScale(Linear));
        Axes->SetAngularVelocityTarget(DriveBase.InverseTransformVectorNoScale(Turn)/(2.*PI));
    }
    Tool->Body->WakeAllRigidBodies();
}

bool FFactorySeatDwell::Sample(const AFactoryPhysicsBody& Load,const AFactoryPhysicsBody& Wrist,
    double Clock,double Dt,double BudgetCm)
{
    const auto* Settings=UPhysicsSettings::Get();
    const double Step=FMath::Min(Dt,double(Settings->MaxSubstepDeltaTime));
    const double Interval=Clock-LastClock;
    bool Quiet=LastClock>=0. && Interval>0. && Interval<=1.5*Dt && Dt>0. && Settings->bSubstepping &&
        Dt<=Settings->MaxSubsteps*Settings->MaxSubstepDeltaTime+.0001;
    LastClock=Clock;UnobservedCm=ObservedEdgeCmS=0.;
    const AFactoryPhysicsBody* Bodies[]={&Load,&Wrist};
    for(int32 I=0;I<2;++I)
    {
        const auto& Rigid=*Bodies[I]->Body;
        const FVector Centre=Rigid.GetCenterOfMass();
        const FQuat Rotation=Rigid.GetComponentQuat();
        const double Radius=Rigid.GetScaledBoxExtent().Size()+FVector::Dist(Centre,Rigid.GetComponentLocation());
        const double Speed=Rigid.GetPhysicsLinearVelocity().Size();
        const double Spin=Rigid.GetPhysicsAngularVelocityInRadians().Size();
        const double Edge=Speed+Radius*Spin;
        const double Seen=FVector::Dist(PreviousCentres[I],Centre)+Radius*PreviousRotations[I].AngularDistance(Rotation);
        PreviousCentres[I]=Centre;PreviousRotations[I]=Rotation;
        ObservedEdgeCmS=FMath::Max(ObservedEdgeCmS,Seen/FMath::Max(.0001,Interval));
        // A nearly static constrained body may retain a nonzero solver velocity
        // at the last substep. Bound that motion separately from sampled travel.
        const double SubstepTravel=Edge*Step+.5*FMath::Abs(Bodies[I]->GetWorld()->GetGravityZ())*Step*Step;
        UnobservedCm=FMath::Max(UnobservedCm,SubstepTravel);
        Quiet &= FMath::IsFinite(Edge) && FMath::IsFinite(Seen) && Speed<=1. && Spin<=.035 && Edge<=3.;
    }
    Quiet &= ObservedEdgeCmS<=.30 && UnobservedCm<=BudgetCm;
    Duration=Quiet?Duration+Interval:0.;
    return Duration>=.40;
}

void FFactoryModuleStation::SetLoadVelocityServo(bool Enable)
{
    if(bLoadVelocityServo==Enable)return;
    bLoadVelocityServo=Enable;
    Axes->SetLinearVelocityTarget(FVector::ZeroVector);
    Axes->SetAngularVelocityTarget(FVector::ZeroVector);
    const bool HoldPose=!Enable || (bTimedSeatRoute && TracksRigidSeat(PartId));
    Axes->SetLinearPositionDrive(HoldPose,HoldPose,HoldPose);
    Axes->SetLinearVelocityDrive(true,true,true);
    Axes->SetOrientationDriveSLERP(HoldPose);
    Axes->SetAngularVelocityDriveSLERP(true);
    Reference=Tool->Body->GetComponentTransform();
    LoadPositionIntegral=LoadAngleIntegral=FVector::ZeroVector;
    DockPositionIntegralCm=DockRotationIntegralRad=FVector::ZeroVector;
}

void FFactoryModuleStation::DriveLoadVelocity(const FFactoryChaosPart& Part,const FTransform& Desired,double Dt,
    const FTransform* PreviousGoal,double FineCorrection)
{
    const auto& Load=*Part.Rigid.Get();
    const FTransform Actual=Load.VisualPose();
    const FVector Centre=Load.Body->GetCenterOfMass();
    const FVector CentreError=Desired.TransformPosition(Actual.InverseTransformPosition(Centre))-Centre;
    const FVector Angle=SmallRotationVector(Desired.GetRotation()*Actual.GetRotation().Inverse());
    LoadPositionIntegral=(LoadPositionIntegral+CentreError*Dt).GetClampedToMaxSize(.5);
    LoadAngleIntegral=(LoadAngleIntegral+Angle*Dt).GetClampedToMaxSize(.015);
    // Integrate on the sensed load. Command the twist at the wrist so a
    // pure seat roll about its centre moves the off-axis shoe correctly.
    // Chaos supplies velocity feedback on the actuated wrist at each substep
    // through the same finite force and torque caps as its position servo.
    FVector AngularFeed=FVector::ZeroVector,LinearFeed=FVector::ZeroVector;
    if(PreviousGoal)
    {
        const FVector LocalCentre=Actual.InverseTransformPosition(Centre);
        LinearFeed=(Desired.TransformPosition(LocalCentre)-PreviousGoal->TransformPosition(LocalCentre))/Dt;
        AngularFeed=SmallRotationVector(Desired.GetRotation()*PreviousGoal->GetRotation().Inverse())/Dt;
    }
    // At a settled sub-millimetre guide a five-per-second command only asks
    // for about 1 Nm at 0.013 degrees. Ramp feedback on the measured load
    // while keeping the configured joint force, torque and speed limits.
    if(SeatReplan && !PreviousGoal)
    {
        // The gripped load can oscillate while the wrist encoder holds still.
        // Dampen its measured twist through the wrist's finite motor drives.
        LinearFeed-=.25*Load.Body->GetPhysicsLinearVelocityAtPoint(Centre);
        AngularFeed-=.25*Load.Body->GetPhysicsAngularVelocityInRadians();
    }
    const double P=FMath::Lerp(5.,20.,FineCorrection);
    const double I=FMath::Lerp(1.5,6.,FineCorrection);
    // Let the damped wrist follow an already rate-limited feed. With
    // a stationary guide the ordinary correction limits always apply.
    const bool CruiseFeed=PreviousGoal && bTimedSeatRoute && Phase==EPhase::Traverse &&
        Part.Settings.FastParts.Contains(Part.Id) && !Part.bInterrupted && !SeatReplan &&
        !DepthVia.IsSet() && !DetourInVehicle.IsSet() && SeatWaypoint+1!=FrontStopBefore &&
        TransitGapsCm.IsValidIndex(SeatWaypoint) && TransitGapsCm[SeatWaypoint]>=.8;
    const double AngularLimit=FMath::DegreesToRadians(CruiseFeed?
        FMath::Clamp(FMath::RadiansToDegrees(AngularFeed.Size()),4.,7.):4.);
    const FVector Omega=(AngularFeed+P*Angle+I*LoadAngleIntegral).GetClampedToMaxSize(AngularLimit);
    const FVector Wrist=Tool->Body->GetComponentLocation();
    const double LinearLimit=CruiseFeed?FMath::Clamp((LinearFeed+AngularFeed.Cross(Wrist-Centre)).Size(),8.,15.):8.;
    const FVector Velocity=(LinearFeed+P*CentreError+I*LoadPositionIntegral+Omega.Cross(Wrist-Centre)).GetClampedToMaxSize(LinearLimit);
    if(bTimedSeatRoute && TracksRigidSeat(PartId))
    {
        // Preserve a restoring torque between control samples, including when
        // the guide is stationary. Derive the wrist target from the real grasp.
        const FTransform MeasuredWrist=Tool->Body->GetComponentTransform();
        FTransform SpringTarget=RotateAtCenter(Desired,Actual.InverseTransformPosition(Centre),
            SmallRotationQuat((.7*LoadAngleIntegral).GetClampedToMaxSize(FMath::DegreesToRadians(.65))));
        SpringTarget.AddToTranslation((.7*LoadPositionIntegral).GetClampedToMaxSize(.22));
        const FTransform Goal=MeasuredWrist.GetRelativeTransform(Actual)*SpringTarget;
        const double Turn=MeasuredWrist.GetRotation().AngularDistance(Goal.GetRotation());
        const double Blend=Turn>UE_SMALL_NUMBER?FMath::Min(1.,FMath::DegreesToRadians(.8)/Turn):1.;
        const FTransform Bounded(FQuat::Slerp(MeasuredWrist.GetRotation(),Goal.GetRotation(),Blend).GetNormalized(),
            Wrist+(Goal.GetLocation()-Wrist).GetClampedToMaxSize(.45));
        const FTransform Local=Bounded.GetRelativeTransform(DriveBase);
        Axes->SetLinearPositionTarget(Local.GetLocation());
        Axes->ConstraintInstance.SetAngularOrientationTarget(Local.GetRotation());
    }
    Axes->SetLinearVelocityTarget(DriveBase.InverseTransformVectorNoScale(Velocity));
    Axes->SetAngularVelocityTarget(DriveBase.InverseTransformVectorNoScale(Omega)/(2.*PI));
    Tool->Body->WakeAllRigidBodies();
    Reference=Tool->Body->GetComponentTransform();
}


void FFactoryModuleStation::Hold()
{
    if (bHoldingStop || !Tool.IsValid() || !Axes.IsValid()) return;
    SetLoadVelocityServo(false);
    bHoldingStop = true;
    // Restore finite standstill drive to carry gravity after the run stops
    // feeding compensation forces. Capture the measured pose before holding.
    Axes->SetLinearDriveParams(300000.,6000.,200000.);
    Axes->SetAngularDriveParams(65000.*10000.,3000.*10000.,1000.*10000.);
    bSeatServo=false;
    Reference = Tool->Body->GetComponentTransform();
    Drive(Reference,0.,0.);
}

void FFactoryModuleStation::HoldWithPayload(const FFactoryChaosPart& Part)
{
    if(!Tool.IsValid() || !Axes.IsValid())return;
    Hold();
    bHoldingWorker=true;
    RouteFeedCmS=0.;
    if(Part.Id==PartId && !Part.Supply && Part.Rigid.IsValid() && !UFactoryPhysicsConstraint::Broken(Part.Grip))
    {
        const double Gravity=FMath::Abs(Tool->GetWorld()->GetGravityZ());
        Tool->Body->AddForce(FVector::UpVector*Tool->MassKg*Gravity);
        Tool->Body->AddForceAtLocation(FVector::UpVector*Part.Rigid->MassKg*Gravity,Part.Rigid->Body->GetCenterOfMass());
    }
}

uint32 FFactoryModuleStation::ToolInstanceId() const
{
    return Tool.IsValid() ? Tool->GetUniqueID() : 0;
}

void FFactoryModuleStation::FinishJob()
{
    check(Phase == EPhase::Done);
    // The next product uses this same physical wrist. Hand over a parked
    // position drive after release and verified retreat, with zero target twist.
    if(Arm.IsValid() && Tool.IsValid() && Axes.IsValid())
    {
        SetLoadVelocityServo(false);
        const FTransform Park=Arm->Home().GetRelativeTransform(DriveBase);
        Axes->SetLinearPositionTarget(Park.GetLocation());
        Axes->ConstraintInstance.SetAngularOrientationTarget(Park.GetRotation());
        Axes->SetLinearVelocityTarget(FVector::ZeroVector);
        Axes->SetAngularVelocityTarget(FVector::ZeroVector);
    }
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
    FFactoryChaosPart& Part, double Dt, double Clock, double MaxAge, double VacuumPa,
    const FTransform& Dock,const FTransform& CarrierEncoder,bool PrepareOnly)
{
    if(bHoldingWorker){bHoldingWorker=false;bHoldingStop=false;}
    if(!PrepareOnly && TracksRigidSeat(Part.Id) && FMath::IsFinite(Dt) && Dt>0. && Phase!=EPhase::Fault &&
        (Phase!=EPhase::Done || Part.FoldingSeat.IsValid()))Part.SeatStationSeconds+=Dt;
    if(Phase==EPhase::Traverse && TracksRigidSeat(Part.Id) && FMath::IsFinite(Dt) && Dt>0.)
        Part.SeatIngressSeconds+=Dt;
    if (Phase == EPhase::Done)
    {
        if(!Part.FoldingSeat.IsValid())return EFactoryModuleStep::Complete;
        const auto Result=Part.FoldingSeat->Deploy(Part,Dt,Status);
        return Result==EFactoryModuleStep::Failed?Fail(Status):Result;
    }
    if (Phase == EPhase::Fault) return EFactoryModuleStep::Failed;
    if (!Part.Rigid.IsValid() || !Part.Rigid->HasFiniteState()
        || Part.SampleTime < 0 || Clock-Part.SampleTime > MaxAge
        || !Part.Measured.IsValid() || !Part.MeasuredTarget.IsValid() || !FMath::IsFinite(Dt) || Dt <= 0)
        return Fail(Part.Id + TEXT(" · 부품/계측 상태 무효"));
    if(!Part.Settings.SensorsConnected)return Fail(Part.Id+TEXT(" · 손목 카메라 연결 끊김"));
    if(Phase<=EPhase::Capture&&UFactoryPhysicsConstraint::Broken(Part.Supply))
        return Fail(Part.Id+TEXT(" · 촬영 기준인 픽업 정지구가 풀렸습니다."));
    if(PartId.IsEmpty() && Part.DockPlan && Part.DockPlan->Pending.IsValid() && !Part.DockPlan->Pending.IsReady())
    {
        Status=TEXT("도크 사전 경로 계산 중");return EFactoryModuleStep::Running;
    }
    if(PartId.IsEmpty())
    {
        const double Started=FPlatformTime::Seconds();
        const bool Ready=Initialize(Owner,Vehicle,Part);
        Part.DockInitializeWallSeconds+=FPlatformTime::Seconds()-Started;
        if(!Ready)return Fail(Error.IsEmpty()?FString(TEXT("공급 지지·패드 접촉면·구동기 초기화 실패")):FString(Error));
    }
    if (PartId != Part.Id || !Tool.IsValid() || !Axes.IsValid() || !Tool->HasFiniteState())
        return Fail(TEXT("작업 부품 또는 구동기 소실"));
    if(PrepareOnly)return EFactoryModuleStep::Running;
    const auto MeasuredShoe=Tool->Body->GetComponentTransform();
    const auto& SeatRoute=IngressWaypoints(PartId);
    const int32 IngressCount=IngressInVehicle.IsEmpty()?SeatRoute.Num():IngressInVehicle.Num();
    if(Arm.IsValid())Arm->SetTrackingLeg(Phase<=EPhase::Capture?0:Phase<=EPhase::Entry?1:
        Phase==EPhase::Traverse?100+SeatWaypoint:Phase==EPhase::Upright?100+IngressCount-1:
        Phase<=EPhase::Retain?100+IngressCount:Phase==EPhase::Retreat?1000+RetreatWaypoint:4);
    if(!Arm.IsValid() || !Arm->Tracks(MeasuredShoe))
        return Fail(TEXT("측정된 손목이 설비 가동 범위를 벗어났습니다."));
    Arm->DisplayPose(MeasuredShoe);
    auto& Vision=Part.Vision;
    // Observe the chassis while the empty wrist is above the aisle. A later load can
    // hide the mounting port. The registered chassis stays clamped throughout this job.
    // Use the locked station datum during the coarse approach; registration is
    // mandatory before a loaded part enters the installation route.
    const bool Picking=Phase==EPhase::RackStandoff||Phase==EPhase::Approach||Phase==EPhase::Capture;
    if(!Vision.Chassis.Valid() && (!Picking||Vision.Pickup.Valid()))
    {
        const bool Seen=Arm->WristCamera->ObserveWithStation(Vehicle,Dock.TransformPosition(Vehicle.ShapeInVisual.GetLocation()),
            CarrierEncoder,Arm->ItemId,Clock,Vision.Chassis,Dock);
        if(!Seen&&Phase>=EPhase::Entry)
        {
            Elapsed+=Dt;Status=TEXT("손목 카메라 차체 확인 · ")+Vision.Chassis.Reason;
            if(Elapsed>5.)return Fail(Status);
            return EFactoryModuleStep::Running;
        }
    }
    if(!Vision.Pickup.Valid() && (Picking||Vision.Chassis.Valid()) && Phase<=EPhase::Capture)
    {
        const bool Seen=Arm->WristCamera->ObserveWithStation(*Part.Rigid.Get(),Part.FeedGoal,FTransform::Identity,Arm->ItemId,Clock,Vision.Pickup,Dock);
        if(!Seen&&(Phase==EPhase::Approach||Phase==EPhase::Capture))
        {
            Elapsed+=Dt;Status=TEXT("손목 카메라 픽업 확인 · ")+Vision.Pickup.Reason;
            if(Elapsed>5.)return Fail(Status);
            return EFactoryModuleStep::Running;
        }
    }
    FString Obstacle;
    const double WorldTime=Owner->GetWorld()->GetTimeSeconds();
    const auto FreshHit=[&](const AFactoryPhysicsBody& B){return B.LastContactTimeSeconds>=0. && WorldTime-B.LastContactTimeSeconds<=.1;};
    // Only eliminate nearly identical queries on previously completed open-air strokes.
    // Keep close quarters, pickup, assembly and withdrawal fully sampled.
    const bool OpenStroke=(Phase==EPhase::CrossAisle && bReusedPickup) || (Phase==EPhase::Park && bReusedHome) ||
        (Phase==EPhase::Entry && IsGlass(PartId) && bReusedEntry);
    const bool ReuseLink=Part.Verified.IsValid() && OpenStroke && LastLinkTime>=0. && Clock-LastLinkTime<1./30. &&
        Vision.Chassis.Valid() && Close(MeasuredShoe,LastLinkCheck,.15,.08) && Close(MeasuredShoe,Reference,1.,.5) &&
        !FreshHit(*Tool.Get()) && !FreshHit(*Part.Rigid.Get());
    if(!ReuseLink){LastLinkCheck=MeasuredShoe;LastLinkTime=Clock;}
    else ++Part.SkippedDuplicateChecks;
    if(!ReuseLink && !Arm->LoadPathClear(MeasuredShoe,Tool.Get(),Obstacle))
        return Fail(FString::Printf(TEXT("로봇 링크 간섭 · %s · 경유점 %d · 손목 차체 좌표 cm %s"),
            *Obstacle,SeatWaypoint,*Vehicle.VisualPose().InverseTransformPosition(MeasuredShoe.GetLocation()).ToCompactString()));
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
    const bool Backrest=PartId.Contains(TEXT("Seat_Rear_Back"));
    const int32 BackrestLead=Backrest?BackrestControlLead(IngressInVehicle):IngressCount-3;
    const bool PrecisionBack=Backrest && ((Phase==EPhase::Traverse&&SeatWaypoint>=BackrestLead)
        || Phase==EPhase::Upright||Phase==EPhase::Seat);
    const int32 CushionLead=IngressCount-6;
    const bool PrecisionCushion=PartId==TEXT("module:Seat_Rear_Cushion") && ((Phase==EPhase::Traverse&&SeatWaypoint>=CushionLead)
        || Phase==EPhase::Upright||Phase==EPhase::Seat);
    const bool BolsterTransit=PartId.Contains(TEXT("Rear_Bolster")) && Phase==EPhase::Traverse && SeatWaypoint>=2;
    const bool PrecisionSeat=PrecisionBack||PrecisionCushion||BolsterTransit;
    const double PhaseRate=Phase>=EPhase::Retreat?Part.Settings.Return:
        (Phase==EPhase::Approach||Phase==EPhase::Seat)?Part.Settings.Approach:Part.Settings.Travel;
    ActiveSpeedFraction=PhaseRate;
    double PhaseTimeout=PrecisionSeat?240.:45.;
    double WaypointRemainingMm=-1.;
    if(Phase==EPhase::Traverse && TracksRigidSeat(PartId) &&
        IngressInVehicle.IsValidIndex(SeatWaypoint) && SeatWaypoint>0)
    {
        const bool Repaired=MeasuredGuideStartInVehicle.IsSet() && RecheckedWaypoint==SeatWaypoint;
        const FTransform& From=Repaired?MeasuredGuideStartInVehicle.GetValue():IngressInVehicle[SeatWaypoint-1];
        const FTransform& To=DetourInVehicle.IsSet()?DetourInVehicle.GetValue():IngressInVehicle[SeatWaypoint];
        const double Roll=FMath::RadiansToDegrees(From.GetRotation().AngularDistance(To.GetRotation()));
        PhaseTimeout=FMath::Max(PhaseTimeout,10.+Roll/.6);
        if(Repaired || bLoadVelocityServo || SeatWaypoint>=IngressCount-3)
        {
            // The measured rail approach advances at most one precision step per
            // control sample. Budget that travel even when PIE renders slowly.
            // The independent no-progress and physical fit checks still run.
            const FVector Centre=Part.Rigid->ShapeInVisual.GetLocation();
            const double Travel=FVector::Dist(From.TransformPosition(Centre),To.TransformPosition(Centre));
            const bool Rail=SeatWaypoint>=IngressCount-3;
            const double Samples=FMath::Max(Travel/(Rail?RailGuideStepCm:.12),Roll/(Rail?RailGuideStepDeg:.10));
            const double SamplePeriod=FMath::Max(Dt,double(UPhysicsSettings::Get()->MaxPhysicsDeltaTime));
            const double BudgetSeconds=10.+1.35*Samples*SamplePeriod;
            PhaseTimeout=FMath::Max(PhaseTimeout,BudgetSeconds*PhaseRate);
        }
    }
    if(Phase==EPhase::CrossAisle && bEmptyStrokeStarted)
        PhaseTimeout=FMath::Max(PhaseTimeout,6.+1.8*FVector::Dist(EmptyStrokeStart.GetLocation(),AboveSupply.GetLocation())/
            FMath::Min(40.,.4/Dt));
    const double WatchdogAge=Phase==EPhase::Traverse?Elapsed-LastSeatQuarterSeconds:Elapsed;
    if (WatchdogAge > PhaseTimeout/PhaseRate)
    {
        if(Phase==EPhase::Traverse && IngressInVehicle.IsValidIndex(SeatWaypoint))
        {
            const FTransform& To=DetourInVehicle.IsSet()?DetourInVehicle.GetValue():IngressInVehicle[SeatWaypoint];
            const FVector Centre=Part.Rigid->ShapeInVisual.GetLocation();
            WaypointRemainingMm=10.*FVector::Dist(Part.Measured.TransformPosition(Centre),(To*Vehicle.VisualPose()).TransformPosition(Centre));
        }
        return Fail(FString::Printf(TEXT("이동 시간 초과 · 경유점 %d · 가이드 %.1f%% · 경과 %.1f s · 진행 확인 후 %.1f/%.1f s · 경유점까지 %.1f mm · 최종 장착점까지 %.1f mm · 부품 접촉 %s · 툴 접촉 %s"),
            SeatWaypoint,100.*GuideFraction,Elapsed,WatchdogAge,PhaseTimeout/PhaseRate,WaypointRemainingMm,Part.ErrorMm,*ContactDetails(),*ToolContactDetails()));
    }
    const bool Glass = IsGlass(PartId);
    const bool FastCycle=Part.Settings.FastParts.Contains(Part.Id) && !Part.bInterrupted &&
        !FreshWristObstacle && !DepthVia.IsSet() && !SeatReplan && !DetourInVehicle.IsSet() &&
        ContactRetries==0 && Clock-Part.SampleTime<=MaxAge && Vision.Chassis.Valid();
    const bool SeatSet = PartId.EndsWith(TEXT("_Row")) || Part.FoldingSeat.IsValid();
    const bool LoadedSeatTransfer = TracksRigidSeat(PartId) && (Phase==EPhase::Lift || Phase==EPhase::Entry);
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
    const bool CertifiedTail=bTimedSeatRoute && Phase==EPhase::Traverse && SeatWaypoint>=IngressCount-3 &&
        TransitGapsCm.IsValidIndex(SeatWaypoint) && TransitGapsCm[SeatWaypoint]>=.8 &&
        FVector::Dist(IngressInVehicle[SeatWaypoint].TransformPosition(Part.Rigid->ShapeInVisual.GetLocation()),
            Part.MountInVehicle.TransformPosition(Part.Rigid->ShapeInVisual.GetLocation()))>
            (FastCycle && SeatWaypoint+1<IngressCount?2.5:5.);
    const bool FrontDocking=Held && TracksRigidSeat(PartId) &&
        ((Phase==EPhase::Traverse && SeatWaypoint>=IngressCount-3 && !CertifiedTail) || Phase>=EPhase::Upright);
    const bool FrontTracking=Held && TracksRigidSeat(PartId) && Phase>=EPhase::Traverse;
    const bool BackDockServo=PrecisionBack && Held && (Phase==EPhase::Upright||Phase==EPhase::Seat);
    const bool BolsterDockServo=Held && PartId.Contains(TEXT("Seat_Rear_Bolster")) && Phase==EPhase::Seat && !bBackingOff;
    const bool RailServo=bTimedSeatRoute && FrontDocking && Phase>=EPhase::Upright;
    if(bLoadVelocityServo && Phase!=EPhase::Traverse && !RailServo && !BackDockServo && !BolsterDockServo)SetLoadVelocityServo(false);
    const auto Datums=(RailServo || (Phase>=EPhase::Seat && Phase<=EPhase::Park))?
        FFactorySeatDatumInspection::Measure(Part,&Vehicle,Clock,MaxAge):FFactorySeatDatumInspection();
    int32 SupportingFoot=INDEX_NONE;
    if(FrontTracking && Phase==EPhase::Seat && Datums.Count==4 && Datums.Passed() && !FreshWristObstacle)
    {
        const auto& Load=*Part.Rigid.Get();
        const double Age=Owner->GetWorld()->GetTimeSeconds()-Load.LastContactTimeSeconds;
        const double FitMm=FMath::Min(Part.Settings.PositionMm,FFactorySeatDatumInspection::LimitMm);
        if(Load.LastContact==Vehicle.PartId && Age>=0. && Age<=.12 && !Load.LastImpulseNs.IsNearlyZero() &&
            Load.LastContactNormalWorld.Dot(Vehicle.VisualPose().GetUnitAxis(EAxis::Z))>=FMath::Cos(FMath::DegreesToRadians(15.)) &&
            Datums.Points[Datums.Worst].ErrorMm()<=FitMm &&
            Close(Part.Measured,Part.MeasuredTarget,FitMm*.1,Part.Settings.AngleDeg) &&
            Load.InCaptureRegion(FTransform::Identity,Part.MountInVehicle*Vehicle.VisualPose(),FitMm*.1,Part.Settings.AngleDeg))
        {
            for(int32 I=0;I<Datums.Count;++I)
                if(FVector::DistSquared(Load.LastContactWorldCm,Datums.Points[I].TargetWorld)<=FMath::Square(FitMm*.1))
                {SupportingFoot=Datums.Points[I].RigidSet;break;}
        }
    }
    const bool SealingGlass=Glass && Phase==EPhase::Capture;
    const bool Seating=SealingGlass || (Held && (Glass || LoadedSeatTransfer || FrontTracking || FrontDocking ||
        PrecisionSeat || Phase>=EPhase::Upright || (Phase==EPhase::Traverse && Part.ErrorMm<100.)));
    const auto CounterbalanceAtWrist=[&](double Gravity)
    {
        Tool->Body->AddForce(FVector::UpVector*Tool->MassKg*Gravity);
        Tool->Body->AddForceAtLocation(FVector::UpVector*Part.Rigid->MassKg*Gravity,Part.Rigid->Body->GetCenterOfMass());
    };
    if (Seating)
    {
        // Vertical gravity feed-forward and a separate finite correction budget
        // approximate a load-limited Cartesian manipulator. All wrench is applied
        // to the actual wrist. The part receives it through the finite grip.
        const double Gravity=FMath::Abs(Owner->GetWorld()->GetGravityZ());
        const double WeightN=Part.Rigid->MassKg*Gravity/100.;
        const FVector Support=Glass?Tool->Body->GetComponentLocation():Tool->Body->GetCenterOfMass();
        const FVector PartCOM=Part.Rigid->Body->GetCenterOfMass();
        const FVector PartLift=FVector::UpVector*Part.Rigid->MassKg*Gravity;
        const double MomentNm=FVector::CrossProduct(PartCOM-Support,PartLift).Size()/10000.;
        const double ForceRoom=CapacityN*.8-WeightN;
        const double TorqueRoom=CapacityN*.20*.8-MomentNm;
        if (!FMath::IsFinite(CapacityN) || ForceRoom<=0 || TorqueRoom<=0)
            return Fail(FString::Printf(TEXT("정적 하중 여유 부족 · 중량 %.1f N · 손목 모멘트 %.1f Nm"),WeightN,MomentNm));
        const double AxisN=FMath::Min(ForceRoom*.5/FMath::Sqrt(3.),200.);
        // Gravity and feedback share the measured friction moment capacity.
        // While carrying the front seat through the aperture the 65% docking
        // allocation saturated at 95 Nm during a free-space roll.
        const double TorqueNm=FrontTracking?FMath::Min(TorqueRoom*.95,160.):FMath::Min(TorqueRoom*.65,120.);
        if (!bSeatServo || FMath::Abs(AxisN-SeatAxisLimitN)>.5 || FMath::Abs(TorqueNm-SeatTorqueLimitNm)>.1)
        {
            SeatAxisLimitN=AxisN; SeatTorqueLimitNm=TorqueNm;
            Axes->SetLinearDriveParams(140000.,4500.,AxisN*100.);
            Axes->SetAngularDriveParams(10000.*10000.,1000.*10000.,TorqueNm*10000.);
        }
        // While the rack still supports the glass, balance only the wrist.
        // Transfer the pane's weight in the same physics step as the release.
        if(SealingGlass)Tool->Body->AddForce(FVector::UpVector*Tool->MassKg*Gravity);
        else CounterbalanceAtWrist(Gravity);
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
    const FTransform CameraVehicle=Vision.Chassis.Valid()?Vision.Chassis.OnMovingFixture(CarrierEncoder):Dock;
    const FVector Out = CameraVehicle.TransformVectorNoScale(ApproachInVehicle(PartId));
    if (Phase <= EPhase::RackStandoff)
    {
        MeasuredRackTravelCm += FVector::Distance(PreviousToolPosition,Actual.GetLocation());
        PreviousToolPosition = Actual.GetLocation();
    }
    const FTransform Target = Part.MountInVehicle*CameraVehicle;
    FTransform Goal;
    if (Held && (DampingTime > 0 || Part.SpeedMps > .85))
    {
        if (DampingTime <= 0)
        {
            Part.bInterrupted=true;Part.Verified.Reset();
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
    auto SeatTarget=[&](int32 Index)
    {
        if(Phase==EPhase::Traverse && Index==SeatWaypoint && DetourInVehicle.IsSet())
            return DetourInVehicle.GetValue()*CameraVehicle;
        return IngressInVehicle.IsValidIndex(Index)?IngressInVehicle[Index]*CameraVehicle:
            SeatPose(SeatRoute[Index],CameraVehicle,Target,PartCenter,Side);
    };
    const FVector Vertical=Vehicle.VisualPose().GetUnitAxis(EAxis::Z);
    const FVector CenterDelta=Part.Measured.TransformPosition(PartCenter)-Target.TransformPosition(PartCenter);
    const double AxialCm=FVector::DotProduct(CenterDelta,Vertical);
    const double CrossTrackCm=(CenterDelta-AxialCm*Vertical).Size();
    const double AttitudeDeg=FMath::RadiansToDegrees(Part.Measured.GetRotation().AngularDistance(Target.GetRotation()));
    const bool BracketAligned=CrossTrackCm<=.05 && AttitudeDeg<=.10;
    const bool PrecisionBolster=GuidedBolster && (Phase==EPhase::Upright || Phase==EPhase::Seat);
    const double BolsterLeadCm=PrecisionBolster?(SeatTarget(IngressCount-1).TransformPosition(PartCenter)-
        Target.TransformPosition(PartCenter)).Dot(Vertical):0.;
    const bool CushionSeating=PartId==TEXT("module:Seat_Rear_Cushion") && Phase==EPhase::Seat;
    const bool GuidedPath=FrontTracking || PrecisionSeat || (RearPane && Phase>=EPhase::Traverse && Phase<=EPhase::Seat);
    // Verified lower bounds on continuous source-surface clearance, in cm,
    // for each curved backrest segment (installed neighbors and brackets).
    // Bound angular error by the furthest possible point on this workpiece.
    const bool LeftBack=PartId.EndsWith(TEXT("_L"));
    // Smaller of raw CAD and collision proxy swept lower bounds. The
    // left backrest uses the locally surface-preserving return geometry.
    double GapCm=Phase>=EPhase::Upright ? (LeftBack?.030:.019) :
        SeatWaypoint>=BackrestLead+2 ? (LeftBack?.020:.030) : (LeftBack?.25:.030);
    if(PrecisionCushion)GapCm=.030; // Source hard-base bound; whole-cushion certificates below include the current station.
    double MeasuredGap=TransitGapsCm.IsValidIndex(SeatWaypoint)?TransitGapsCm[SeatWaypoint]:0.;
    if((PrecisionBack || BolsterTransit) && Phase==EPhase::Traverse && SeatSectionGapsCm.IsValidIndex(SeatWaypoint))
    {
        const auto& Sections=SeatSectionGapsCm[SeatWaypoint];
        if(!Sections.IsEmpty())
        {
            if(BolsterTransit)
                MeasuredGap=BolsterTrackingGap(Sections,GuideFraction,MeasuredGap);
            else
            {
                const int32 J=FMath::Clamp(FMath::FloorToInt(GuideFraction*Sections.Num()),0,Sections.Num()-1);
                MeasuredGap=FMath::Max(MeasuredGap,FMath::Min(Sections[J],Sections[FMath::Min(J+1,Sections.Num()-1)]));
            }
        }
    }
    const bool CertifiedTransit=PrecisionSeat && Phase==EPhase::Traverse && MeasuredGap>0.;
    const int32 PrecisionLead=BolsterTransit?2:PrecisionCushion?CushionLead:BackrestLead;
    const bool Rejoined=MeasuredGuideStartInVehicle.IsSet() && RecheckedWaypoint==SeatWaypoint && Phase==EPhase::Traverse;
    const auto& SourceRoute=DefaultIngressWaypoints(PartId);
    const bool AuditedSeatSegment=!Rejoined && (PrecisionBack||PrecisionCushion) && Phase==EPhase::Traverse &&
        SourceRoute.Num()==IngressCount && SeatWaypoint>=PrecisionLead &&
        (SeatWaypoint==PrecisionLead || Close(SeatTarget(SeatWaypoint-1),SeatPose(SourceRoute[SeatWaypoint-1],Vehicle.VisualPose(),Target,PartCenter,Side),.001,.001)) &&
        Close(SeatTarget(SeatWaypoint),SeatPose(SourceRoute[SeatWaypoint],Vehicle.VisualPose(),Target,PartCenter,Side),.001,.001);
    if (AuditedSeatSegment && PrecisionBack && !LeftBack && SeatWaypoint==BackrestLead+1)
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
    if(CertifiedTransit)
        GapCm=(PrecisionBack && AuditedSeatSegment)?FMath::Min(GapCm,MeasuredGap):MeasuredGap;
    const bool CertifiedDock=BackDockServo && BackDockGapCm>0.;
    if(CertifiedDock)GapCm=FMath::Min(GapCm,BackDockGapCm);
    const double RadiusCm=FMath::Max(1.,Part.Rigid->Body->GetUnscaledBoxExtent().Size());
    // Allocate a quarter of the installed datum tolerance each to translation
    // and the displacement of the furthest seat point under rotation. The
    // four physical rail feet are still checked individually before bolting.
    const double DatumBudgetCm=.025*FMath::Min(Part.Settings.PositionMm,FFactorySeatDatumInspection::LimitMm);
    const double PathCenterLimitCm=FrontTracking?(FrontDocking?DatumBudgetCm:.15):PrecisionSeat?FMath::Min(.025,.16*GapCm):.025;
    // At most 4.8 of the planned 8 mm transfer clearance may be consumed by
    // translation and rotation together, including the farthest seat corner.
    const double TransferAngleDeg=FMath::RadiansToDegrees((.48-PathCenterLimitCm)/RadiusCm);
    const double PathAngleLimitDeg=FrontTracking?(FrontDocking?FMath::Min(Part.Settings.AngleDeg*.25,
        FMath::RadiansToDegrees(DatumBudgetCm/RadiusCm)):TransferAngleDeg):PrecisionSeat?FMath::Min(.038,FMath::RadiansToDegrees(.20*GapCm/RadiusCm)):.038;
    // An attitude error displaces every point by at most the chord at the
    // bounding radius. Share the existing translation and rotation clearance
    // budget when checking the rigid backrest, including during approach.
    auto Chord=[&](double Deg){return 2.*RadiusCm*FMath::Sin(.5*FMath::DegreesToRadians(Deg));};
    // Include the distance the rigid part can travel before the next usable
    // sample. Reserve a further 15% of the measured geometric gap.
    // Keep the current swept interval intact down to its endpoint.
    // Switching into datum control in mid-turn discards the measured gap.
    const bool SweptTail=FastCycle && bTimedSeatRoute && Phase==EPhase::Traverse && SeatWaypoint>0 &&
        SeatWaypoint+1<IngressCount && TransitGapsCm.IsValidIndex(SeatWaypoint) &&
        TransitGapsCm[SeatWaypoint]>=.8 && IngressInVehicle.IsValidIndex(SeatWaypoint) &&
        FVector::Dist(IngressInVehicle[SeatWaypoint].TransformPosition(PartCenter),
            Part.MountInVehicle.TransformPosition(PartCenter))>2.5;
    const bool TransferClearance=FrontTracking && !FrontDocking && Phase==EPhase::Traverse && SeatWaypoint>0 &&
        (SweptTail || FVector::Dist(Part.Measured.TransformPosition(PartCenter),Target.TransformPosition(PartCenter))>10.);
    const bool UseSweepBudget=TransferClearance||AuditedSeatSegment||CertifiedTransit||CertifiedDock;
    const double FrontGap=TransitGapsCm.IsValidIndex(SeatWaypoint)?FMath::Max(0.,TransitGapsCm[SeatWaypoint]):.8;
    const double AvailableSweepCm=.85*(TransferClearance?FrontGap:GapCm);
    double SampleDrift=UseSweepBudget?(FMath::Max(0.,Clock-Part.SampleTime)+Dt)*
        (Part.Rigid->Body->GetPhysicsLinearVelocity().Size()+RadiusCm*Part.Rigid->Body->GetPhysicsAngularVelocityInRadians().Size()):0.;
    auto WithinGuide=[&](double CentreCm,double AngleDeg)
    {
        if(UseSweepBudget)return CentreCm+Chord(AngleDeg)+SampleDrift<AvailableSweepCm;
        if(RailServo && Phase==EPhase::Seat && Datums.Count==4 && Datums.Passed() && !FreshWristObstacle)
        {
            // All four feet are inside the receiver. Continue the measured
            // short insertion until the commanded stroke reaches the mounting plane.
            if(CentreCm+Chord(AngleDeg)<=3.*DatumBudgetCm)return true;
        }
        if(FrontDocking && bTimedSeatRoute && Rejoined && Phase==EPhase::Traverse && TransitGapsCm.IsValidIndex(SeatWaypoint))
        {
            const double Room=FMath::Min(3.*DatumBudgetCm,.55*TransitGapsCm[SeatWaypoint]);
            const double Drift=Dt*(Part.Rigid->Body->GetPhysicsLinearVelocity().Size()+RadiusCm*Part.Rigid->Body->GetPhysicsAngularVelocityInRadians().Size());
            if(CentreCm+Chord(AngleDeg)+Drift<Room)return true;
        }
        if(!PrecisionSeat)return CentreCm<=PathCenterLimitCm && AngleDeg<=PathAngleLimitDeg;
        return CentreCm+Chord(AngleDeg)<=PathCenterLimitCm+Chord(PathAngleLimitDeg);
    };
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
            Goal = ToolInPart * Vision.Pickup.ObjectWorld;
            Speed = 6.;
            break;
        case EPhase::Lift:
            Goal = ToolInPart * Translated(Glass?Supply:Vision.Pickup.ObjectWorld,FVector(0,0,RearPiece?130.:16.));
            break;
        case EPhase::Entry:
        {
            FTransform Entry = Glass ? Translated(Target,Out*65.) : SeatTarget(0);
            if(Glass && Part.AutomaticPath.Get(false))
            {
                if(GlassTransferInVehicle.IsEmpty())
                {
                    const double Started=FPlatformTime::Seconds();
                    FString Blocker;
                    const int32 Before=Part.ReplayedLegs;
                    const bool Found=PlanGlassTransfer(*Arm.Get(),*Tool.Get(),*Part.Rigid.Get(),Part.Measured,Entry,
                        Target,ToolInPart,CameraVehicle,GlassTransferInVehicle,Blocker,Part.Verified.Get(),Part.ReplayedLegs);
                    bReusedEntry=Part.ReplayedLegs>Before;
                    Part.ContactPlanWallSeconds+=FPlatformTime::Seconds()-Started;
                    if(!Found)return Fail(Part.Id+TEXT(" · 유리 이송 경로 탐색 실패 · ")+Blocker);
                    Part.Candidate.GlassInVehicle=GlassTransferInVehicle;
                }
                Entry=GlassTransferInVehicle[GlassTransferIndex]*CameraVehicle;
            }
            Goal = ToolInPart * (RearPiece?Translated(Entry,FVector(0,0,130)):Entry);
            break;
        }
        case EPhase::Traverse:
        {
            const FTransform Inside = RearPane ? SeatPose(RearPaneApproach[SeatWaypoint],Vehicle.VisualPose(),Target,PartCenter,Side)
                : Glass ? Translated(Target,Out*8.)
                : SeatTarget(SeatWaypoint);
            Goal = LoadedTCP * Inside;
            Speed = 14.;
            break;
        }
        case EPhase::Upright:
            Goal = LoadedTCP * (RearPane ? SeatPose(RearPaneApproach.Last(),Vehicle.VisualPose(),Target,PartCenter,Side) : (RearPiece || SeatSet || PartId.Contains(TEXT("Seat_Front_"))) ?
                SeatTarget(IngressCount-1):
                Translated(Target,Glass ? Out*5. : FVector(0,0,5)));
            Speed = 7.;
            break;
        case EPhase::Seat:
        {
            Goal = LoadedTCP * CushionGoal(Target,Vehicle.VisualPose(),CushionOffsetInVehicle.Get(FVector::ZeroVector),CushionPitchDegrees);
            Speed = 3.;
            if (GuidedBolster && !bBackingOff)
            {
                // 0.44 degrees at the loaded part brought the lower side bracket
                // inside the two 0.2 mm contact skins in the source CAD audit.
                // Centre the part at its taught axial lead-in. An installed
                // backrest can shorten the available vertical insertion stroke.
                Speed=FMath::Clamp(1.5*FMath::Max(0.,AxialCm),.08,.8);
                const double StrokeLeadCm=FMath::Clamp(.30*FMath::Max(0.,AxialCm),.008,.05);
                const double PreviousHeight=BolsterDescentHeightCm;
                if (BracketAligned)
                    BolsterDescentHeightCm=FMath::Max3(0.,BolsterDescentHeightCm-Speed*Dt,AxialCm-StrokeLeadCm);
                else
                    BolsterDescentHeightCm=FMath::Max(BolsterDescentHeightCm,AxialCm);
                if(PreviousHeight>0. && BolsterDescentHeightCm<=0.)
                    DockPositionIntegralCm-=Vertical*DockPositionIntegralCm.Dot(Vertical);
                Goal=LoadedTCP*Translated(Target,Vertical*BolsterDescentHeightCm);
            }
            break;
        }
        case EPhase::Retain:
            Goal = ReleasePose;
            break;
        case EPhase::Retreat:
            if (PlanSeatLinks(PartId))
            {
                if(!ExitInVehicle.IsValidIndex(RetreatWaypoint))return Fail(TEXT("검증된 공구 퇴피 경로 누락"));
                Goal=ExitInVehicle[RetreatWaypoint]*Vehicle.VisualPose();
            }
            else if (RearPiece)
            {
                const FVector Lane=Vehicle.VisualPose().GetUnitAxis(EAxis::Y)*Side;
                const FVector Forward=Vehicle.VisualPose().GetUnitAxis(EAxis::X);
                const FVector Inside=Out*7.+Forward*22.;
                Goal=Translated(ReleasePose,RetreatWaypoint==0?Out*7.:
                    RetreatWaypoint==1?Inside:Inside+Lane*160.);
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
            if (GuidedPath){GuideFraction=0.;MeasuredSeatQuarter=0;LastSeatQuarterSeconds=0.;}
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
    const bool FollowingGuide=GuidedPath && ((Phase==EPhase::Traverse && SeatWaypoint>((RearPane||FrontTracking)?0:PrecisionLead))||Phase==EPhase::Seat);
    const FTransform GuidedPartGoal=(GuidedPath || FrontDocking) ? LoadedTCP.Inverse()*Goal : FTransform::Identity;
    FTransform GuideStart=GuidedPartGoal;
    if(FollowingGuide)
    {
        const int32 StartIndex=Phase==EPhase::Seat?(RearPane?RearPaneApproach.Num():IngressCount)-1:SeatWaypoint-1;
        GuideStart=RearPane?SeatPose(RearPaneApproach[StartIndex],Vehicle.VisualPose(),Target,PartCenter,Side):SeatTarget(StartIndex);
        if(Rejoined)GuideStart=MeasuredGuideStartInVehicle.GetValue()*CameraVehicle;
    }
    const FTransform GuideTarget=FollowingGuide?BlendAtCenter(GuideStart,GuidedPartGoal,PartCenter,GuideFraction):GuidedPartGoal;
    const bool MovingFrontGuide=FrontTracking && !FrontDocking && FollowingGuide && Phase==EPhase::Traverse;
    bool TimedCarry=bTimedSeatRoute && MovingFrontGuide && TransferClearance && !bLoadVelocityServo;
    const double GuideTrackingCm=GuidedPath?FVector::Distance(Part.Measured.TransformPosition(PartCenter),GuideTarget.TransformPosition(PartCenter)):0.;
    const double GuideTrackingDeg=GuidedPath?FMath::RadiansToDegrees(Part.Measured.GetRotation().AngularDistance(GuideTarget.GetRotation())):0.;
    const bool SectionedGuide=CertifiedTransit && FollowingGuide &&
        SeatSectionGapsCm.IsValidIndex(SeatWaypoint) && !SeatSectionGapsCm[SeatWaypoint].IsEmpty();
    const bool CertifiedBackGuide=PrecisionBack && SectionedGuide;
    const bool BolsterGuide=BolsterTransit && SectionedGuide;
    // Scale the feed only over a swept, contact-free transfer. Reserve clearance
    // for tracking and braking before entering the next (possibly tighter) span.
    const double SinceLoadHit=Now-Part.Rigid->LastContactTimeSeconds;
    double BolsterFeed=1.;
    if(BolsterGuide && !FreshWristObstacle && (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.2))
        BolsterFeed=FMath::Clamp(GapCm/.10,1.,5.);
    double CorridorCentreCm=GuideTrackingCm, CorridorAngleDeg=GuideTrackingDeg, LeadFractionLimit=1.;
    FVector AcrossCentre=FVector::ZeroVector,AcrossRim=FVector::ZeroVector;
    TOptional<FSeatRouteSpan> GuideSpan;
    const bool CertifiedFrontGuide=MovingFrontGuide&&TransferClearance&&TransitGapsCm.IsValidIndex(SeatWaypoint);
    // A sweep checked against the current car is sufficient at 1x. This
    // does not authorize planner reuse, which remains a separate switch.
    const bool CurrentSweep=bTimedSeatRoute && CertifiedFrontGuide && FrontGap>=.8 &&
        !Part.bInterrupted && !Rejoined && !SeatReplan && !DetourInVehicle.IsSet() && !DepthVia.IsSet() &&
        !FreshWristObstacle && Clock-Part.SampleTime<=MaxAge && ContactRetries==0 &&
        (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.25);
    const bool QuickPart=FastCycle && (Part.Verified.IsValid() || CurrentSweep);
    const bool FreeCarry=QuickPart && CurrentSweep && SeatWaypoint+1!=FrontStopBefore &&
        CapacityN>1.5*(Part.Rigid->MassKg*FMath::Abs(Owner->GetWorld()->GetGravityZ())*.01);
    // After the load settles, recover the temporal feed under the same
    // damped drive. Do not toggle the drive on and off at every sample.
    if(FreeCarry && bLoadVelocityServo && Elapsed>.22 && GuideFraction<.98 &&
        GuideTrackingCm+Chord(GuideTrackingDeg)<.24*FrontGap && SampleDrift<.30*FrontGap &&
        NoProgressSeconds<.18)TimedCarry=true;
    double CertifiedForwardRoom=0.,VerifiedLead=0.;
    if(CertifiedBackGuide || CertifiedFrontGuide)
    {
        // Servo lag along a swept interval does not consume its lateral clearance.
        // Compare the measured rigid pose to ONE pose on that interval. Translation
        // and rotation must agree at the same fraction. Keep within the certified
        // current section and bound commanded lead independently of clearance.
        const FSeatRouteSpan& Span=GuideSpan.Emplace(GuideStart,GuidedPartGoal,Part.Measured,PartCenter,RadiusCm);
        if(Span.Length>UE_KINDA_SMALL_NUMBER)
        {
            const int32 Count=CertifiedBackGuide?SeatSectionGapsCm[SeatWaypoint].Num():1;
            const int32 Section=FMath::Clamp(FMath::FloorToInt(GuideFraction*Count),0,Count-1);
            const double Fraction=FMath::Clamp(Span.MeasuredFraction,double(Section)/Count,double(Section+1)/Count);
            const auto Nearest=BlendAtCenter(GuideStart,GuidedPartGoal,PartCenter,Fraction);
            AcrossCentre=Part.Measured.TransformPosition(PartCenter)-Nearest.TransformPosition(PartCenter);
            AcrossRim=RadiusCm*SmallRotationVector(Part.Measured.GetRotation()*Nearest.GetRotation().Inverse());
            const double NearCm=AcrossCentre.Size();
            const double NearDeg=FMath::RadiansToDegrees(Part.Measured.GetRotation().AngularDistance(Nearest.GetRotation()));
            if(NearCm+Chord(NearDeg)<CorridorCentreCm+Chord(CorridorAngleDeg))
            {
                CorridorCentreCm=NearCm;
                CorridorAngleDeg=NearDeg;
            }
            // A finite wrist can settle more than 0.8 mm behind the command.
            // Let the load servo take up the slack inside the same measured
            // corridor; the swept margin and measured speed are checked below.
            // A validated sweep contains all configurations up to this knot.
            // A forward displacement inside that sweep does not use its side clearance.
            // Use the full velocity bound near either end and after any tracking disturbance.
            // During Traverse the folded bench is a single rigid body. Its
            // hinge is created only after it rests on the receiving jig.
            const bool Bench=Part.FoldingSeat.IsValid();
            const bool ResumeFeed=FreeCarry && bLoadVelocityServo && Elapsed>.22 &&
                GuideFraction<.97 && NoProgressSeconds<.18 && GuideTrackingCm+Chord(GuideTrackingDeg)<FrontGap;
            if((TimedCarry || ResumeFeed) && CurrentSweep && NearCm+Chord(NearDeg)<(Bench?.24:.36)*FrontGap)
            {
                const double Horizon=FMath::Max(0.,Clock-Part.SampleTime)+2.*Dt;
                const FVector Velocity=Part.Rigid->Body->GetPhysicsLinearVelocityAtPoint(Part.Measured.TransformPosition(PartCenter));
                const FVector Rim=RadiusCm*Part.Rigid->Body->GetPhysicsAngularVelocityInRadians();
                const double Norm=Span.LinearPerCm.SizeSquared()+Span.TurnEdgePerCm.SizeSquared();
                const double Along=(Velocity.Dot(Span.LinearPerCm)+Rim.Dot(Span.TurnEdgePerCm))/FMath::Max(UE_SMALL_NUMBER,Norm);
                const double Mass=FMath::Max(1.,Part.Rigid->MassKg+Tool->MassKg);
                const double Brake=FMath::Min3(80.,40.*SeatAxisLimitN/Mass,3500.*SeatTorqueLimitNm/(Mass*RadiusCm));
                const double Remaining=(1.-FMath::Max(Fraction,GuideFraction))*Span.Length;
                if(Along>=0. && Brake>0. && Remaining>1.5 && Along*(Horizon+Along/(2.*Brake))<.5*Remaining)
                {
                    const double Lateral=(Velocity-Along*Span.LinearPerCm).Size()+(Rim-Along*Span.TurnEdgePerCm).Size();
                    const double LateralStop=Lateral*(Horizon+Lateral/(2.*Brake));
                    if(NearCm+Chord(NearDeg)+LateralStop<.5*FrontGap)
                    {
                        if(ResumeFeed)TimedCarry=true;
                        SampleDrift=FMath::Min(SampleDrift,Lateral*Horizon);
                        // The route parameter includes the sweep of the outer rim.
                        // During a turn the wrist travels less than the rim. Limit
                        // actual wrist translation AND rotation, not the sum of
                        // the two expressed at the farthest point of the load.
                        const double WristRadius=(LoadedTCP.GetLocation()-PartCenter).Size();
                        const double RadiansPerCm=Span.TurnRadians/Span.Length;
                        const double WristPerCm=Span.LinearPerCm.Size()+WristRadius*RadiansPerCm;
                        const double WristStep=(FreeCarry?(Bench?.42:.55):(Bench?.32:.44))/FMath::Max(.50,WristPerCm);
                        const double AngularStep=FMath::DegreesToRadians(Bench?.45:.65)/FMath::Max(1.e-6,RadiansPerCm);
                        const double ServoLead=FMath::Min3(WristStep,AngularStep,(FreeCarry?.65:Bench?.45:.60)*FrontGap);
                        VerifiedLead=FMath::Min(ServoLead,.25*Remaining);
                        // Keep one half of this certified span in reserve. More
                        // longitudinal room is available on a clean straight
                        // or constant-axis turn than in the normal direction.
                        const bool Centred=NearCm+Chord(NearDeg)+LateralStop<.28*FrontGap;
                        const bool Following=Centred && FreeCarry && Along>0. &&
                            LateralStop<.12*FrontGap && GuideTrackingCm+Chord(GuideTrackingDeg)<FrontGap;
                        const double Budget=Centred?(Following?10.:FreeCarry?6.:QuickPart?2.65:2.25):1.6;
                        CertifiedForwardRoom=FMath::Min3(Budget*FrontGap,.5*Remaining,
                            (Centred?(Following?14.:FreeCarry?9.:6.):4.)*ServoLead);
                    }
                }
            }
            const double LeadCm=CertifiedFrontGuide?FMath::Max(VerifiedLead,FMath::Min(TimedCarry?1.5:.40,.4*FrontGap)):.08;
            LeadFractionLimit=FMath::Min(1.,Fraction+LeadCm/Span.Length);
        }
    }
    bool CushionSupported=false;
    if(CushionSeating)
    {
        const auto& Load=*Part.Rigid.Get();
        const double Age=Now-Load.LastContactTimeSeconds;
        if(Load.LastContactTimeSeconds>=0. && Age>=0. && Age<=.12 && !Load.LastImpulseNs.IsNearlyZero() &&
            Load.LastContact!=Tool->PartId)
        {
            if(Load.LastContact!=Vehicle.PartId && Load.LastContact!=TEXT("module:Seat_Rear_Fixtures"))
                return Fail(TEXT("방석 안착 중 지정되지 않은 접촉 · ")+Load.LastContact);
            CushionSupported=Datums.Count==2 && Datums.Passed() && !FreshWristObstacle &&
                Load.LastContactNormalWorld.Dot(Vertical)>.5 &&
                (Load.LastContactWorldCm-Load.Body->GetComponentLocation()).Dot(Vertical)<0.;
        }
    }
    double GoalDistance=FVector::Distance(Actual.GetLocation(),Goal.GetLocation())+
        12.*Actual.GetRotation().AngularDistance(Goal.GetRotation());
    if(PrecisionBolster)
        GoalDistance=CrossTrackCm+FMath::Abs(AxialCm-(Phase==EPhase::Upright?2.:0.))+FMath::DegreesToRadians(AttitudeDeg)*45.;
    else if(GuidedPath || FrontDocking)
        GoalDistance=FVector::Distance(Part.Measured.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter))+
            RadiusCm*Part.Measured.GetRotation().AngularDistance(GuidedPartGoal.GetRotation());
    const double SignificantProgressCm=GuidedPath?FMath::Min(.02,(FrontTracking?.08:.5)*PathCenterLimitCm):BolsterDockServo?.002:.02;
    // At a change of corridor width the load can move back to the new segment
    // start before travelling towards its end. Measure that alignment against
    // the currently commanded guide. Each advance below requires an actual
    // fresh load measurement within both limits and has a bounded lookahead.
    // The first three glass spans are above the receiving flange. Prove
    // clearance once per stroke, including the actual load and the arm.
    // If proof is unavailable, use the fine contact approach unchanged.
    const bool PaneCandidate=RearPane && Held && FollowingGuide && Phase==EPhase::Traverse &&
        SeatWaypoint>0 && SeatWaypoint+1<RearPaneApproach.Num() && !Part.bInterrupted && !Rejoined &&
        !DepthVia.IsSet() && !FreshWristObstacle && ContactRetries==0 && Clock-Part.SampleTime<=MaxAge &&
        (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.25);
    constexpr double PaneGapCm=.30;
    if(PaneCandidate && !TransitGapsCm.IsValidIndex(SeatWaypoint))
    {
        TransitGapsCm.SetNumZeroed(SeatWaypoint+1);
        const FFactorySeatClearance Scene(*Part.Rigid.Get(),Tool.Get(),Target);
        FString Issue;
        if(ClearMeasuredSeatStroke(Scene,*Arm.Get(),*Part.Rigid.Get(),*Tool.Get(),LoadedTCP,
            GuideStart,GuidedPartGoal,PartCenter,RadiusCm,PaneGapCm,Issue))
            TransitGapsCm[SeatWaypoint]=PaneGapCm;
        else if(FastCycle)
        {
            // Try smaller positive clearance bands. Unproven segments keep
            // a fine approach and never inherit another segment's clearance.
            for(const double Band:{.18,.10})
                if(ClearMeasuredSeatStroke(Scene,*Arm.Get(),*Part.Rigid.Get(),*Tool.Get(),LoadedTCP,
                    GuideStart,GuidedPartGoal,PartCenter,RadiusCm,Band,Issue))
                {TransitGapsCm[SeatWaypoint]=Band;break;}
        }
        UE_LOG(LogTemp,Display,TEXT("GLASS_SWEEP index=%d clearance_mm=%.1f %s"),SeatWaypoint,
            10.*TransitGapsCm[SeatWaypoint],*Issue);
    }
    const double PaneRoom=PaneCandidate?TransitGapsCm[SeatWaypoint]:0.;
    const bool ProfilePane=PaneCandidate && PaneRoom>=(FastCycle?.10:PaneGapCm) && !bLoadVelocityServo;
    if(ProfilePane)
    {
        const auto& Span=GuideSpan.Emplace(GuideStart,GuidedPartGoal,Part.Measured,PartCenter,RadiusCm);
        const auto Near=BlendAtCenter(GuideStart,GuidedPartGoal,PartCenter,Span.MeasuredFraction);
        CorridorCentreCm=FVector::Dist(Near.TransformPosition(PartCenter),Part.Measured.TransformPosition(PartCenter));
        CorridorAngleDeg=FMath::RadiansToDegrees(Near.GetRotation().AngularDistance(Part.Measured.GetRotation()));
    }
    bool InsideGuide=FollowingGuide && WithinGuide(CorridorCentreCm,CorridorAngleDeg);
    double MeasuredStepEnd=GuideFraction;
    if(!InsideGuide && Rejoined && CertifiedFrontGuide && bLoadVelocityServo && !Part.FoldingSeat.IsValid() &&
        !SeatReplan && !FreshWristObstacle && (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.2) &&
        GuideFraction<LeadFractionLimit && GuideSpan->Length>UE_KINDA_SMALL_NUMBER &&
        GuideTrackingCm+Chord(GuideTrackingDeg)<=2. && Clock-LastBridgeCheckClock>=.12)
    {
        // The bounding-sphere gate can overestimate deviation during a loaded
        // turn. Authorize just one measured, swept command and its braking room.
        LastBridgeCheckClock=Clock;
        const double Linear=Part.Rigid->Body->GetPhysicsLinearVelocityAtPoint(Part.Measured.TransformPosition(PartCenter)).Size();
        const double EdgeSpeed=Linear+RadiusCm*Part.Rigid->Body->GetPhysicsAngularVelocityInRadians().Size();
        const double Mass=FMath::Max(1.,Tool->MassKg+Part.Rigid->MassKg);
        const double Brake=FMath::Max(.01,FMath::Min3(80.,40.*SeatAxisLimitN/Mass,3500.*SeatTorqueLimitNm/(Mass*RadiusCm)));
        const double Travel=EdgeSpeed*(FMath::Max(0.,Clock-Part.SampleTime)+2.*Dt+EdgeSpeed/(2.*Brake));
        const double Gap=FMath::Max(.8,Travel/.65);
        const double End=FMath::Min(LeadFractionLimit,GuideFraction+FMath::Min(.35,4.*PhaseRate*Dt)/GuideSpan->Length);
        const FTransform Next=BlendAtCenter(GuideStart,GuidedPartGoal,PartCenter,End);
        const FFactorySeatClearance Scene(*Part.Rigid.Get(),Tool.Get(),Target);
        if(ClearMeasuredSeatStroke(Scene,*Arm.Get(),*Part.Rigid.Get(),*Tool.Get(),LoadedTCP,
            Part.Measured,GuideTarget,PartCenter,RadiusCm,Gap,Obstacle) &&
            ClearMeasuredSeatStroke(Scene,*Arm.Get(),*Part.Rigid.Get(),*Tool.Get(),LoadedTCP,
                GuideTarget,Next,PartCenter,RadiusCm,Gap,Obstacle))
        {
            InsideGuide=true;
            MeasuredStepEnd=End;
            LeadFractionLimit=End;
            UE_LOG(LogTemp,Verbose,TEXT("SEAT_CLEAR_GUIDE_STEP %s waypoint=%d fraction=%.4f gap_cm=%.2f"),
                *PartId,SeatWaypoint,End,Gap);
        }
    }
    const bool AdvancingGuide=InsideGuide && GuideFraction<LeadFractionLimit;
    if(CertifiedFrontGuide && InsideGuide && !FreshWristObstacle &&
        (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.2))
    {
        // Only measured travel inside the swept corridor earns another window.
        // Three distinct checkpoints bound the whole stroke even with noisy feedback.
        const int32 Quarter=FMath::Clamp(FMath::FloorToInt(4.*FMath::Min(GuideFraction,GuideSpan->MeasuredFraction)),0,3);
        if(Quarter>MeasuredSeatQuarter){MeasuredSeatQuarter=Quarter;LastSeatQuarterSeconds=Elapsed;}
    }
    const double ProgressDistance=FollowingGuide && GuideFraction<1.
        ?(CertifiedBackGuide?GoalDistance:GuideTrackingCm+RadiusCm*FMath::DegreesToRadians(GuideTrackingDeg)):GoalDistance;
    if(AdvancingGuide || CushionSupported || SupportingFoot!=INDEX_NONE || ProgressDistance<BestGoalDistanceCm-SignificantProgressCm)
    {
        BestGoalDistanceCm=AdvancingGuide?TNumericLimits<double>::Max():ProgressDistance;
        NoProgressSeconds=0;
    }
    else NoProgressSeconds+=Dt;
    const double CorridorDeviation=CorridorCentreCm+Chord(CorridorAngleDeg);
    // Correct compliant-load lag while there is still braking clearance. Keep the
    // force and torque limits of the existing wrist drives and the physical stop.
    double CrossTrackStoppingCm=0.;
    // The front seat continues to rotate above the tunnel after its centre
    // crosses the door. Its corners still need stopping room on those spans.
    const bool FrontSeatTransit=CertifiedFrontGuide && !Part.FoldingSeat.IsValid();
    const bool CheckStopping=FrontSeatTransit || (CertifiedFrontGuide && FMath::Abs(FVector::DotProduct(
        GuideStart.TransformPosition(PartCenter)-Target.TransformPosition(PartCenter),CameraVehicle.GetUnitAxis(EAxis::Y)))>12.);
    if(CheckStopping && !bLoadVelocityServo && GuideSpan->Length>UE_KINDA_SMALL_NUMBER)
    {
        // Project the measured twist onto the certified path tangent. Motion
        // along it is already swept. Transverse translation and rotation must
        // fit before the next measurement and a finite-force stop.
        const FVector Vel=Part.Rigid->Body->GetPhysicsLinearVelocityAtPoint(Part.Measured.TransformPosition(PartCenter));
        const FVector Rim=RadiusCm*Part.Rigid->Body->GetPhysicsAngularVelocityInRadians();
        const FVector& Line=GuideSpan->LinearPerCm;
        const FVector& Turn=GuideSpan->TurnEdgePerCm;
        const double Rate=(Vel.Dot(Line)+Rim.Dot(Turn))/FMath::Max(UE_SMALL_NUMBER,Line.SizeSquared()+Turn.SizeSquared());
        const FVector Lateral=Vel-Line*Rate,Rolling=Rim-Turn*Rate;
        const double CrossSpeed=Lateral.Size()+Rolling.Size();
        const double Mass=FMath::Max(1.,Tool->MassKg+Part.Rigid->MassKg);
        const double Brake=FMath::Max(.01,FMath::Min3(80.,40.*SeatAxisLimitN/Mass,3500.*SeatTorqueLimitNm/(Mass*RadiusCm)));
        const double StopTime=FMath::Max(0.,Clock-Part.SampleTime)+2.*Dt+CrossSpeed/(2.*Brake);
        const double Predicted=(AcrossCentre+Lateral*StopTime).Size()+(AcrossRim+Rolling*StopTime).Size();
        // A corrective velocity towards the centreline does not spend the
        // same margin as an outward one. Include a possible overshoot.
        CrossTrackStoppingCm=FMath::Max(0.,Predicted-AcrossCentre.Size()-AcrossRim.Size());
    }
    const bool NeedsLoadDamping=(FrontSeatTransit && CorridorDeviation>.65*AvailableSweepCm) ||
        (CrossTrackStoppingCm>.12*AvailableSweepCm && CorridorDeviation+CrossTrackStoppingCm>.65*AvailableSweepCm) ||
        (NoProgressSeconds>.30 && CorridorDeviation+SampleDrift>.65*AvailableSweepCm);
    if(!SeatReplan && CertifiedFrontGuide && !bLoadVelocityServo && NeedsLoadDamping && !FreshWristObstacle &&
        (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.5))
    {
        SetLoadVelocityServo(true);
        TimedCarry=false;RouteFeedCmS=0.;
        NoProgressSeconds=0.;BestGoalDistanceCm=TNumericLimits<double>::Max();
        UE_LOG(LogTemp,Display,TEXT("SEAT_WRIST_DAMPING part=%s waypoint=%d corridor_mm=%.2f reserve_mm=%.2f"),
            *PartId,SeatWaypoint,10.*CorridorDeviation,10.*(AvailableSweepCm-CorridorDeviation-SampleDrift));
    }
    const bool CanSkipKnot=SeatWaypoint+1<IngressCount-3 && !DetourInVehicle.IsSet();
    // Intermediate knots are guides. If the physical load has stopped
    // making progress, certify a connection from its current pose to the
    // next guide, even when it is only millimetres from this nominal knot.
    const bool LeadStalled=CertifiedFrontGuide && NoProgressSeconds>.9 &&
        !FreshWristObstacle && (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.5);
    const bool MissedKnot=GuideFraction>=.995 && CanSkipKnot && (LeadStalled || GuideTrackingCm>.40 || GuideTrackingDeg>.7);
    // Give a freshly validated starting pose time to settle under feedback.
    // InsideGuide still gates every forward command during this interval.
    const bool AtRepairedStart=FrontSeatTransit && Rejoined && GuideFraction<=UE_KINDA_SMALL_NUMBER;
    const bool MissedCorridor=TransferClearance && FollowingGuide && NoProgressSeconds>.28 &&
        (!AtRepairedStart || LeadStalled) &&
        (CorridorDeviation+SampleDrift>=AvailableSweepCm || MissedKnot || LeadStalled);
    const bool FrontRail=FrontDocking && !Part.FoldingSeat.IsValid();
    const bool ObservedRest=FrontRail && !FreshWristObstacle &&
        RailDwell.Sample(*Part.Rigid.Get(),*Tool.Get(),Clock,Dt,FMath::Min(.025,DatumBudgetCm));
    const bool LeadEndpoint=FrontRail && FollowingGuide && Phase==EPhase::Traverse &&
        SeatWaypoint+1==IngressCount && Close(Actual,Goal,.05,.05) &&
        FVector::Dist(Part.Measured.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter))<=.025 &&
        Part.Measured.GetRotation().AngularDistance(GuidedPartGoal.GetRotation())<=FMath::DegreesToRadians(.03) &&
        FVector::Dist(GuideTarget.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter))+
            RadiusCm*GuideTarget.GetRotation().AngularDistance(GuidedPartGoal.GetRotation())<=.01;
    const bool StalledLeadIn=bTimedSeatRoute && FrontDocking && FollowingGuide && Phase==EPhase::Traverse &&
        !LeadEndpoint && (!InsideGuide || GuideFraction>=.995) && NoProgressSeconds>.9 && !FreshWristObstacle &&
        (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.5);
    const bool ResumeTransfer=bReplanAfterPause && (FrontSeatTransit || (FrontRail && FollowingGuide));
    bReplanAfterPause=false;
    if(SeatReplan || ResumeTransfer || ((MissedCorridor || StalledLeadIn) && Clock-LastReplanClock>.35))
    {
        if(FreshWristObstacle || (Part.Rigid->LastContactTimeSeconds>=0. && SinceLoadHit<.2))
            return Fail(TEXT("좌석 반입 중 실측 접촉 · ")+ContactDetails()+TEXT(" · ")+ToolContactDetails());
        if(!SeatReplan)
        {
            if(++ReplansAtKnot>5)return Fail(FString::Printf(TEXT("반입 재계획 후 반복 추종 실패 · 경유점 %d · 위치 %.1f mm, 회전 %.2f°"),SeatWaypoint,10.*GuideTrackingCm,GuideTrackingDeg));
            // One fixed load hold owns the wrist from braking through validation.
            // Do not re-anchor the spring to a drifting wrist on every survey.
            SetLoadVelocityServo(true);RouteFeedCmS=0.;
            if(!FrontSeatTransit)LoadPositionIntegral=LoadAngleIntegral=FVector::ZeroVector;
            // A guide inside the aperture is optional only if the replacement
            // path passes the loaded-body and arm sweeps to the next guide.
            const bool RejoinNext=MissedKnot || (AtRepairedStart && LeadStalled && CanSkipKnot);
            const int32 End=RejoinNext && !ResumeTransfer?SeatWaypoint+1:SeatWaypoint;
            SeatReplan=MakeShared<FFactorySeatReplan>(Part,Tool.Get(),Target,IngressInVehicle[End]*CameraVehicle,LoadedTCP,CameraVehicle,
                (StalledLeadIn || (ResumeTransfer && FrontRail))?.1:.8);
            SeatReplan->GoalIndex=End;
            UE_LOG(LogTemp,Display,TEXT("SEAT_REPLAN_START part=%s waypoint=%d fraction=%.4f tracking_mm=%.2f lead_stalled=%d angle_deg=%.3f swept_error_mm=%.2f drift_mm=%.2f budget_mm=%.2f"),
                *PartId,SeatWaypoint,GuideFraction,10.*GuideTrackingCm,LeadStalled,GuideTrackingDeg,
                10.*CorridorDeviation,10.*SampleDrift,10.*AvailableSweepCm);
        }
        auto& Repair=*SeatReplan;
        DriveLoadVelocity(Part,Repair.HoldPose,Dt);
        Status=PartId+TEXT(" · 현재 자세에서 남은 반입 경로 재계산");
        const FVector MeasuredCentreVelocity=Part.Rigid->Body->GetPhysicsLinearVelocityAtPoint(Part.Measured.TransformPosition(PartCenter));
        const FVector MeasuredOmega=Part.Rigid->Body->GetPhysicsAngularVelocityInRadians();
        const double EdgeSpeed=MeasuredCentreVelocity.Size()+RadiusCm*MeasuredOmega.Size();
        const double Horizon=Dt+FMath::Max(0.,Clock-Part.SampleTime);
        if(!Repair.bSampledStart)
        {
            // Only sample a new origin when the real gripped load can hold
            // it within the allowed gap. The bounded 19-candidate search has
            // its own progress and must not consume the actuator settling clock.
            bool BrakePathClear=EdgeSpeed*Horizon<=.20*Repair.MinimumGap;
            if(!BrakePathClear)
            {
                const double Mass=FMath::Max(1.,Part.Rigid->MassKg+Tool->MassKg);
                const double Brake=FMath::Max(.01,FMath::Min3(80.,40.*SeatAxisLimitN/Mass,3500.*SeatTorqueLimitNm/(Mass*RadiusCm)));
                const double StopTime=Horizon+(FrontSeatTransit?Dt:0.)+EdgeSpeed/(2.*Brake);
                const double CachedGap=TransitGapsCm.IsValidIndex(SeatWaypoint)?TransitGapsCm[SeatWaypoint]:0.;
                const double BrakeTravel=EdgeSpeed*StopTime;
                // Unmeasured terminal spans have a zero cache slot. Obtain the
                // needed margin from the current stock and its actual stopping sweep.
                const double CheckGap=CachedGap>0. && BrakeTravel<=.65*CachedGap?
                    Repair.MinimumGap:FMath::Max(Repair.MinimumGap,BrakeTravel/.65);
                FTransform Stopped=RotateAtCenter(Part.Measured,PartCenter,SmallRotationQuat(MeasuredOmega*StopTime));
                Stopped.AddToTranslation(MeasuredCentreVelocity*StopTime);
                // A compliant gripper need not have zero velocity to be observed.
                // Check the whole measured braking sweep against this actual car,
                // then check the loaded links before accepting a moving sample.
                BrakePathClear=Repair.Scene.HasTransitGap(Part.Measured,Stopped,PartCenter,CheckGap,Obstacle) &&
                    Arm->LoadPathClear(LoadedTCP*Stopped,Tool.Get(),Obstacle,Part.Rigid.Get(),&Stopped);
            }
            if(!BrakePathClear)
            {
                Repair.ClearBrakeSeconds=0.;
                Repair.LastBrakeSample=-1.;
                Repair.UnsettledSeconds+=Dt;
                if(Repair.UnsettledSeconds>7.)return Fail(FString::Printf(
                    TEXT("좌석 제동 공간 부족 · 경유점 %d · 외곽 속도 %.2f cm/s · 제동 경로 %s · 접촉 %s"),SeatWaypoint,EdgeSpeed,*Obstacle,*ContactDetails()));
                return EFactoryModuleStep::Running;
            }
            Repair.UnsettledSeconds=0.;
            if(FrontSeatTransit)
            {
                // A finite-force grip can move slightly while braking. The swept
                // stopping path above measures the clearance on this vehicle.
                if(Part.SampleTime>Repair.LastBrakeSample)
                {
                    const double Interval=Repair.LastBrakeSample<0.?0.:Part.SampleTime-Repair.LastBrakeSample;
                    Repair.ClearBrakeSeconds=Interval<=MaxAge?Repair.ClearBrakeSeconds+Interval:0.;
                    Repair.LastBrakeSample=Part.SampleTime;
                }
                if(Repair.ClearBrakeSeconds<.12)return EFactoryModuleStep::Running;
            }
            Repair.From=Part.Measured;
            Repair.bSampledStart=true;
        }
        Arm->SetTrackingLeg(100+SeatReplan->GoalIndex);
        const auto Result=SeatReplan->Advance(*Arm.Get(),*Part.Rigid.Get(),*Tool.Get());
        Arm->SetTrackingLeg(100+SeatWaypoint);
        if(Result==FFactorySeatReplan::EResult::Pending)return EFactoryModuleStep::Running;
        if(Result==FFactorySeatReplan::EResult::Blocked)
        {
            if(SeatReplan->GoalIndex!=SeatWaypoint)
            {
                Repair.To=IngressInVehicle[SeatWaypoint]*CameraVehicle;
                Repair.GoalIndex=SeatWaypoint;
                Repair.Resample();
                return EFactoryModuleStep::Running;
            }
            return Fail(FString::Printf(TEXT("현재 자세에서 반입 경로 19개 차단 · 경유점 %d · %s"),SeatWaypoint,*SeatReplan->Blocker));
        }
        const double Drift=FVector::Dist(SeatReplan->From.TransformPosition(PartCenter),Part.Measured.TransformPosition(PartCenter))+
            RadiusCm*SeatReplan->From.GetRotation().AngularDistance(Part.Measured.GetRotation());
        // A compliant load can oscillate at a stationary wrist. Check its
        // actual drift plus motion to the next sample against the clearance
        // this candidate measured, including the small bridge from the load.
        const double BridgeBudget=Drift+EdgeSpeed*Horizon;
        Arm->SetTrackingLeg(100+Repair.GoalIndex);
        const bool LinkClear=Arm->LoadPathClear(LoadedTCP*Part.Measured,Tool.Get(),Obstacle,Part.Rigid.Get(),&Part.Measured);
        Arm->SetTrackingLeg(100+SeatWaypoint);
        if(BridgeBudget>.65*Repair.Gaps[0] || !LinkClear ||
            !Repair.Scene.HasTransitGap(Part.Measured,Repair.From,PartCenter,Repair.MinimumGap,Obstacle))
        {
            if(++Repair.MeasuredRestarts>4)
            {
                if(Repair.GoalIndex==SeatWaypoint)return Fail(FString::Printf(
                    TEXT("재계획한 경로의 시작 여유 부족 · 경유점 %d · 변위 %.2f mm · 여유 %.2f mm · %s"),
                    SeatWaypoint,10.*BridgeBudget,10.*Repair.Gaps[0],*Obstacle));
                Repair.To=IngressInVehicle[SeatWaypoint]*CameraVehicle;
                Repair.GoalIndex=SeatWaypoint;
                Repair.MeasuredRestarts=0;
            }
            Repair.Resample();
            return EFactoryModuleStep::Running;
        }
        DetourInVehicle.Reset();
        if(SeatReplan->Via.IsSet())DetourInVehicle=SeatReplan->Via->GetRelativeTransform(CameraVehicle);
        DetourExitGapCm=SeatReplan->Gaps[1];
        if(SeatWaypoint!=SeatReplan->GoalIndex)ReplansAtKnot=0;
        SeatWaypoint=SeatReplan->GoalIndex;
        TransitGapsCm[SeatWaypoint]=SeatReplan->Gaps[0];
        RecheckedWaypoint=SeatWaypoint;MeasuredGuideStartInVehicle=SeatReplan->From.GetRelativeTransform(CameraVehicle);
        UE_LOG(LogTemp,Display,TEXT("SEAT_LOCAL_REPLAN part=%s waypoint=%d candidate=%d gap_cm=%.2f previous_leg_s=%.3f"),*PartId,SeatWaypoint,SeatReplan->Candidate,SeatReplan->Gaps[0],Elapsed);
        const FTransform& RejoinGoal=SeatReplan->Via.IsSet()?SeatReplan->Via.GetValue():SeatReplan->To;
        PreviousRejoinRemainingCm=FVector::Dist(Part.Measured.TransformPosition(PartCenter),RejoinGoal.TransformPosition(PartCenter))+
            RadiusCm*Part.Measured.GetRotation().AngularDistance(RejoinGoal.GetRotation());
        // This certified stroke starts at the measured load. Its clock starts at
        // dispatch, just like a normal waypoint. Failed surveys keep their deadline.
        const FSeatRouteSpan Accepted(SeatReplan->From,RejoinGoal,Part.Measured,PartCenter,RadiusCm);
        GuideFraction=FrontSeatTransit?Accepted.MeasuredFraction:0.;
        SeatReplan.Reset();LastReplanClock=Clock;MeasuredSeatQuarter=0;LastSeatQuarterSeconds=0.;
        RouteFeedCmS=Elapsed=NoProgressSeconds=Stable=0.;
        // A repaired front-seat span starts at the measured load. Keep its
        // load feedback until the next knot instead of returning immediately
        // to the wrist-only drive that triggered this repair.
        // Carry the measured static load correction across the handoff.
        if(!FrontSeatTransit)LoadPositionIntegral=LoadAngleIntegral=FVector::ZeroVector;
        if(CertifiedFrontGuide && bTimedSeatRoute && !FrontSeatTransit)SetLoadVelocityServo(false);
        BestGoalDistanceCm=TNumericLimits<double>::Max();DockPositionIntegralCm=DockRotationIntegralRad=FVector::ZeroVector;
        Status=PartId+TEXT(" · 재계획한 반입 경로 이동");
        return EFactoryModuleStep::Running;
    }
    const bool RecheckFront=TransferClearance && CorridorDeviation<FrontGap;
    const double RemainingToKnot=FVector::Dist(Part.Measured.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter))+
        RadiusCm*Part.Measured.GetRotation().AngularDistance(GuidedPartGoal.GetRotation());
    // Require measured progress proportional to clearance before paying for
    // another full sweep. Never start successive surveys from a stalled pose.
    const double RecheckTravelCm=CertifiedBackGuide?FMath::Clamp(2.*MeasuredGap,.05,.5):.5;
    const bool CanRecheck=RecheckedWaypoint!=SeatWaypoint || (Rejoined && RemainingToKnot+RecheckTravelCm<PreviousRejoinRemainingCm);
    if((PrecisionBack || RecheckFront) && FollowingGuide && Phase==EPhase::Traverse && NoProgressSeconds>.6 &&
        CanRecheck && TransitGapsCm.IsValidIndex(SeatWaypoint) &&
        SeatSectionGapsCm.IsValidIndex(SeatWaypoint) && !FreshWristObstacle && SinceLoadHit>.5 &&
        GuideTrackingCm<(RecheckFront?.65:.2) && GuideTrackingDeg<(RecheckFront?1.:.2) && Stationary(*Part.Rigid.Get(),.5))
    {
        // The measured load can settle beside a narrow nominal centreline.
        // Check a new continuous corridor all the way to the SAME waypoint.
        // Contact, fastening and the next waypoint still use the original datums.
        const double Started=FPlatformTime::Seconds();
        if(RecheckedWaypoint!=SeatWaypoint)MeasuredGuideStartInVehicle.Reset();
        RecheckedWaypoint=SeatWaypoint;
        PreviousRejoinRemainingCm=RemainingToKnot;
        const FFactorySeatClearance Scene(*Part.Rigid.Get(),Tool.Get(),Target);
        auto Prev=Part.Measured;
        TArray<double> Sections;
        for(int32 J=1;J<=16;++J)
        {
            const auto NextPose=BlendAtCenter(Part.Measured,GuidedPartGoal,PartCenter,double(J)/16.);
            double Gap=0.;
            if(RecheckFront)
            {
                for(double Band:{2.,1.2,.8})
                    if(Scene.HasTransitGap(Prev,NextPose,PartCenter,Band,Obstacle)){Gap=Band;break;}
            }
            else Gap=Scene.TransitGapCm(Prev,NextPose,PartCenter);
            if(Gap<=0. || !Arm->LoadPathClear(LoadedTCP*NextPose,Tool.Get(),Obstacle,Part.Rigid.Get(),&NextPose))break;
            Sections.Add(Gap);
            Prev=NextPose;
        }
        Part.ContactPlanWallSeconds+=FPlatformTime::Seconds()-Started;
        if(Sections.Num()==16)
        {
            TransitGapsCm[SeatWaypoint]=FMath::Min(Sections);
            SeatSectionGapsCm[SeatWaypoint]=MoveTemp(Sections);
            MeasuredGuideStartInVehicle=Part.Measured.GetRelativeTransform(CameraVehicle);
            MeasuredSeatQuarter=0;LastSeatQuarterSeconds=0.;GuideFraction=RouteFeedCmS=Elapsed=NoProgressSeconds=Stable=0.;BestGoalDistanceCm=TNumericLimits<double>::Max();
            DockPositionIntegralCm=DockRotationIntegralRad=FVector::ZeroVector;
            UE_LOG(LogTemp,Display,TEXT("SEAT_MEASURED_REJOIN %s waypoint=%d centre_mm=%.3f angle_deg=%.4f"),
                *PartId,SeatWaypoint,GuideTrackingCm*10.,GuideTrackingDeg);
            return EFactoryModuleStep::Running;
        }
    }
    const bool SettledBolster=BolsterDockServo && BolsterDescentHeightCm<=.015 && BracketAligned;
    if((((FrontTracking || PrecisionSeat) && (FollowingGuide || AuditedSeatSegment) && Phase==EPhase::Traverse) ||
        RailServo || BackDockServo || SettledBolster) &&
        !bLoadVelocityServo && NoProgressSeconds>(bTimedSeatRoute && FrontTracking?.6:2.) &&
        !FreshWristObstacle && (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.5) &&
        GuideTrackingCm<1. && GuideTrackingDeg<(bTimedSeatRoute && FrontTracking?5.:1.))
    {
        // A compliant tool can roll about the wrong centre when the wrist
        // position and angle drives saturate separately. Control the same
        // current load target using the force-limited wrist velocity drives.
        SetLoadVelocityServo(true);
        NoProgressSeconds=0.;
        BestGoalDistanceCm=TNumericLimits<double>::Max();
        UE_LOG(LogTemp,Display,TEXT("SEAT_LOAD_VELOCITY_SERVO %s waypoint=%d center_mm=%.3f angle_deg=%.4f sweep_budget_mm=%.3f drift_mm=%.3f"),
            *PartId,SeatWaypoint,10.*GuideTrackingCm,GuideTrackingDeg,UseSweepBudget?10.*AvailableSweepCm:0.,10.*SampleDrift);
    }
    const bool FineBackHold=(PrecisionBack || BolsterGuide) && bLoadVelocityServo && !FreshWristObstacle &&
        (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.5) &&
        GuideTrackingCm<.10 && GuideTrackingDeg<.18 && Stationary(*Part.Rigid.Get(),.5);
    const double SettleLimit=FineBackHold||((FrontTracking||BolsterDockServo) && GoalDistance<.5 && !FreshWristObstacle)?6.:3.;
    if (NoProgressSeconds>SettleLimit && Phase!=EPhase::Retain)
    {
        if(bEmptyStrokeStarted && !Part.Grip && CommissionFrontSeat())
        {
            const FSeatRouteSpan Span(EmptyStrokeStart,Goal,Actual,FVector::ZeroVector,27.,true);
            FTransform At,Near;
            At.Blend(EmptyStrokeStart,Goal,EmptyStrokeFraction);
            Near.Blend(EmptyStrokeStart,Goal,Span.MeasuredFraction);
            UE_LOG(LogTemp,Display,TEXT("SEAT_EMPTY_STOP fraction=%.5f measured=%.5f at_cm=%.3f at_deg=%.3f lateral_cm=%.3f lateral_deg=%.3f fresh_obstacle=%d"),
                EmptyStrokeFraction,Span.MeasuredFraction,FVector::Dist(Actual.GetLocation(),At.GetLocation()),
                FMath::RadiansToDegrees(Actual.GetRotation().AngularDistance(At.GetRotation())),
                FVector::Dist(Actual.GetLocation(),Near.GetLocation()),FMath::RadiansToDegrees(Actual.GetRotation().AngularDistance(Near.GetRotation())),FreshWristObstacle);
        }
        if(Phase==EPhase::Capture && PartId.Contains(TEXT("Seat_Front_")) && !SeatSet && RejectedSeatPads.Num()<4)
        {
            const FTransform Pad=FTransform(FVector(0,0,-1))*Actual;
            const auto Reading=ProbeShoe(*Part.Rigid.Get(),Pad,false);
            UE_LOG(LogTemp,Display,TEXT("MODULE_GRIP_REPROBE %s contacts=%d sectors=%d gap_mm=%.2f"),
                *PartId,Reading.Near,Reading.Quadrants,GoalDistance*10.);
            Part.bInterrupted=true;Part.Verified.Reset();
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
            Part.bInterrupted=true;Part.Verified.Reset();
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
        if(Phase==EPhase::Seat && Datums.Count==4 && Datums.bValid)
        {
            const auto& Load=*Part.Rigid.Get();
            double NearestCm=TNumericLimits<double>::Max();
            for(const auto& Foot:MakeArrayView(Datums.Points).Left(Datums.Count))
                NearestCm=FMath::Min(NearestCm,FVector::Dist(Foot.TargetWorld,Load.LastContactWorldCm));
            Alignment+=FString::Printf(TEXT(" · 체결점 최대 %.2f mm · 최근 접촉-가까운 발 %.2f mm · 충격량 %.3f N·s · 수직 법선 %.2f · 부품 속도 %.2f mm/s"),
                Datums.Points[Datums.Worst].ErrorMm(),10.*NearestCm,Load.LastImpulseNs.Size(),
                Load.LastContactNormalWorld.Dot(Vertical),10.*Load.Body->GetPhysicsLinearVelocity().Size());
        }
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
        if(FrontTracking && FollowingGuide && Phase==EPhase::Traverse)
        {
            const auto& End=GuidedPartGoal;
            UE_LOG(LogTemp,Warning,TEXT("SEAT_KNOT_HOLD waypoint=%d fraction=%.9f load_cm=%.5f wrist_cm=%.5f wrist_deg=%.5f speed_cm_s=%.5f spin_rad_s=%.6f radius_cm=%.3f current_gap=%.4f next_gap=%.4f tail=%d depth_hold=%d dwell_s=%.3f edge_mm_s=%.3f substep_mm=%.3f"),
                SeatWaypoint,GuideFraction,FVector::Dist(Part.Measured.TransformPosition(PartCenter),End.TransformPosition(PartCenter)),
                FVector::Dist(Actual.GetLocation(),Goal.GetLocation()),FMath::RadiansToDegrees(Actual.GetRotation().AngularDistance(Goal.GetRotation())),
                Part.Rigid->Body->GetPhysicsLinearVelocity().Size(),Part.Rigid->Body->GetPhysicsAngularVelocityInRadians().Size(),RadiusCm,
                FrontGap,TransitGapsCm.IsValidIndex(SeatWaypoint+1)?TransitGapsCm[SeatWaypoint+1]:0.,CertifiedTail,DepthHoldStarted>=0.,
                RailDwell.Duration,10.*RailDwell.ObservedEdgeCmS,10.*RailDwell.UnobservedCm);
        }
        return Fail(FString::Printf(TEXT("%s · 경유점 %d · 제어 잔차 %.1f mm · 부품 %.1f mm%s · 보정 한도 %.0f N/축, %.1f Nm · 파지 최대 충격량 %.2f N·s/%.2f N·m·s · 접촉 %s / %s"),
            bSeatServo?TEXT("저하중 안착 중 정지"):TEXT("수렴 정지"),SeatWaypoint,GoalDistance*10.,Part.ErrorMm,*Alignment,
            SeatAxisLimitN,SeatTorqueLimitNm,PeakGripLinearImpulseNs,PeakGripAngularImpulseNms,
            *(ContactRetries?ContactDetails()+TEXT(" · 최초 ")+RetryCause:ContactDetails()),*ToolContactDetails()));
    }
    FTransform Command=Goal;
    TOptional<FTransform> FeedFrom,FeedTo;
    double KnotSpeedCmS=0.;
    const bool ClearingCabin=Phase==EPhase::Retreat && RetreatWaypoint>0;
    // The glazing arm also has long unloaded strokes. Use a measured
    // acceleration/braking profile for its approach and return. The pad
    // contact, release and initial lift off the glass retain their drives.
    const bool Overhead=Phase==EPhase::CrossAisle || Phase==EPhase::RaiseEmpty ||
        Phase==EPhase::Park || (Phase==EPhase::RackStandoff && !bBackingAwayFromPad);
    const bool PaneTravel=Glass && Overhead && !Held && !Part.bInterrupted;
    const bool TimedEmpty=PaneTravel || (bTimedSeatRoute && (ClearingCabin || Overhead));
    const bool EmptyStroke=PaneTravel || (PlanSeatLinks(PartId) && (Phase==EPhase::RaiseEmpty || Phase==EPhase::CrossAisle ||
        Phase==EPhase::Retreat || Phase==EPhase::Park || TimedEmpty));
    if(EmptyStroke)
    {
        if(!bEmptyStrokeStarted){EmptyStrokeStart=Actual;bEmptyStrokeStarted=true;}
        FTransform At;
        At.Blend(EmptyStrokeStart,Goal,EmptyStrokeFraction);
        if(TimedEmpty)
        {
            // The route check covers the lift, overhead crossing, descent to
            // rack standoff and final park. The close-range withdrawal uses its
            // separately commissioned profile until the wrist is outside.
            constexpr double WristRadiusCm=27.;
            const FSeatRouteSpan Span(EmptyStrokeStart,Goal,Actual,FVector::ZeroVector,WristRadiusCm,true);
            FTransform Near;
            Near.Blend(EmptyStrokeStart,Goal,Span.MeasuredFraction);
            const double Across=FVector::Dist(Near.GetLocation(),Actual.GetLocation())+
                WristRadiusCm*Near.GetRotation().AngularDistance(Actual.GetRotation());
            if(!FreshWristObstacle && Across<.8)
            {
                // Make the empty wrist's lead time-based in the checked
                // overhead corridor. Keep the narrow withdrawal and docking
                // envelope and check the candidate wrist before committing.
                const bool FastOverhead=(Part.Verified.IsValid() || (FastCycle && !Held && bSetupCompleted && !HomeWaypoints.IsEmpty())) &&
                    (OpenStroke || Phase==EPhase::Park || Phase==EPhase::CrossAisle) && !Part.bInterrupted &&
                    Part.Settings.FastParts.Contains(Part.Id) && !FreshHit(*Tool.Get()) && Across<.35 &&
                    (1.-EmptyStrokeFraction)*Span.Length>35.;
                // After decoupling, use a larger advance only in the middle
                // of a clean return. Check the intermediate pose as well as
                // the endpoint so the distance between samples never grows.
                const bool FreeExit=ClearingCabin && bTimedSeatRoute && !Part.bInterrupted && !Held &&
                    !FreshHit(*Tool.Get()) && Across<.25 && EmptyStrokeFraction*Span.Length>6. &&
                    (1.-EmptyStrokeFraction)*Span.Length>12. && Span.TurnRadians<.15;
                const double ExitLead=FreeExit?(FastCycle && Across<.15?2.8:QuickPart || Across<.15?2.2:1.85):1.2;
                const bool OpenPane=FastCycle && PaneTravel && Overhead && Phase!=EPhase::RackStandoff &&
                    !FreshHit(*Tool.Get()) && Across<.25 && (1.-EmptyStrokeFraction)*Span.Length>35.;
                const double EmptyLead=ClearingCabin?ExitLead:PaneTravel?(Phase==EPhase::RackStandoff?2.5:OpenPane?6.:4.):
                    FastOverhead?FMath::Clamp(155.*Dt,5.,9.):5.;
                const double Next=Span.Advance(EmptyStrokeFraction,Dt,(ClearingCabin?(FastCycle && FreeExit?80.:60.):PaneTravel?(FastCycle?125.:95.):200.)*PhaseRate,
                    (ClearingCabin?26.:PaneTravel?(OpenPane?80.:55.):100.)*PhaseRate,
                    (ClearingCabin?90.:PaneTravel?(OpenPane?225.:165.):300.)*PhaseRate,EmptyLead,RouteFeedCmS);
                FTransform Preview;
                Preview.Blend(EmptyStrokeStart,Goal,Next);
                const double Reach=FMath::Abs(Span.MeasuredFraction-Next)*Span.Length;
                const bool CheckMiddle=FreeExit || ((FastOverhead || PaneTravel) && Reach>1.);
                const int32 Steps=OpenPane?FMath::Max(CheckMiddle?2:1,FMath::CeilToInt(Reach/2.)):CheckMiddle?2:1;
                for(int32 Sample=1;Sample<Steps;++Sample)
                {
                    FTransform Check;
                    Check.Blend(EmptyStrokeStart,Goal,FMath::Lerp(Span.MeasuredFraction,Next,double(Sample)/Steps));
                    if(!Arm->LoadPathClear(Check,Tool.Get(),Obstacle))
                        return Fail(TEXT("빈 공구 이동 중 로봇 링크 간섭 · ")+Obstacle);
                }
                if(!Arm->LoadPathClear(Preview,Tool.Get(),Obstacle))
                    return Fail(TEXT("공급대 이동 중 로봇 링크 간섭 · ")+Obstacle);
                EmptyStrokeFraction=Next;
            }
            else
            {
                if(RouteFeedCmS>0. && Across>.8 && bEmptyStrokeStarted && CommissionFrontSeat())
                    UE_LOG(LogTemp,Verbose,TEXT("SEAT_EMPTY_TRACK fraction=%.4f measured=%.4f across_cm=%.3f"),EmptyStrokeFraction,Span.MeasuredFraction,Across);
                RouteFeedCmS=0.;
            }
            Speed=150.;
            FeedFrom=At;
            Part.TimedEmptySeconds+=Dt;
        }
        else if(Close(Actual,At,.5,.5))
        {
            const double Cm=FVector::Dist(EmptyStrokeStart.GetLocation(),Goal.GetLocation());
            const double Deg=FMath::RadiansToDegrees(EmptyStrokeStart.GetRotation().AngularDistance(Goal.GetRotation()));
            const double Steps=FMath::Max(Cm/FMath::Min(.4,Speed*PhaseRate*Dt),Deg/FMath::Min(.4,18.*PhaseRate*Dt));
            EmptyStrokeFraction=FMath::Min(1.,EmptyStrokeFraction+1./FMath::Max(1.,Steps));
        }
        Command.Blend(EmptyStrokeStart,Goal,EmptyStrokeFraction);
        if(FeedFrom.IsSet())FeedTo=Command;
    }
    if(FollowingGuide)
    {
        if(ProfilePane)
        {
            // Bound advance along the swept path independently of normal
            // tracking. Do not carry speed into the next pane alignment.
            const auto& Span=GuideSpan.GetValue();
            const double MovingKg=FMath::Max(1.,Tool->MassKg+Part.Rigid->MassKg);
            const double Brake=FMath::Min3(35.,40.*SeatAxisLimitN/MovingKg,3500.*SeatTorqueLimitNm/(MovingKg*RadiusCm));
            const double Room=PaneRoom*.7-CorridorCentreCm-Chord(CorridorAngleDeg);
            const double Delay=Dt+FMath::Max(0.,Clock-Part.SampleTime);
            double AdvanceRoom=Room;
            if(FastCycle && Room>.45*PaneRoom && Span.Length>1. && Brake>0. &&
                Phase==EPhase::Traverse && SeatWaypoint+1<RearPaneApproach.Num() &&
                (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.25))
            {
                const FVector V=Part.Rigid->Body->GetPhysicsLinearVelocityAtPoint(Part.Measured.TransformPosition(PartCenter));
                const FVector W=RadiusCm*Part.Rigid->Body->GetPhysicsAngularVelocityInRadians();
                const double Scale=Span.LinearPerCm.SizeSquared()+Span.TurnEdgePerCm.SizeSquared();
                const double Along=(V.Dot(Span.LinearPerCm)+W.Dot(Span.TurnEdgePerCm))/FMath::Max(UE_SMALL_NUMBER,Scale);
                const double Across=(V-Along*Span.LinearPerCm).Size()+(W-Along*Span.TurnEdgePerCm).Size();
                const double Left=(1.-FMath::Max(Span.MeasuredFraction,GuideFraction))*Span.Length;
                const double StopDelay=Delay+Dt;
                if(Along>=0. && Along*(StopDelay+Along/(2.*Brake))<.35*Left &&
                    Across*(StopDelay+Across/(2.*Brake))<.20*Room)
                    AdvanceRoom=FMath::Max(Room,FMath::Min(2.*Room,.30*Left));
            }
            const double Limit=TravelSpeedBeforeStop(AdvanceRoom,Brake,Delay);
            if(InsideGuide && Limit>0.)
                GuideFraction=Span.Advance(GuideFraction,Dt,FMath::Min((FastCycle?5.:3.)*PhaseRate,Limit),(FastCycle?2.:1.2)*PhaseRate,
                    Brake,FMath::Min(FastCycle?.16:.09,.5*AdvanceRoom),RouteFeedCmS);
            else RouteFeedCmS=0.;
        }
        else if(TimedCarry)
        {
            const auto& Span=GuideSpan.GetValue();
            const double Reserve=AvailableSweepCm-CorridorDeviation-CrossTrackStoppingCm;
            const double Age=FMath::Max(0.,Clock-Part.SampleTime);
            const double Horizon=FMath::Max(.04,Age+2.*Dt);
            const double MassKg=FMath::Max(1.,Part.Rigid->MassKg+Tool->MassKg);
            // Acceleration at the outer seat edge is limited by both the
            // measured wrist torque reserve and available translational force.
            const double Accel=FMath::Min3(235.,70.*SeatAxisLimitN/MassKg,
                6500.*SeatTorqueLimitNm/(MassKg*FMath::Max(1.,RadiusCm)));
            const double RoomCm=FMath::Max(0.,Reserve);
            const double BrakeAccel=.65*Accel;
            const double ForwardRoom=FMath::Max(RoomCm,CertifiedForwardRoom);
            const double StopSpeed=TravelSpeedBeforeStop(ForwardRoom,BrakeAccel,Horizon);
            const double SweepCruise=FMath::Min3(125.*PhaseRate,.80*ForwardRoom/Horizon,StopSpeed);
            // Keep the additional feed within one measured servo advance.
            // Do not reduce an already safe ordinary cruise in open space.
            const double BaseStop=TravelSpeedBeforeStop(RoomCm,BrakeAccel,Horizon);
            const double BaseCruise=FMath::Min(.80*RoomCm/Horizon,BaseStop);
            // A measured forward component is already inside the swept
            // volume. Budget the new lead relative to the moving workpiece.
            // The span still caps the absolute command and terminal braking.
            const double Follow=FreeCarry && CertifiedForwardRoom>RoomCm && VerifiedLead>0.?
                FMath::Clamp(RouteFeedCmS*.75,0.,.65*SweepCruise):0.;
            const double Cruise=CertifiedForwardRoom>RoomCm?
                FMath::Min(SweepCruise,FMath::Max(BaseCruise,Follow+VerifiedLead/FMath::Max(.001,Dt))):SweepCruise;
            // Bound the angle the farthest point can sweep over sensor latency
            // plus braking. Treat the entire load as a mass at its outer radius.
            const double AngularBrake=.40*SeatTorqueLimitNm/(MassKg*FMath::Square(.01*RadiusCm));
            // Project only the rotational component of the proven interval
            // into angular braking room. Keep lateral stop and tracking tests.
            const double ArcRoom=FMath::Max(RoomCm,CertifiedForwardRoom*Span.TurnEdgePerCm.Size());
            const double SafeTurn=TravelSpeedBeforeStop(.60*ArcRoom/RadiusCm,AngularBrake,Horizon+Dt);
            const double TurnLimit=FMath::Min(60.*PhaseRate,FMath::RadiansToDegrees(SafeTurn));
            if(SeatWaypoint+1!=FrontStopBefore && SeatWaypoint+1<IngressCount-3 &&
                TransitGapsCm.IsValidIndex(SeatWaypoint+1) && Span.Length>1.)
            {
                const FTransform Next=SeatTarget(SeatWaypoint+1);
                const FSeatRouteSpan Outgoing(GuidedPartGoal,Next,GuidedPartGoal,PartCenter,RadiusCm);
                const double Change=(Span.LinearPerCm-Outgoing.LinearPerCm).Size()+(Span.TurnEdgePerCm-Outgoing.TurnEdgePerCm).Size();
                if(Change<1. && Outgoing.Length>1. &&
                    FVector::Dist(Next.TransformPosition(PartCenter),Target.TransformPosition(PartCenter))>12.)
                {
                    // Use only a third of the smaller certified clearance to
                    // coast and brake even if the next control sample is lost.
                    const double Room=FMath::Min3(FrontGap,TransitGapsCm[SeatWaypoint+1],RoomCm)*.33;
                    const double Brake=.45*Accel;
                    KnotSpeedCmS=FMath::Min(Cruise,TravelSpeedBeforeStop(Room,Brake,Horizon)/(1.+Change));
                    if(CurrentSweep && Change<(FreeCarry?.60:.45) && Outgoing.Length>2. && TransitGapsCm[SeatWaypoint+1]>=.8)
                    {
                        // A continuous tangent may cross a guide under power.
                        // Reserve room to stop in either corridor and cap
                        // the change in direction by one motor update.
                        const double Shared=FMath::Min3(RoomCm,TransitGapsCm[SeatWaypoint+1],Outgoing.Length*.5);
                        const double TurnSpeed=Brake*Dt/FMath::Max(.001,Change);
                        const double Corner=FMath::Min3(Cruise,TurnSpeed,TravelSpeedBeforeStop(.44*Shared,Brake,Horizon));
                        KnotSpeedCmS=FMath::Max(KnotSpeedCmS,Corner);
                    }
                }
            }
            if(InsideGuide && !FreshWristObstacle && (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.2))
            {
                const double MaxLead=FMath::Max(VerifiedLead,FMath::Min(1.5,.4*FrontGap));
                const double Lead=FMath::Min(MaxLead+Follow*Dt,FMath::Max(MaxLead,
                    (FreeCarry && VerifiedLead>0.?.84:.63)*FrontGap));
                const bool Recovered=FreeCarry && VerifiedLead>0. && CertifiedForwardRoom>RoomCm &&
                    CorridorDeviation+CrossTrackStoppingCm<.32*FrontGap;
                GuideFraction=Span.Advance(GuideFraction,Dt,bLoadVelocityServo?FMath::Min(Recovered?15.:8.,Cruise):Cruise,
                    bLoadVelocityServo?FMath::Min(Recovered?7.:4.,TurnLimit):TurnLimit,Accel,Lead,RouteFeedCmS,KnotSpeedCmS);
            }
            else RouteFeedCmS=0.;
            FeedFrom=LoadedTCP*GuideTarget;
            Part.TimedCarrySeconds+=Dt;
            Part.PeakTimedCarryCmS=FMath::Max(Part.PeakTimedCarryCmS,Part.Rigid->Body->GetPhysicsLinearVelocity().Size());
        }
        else if(InsideGuide)
        {
            const double Cm=FVector::Distance(GuideStart.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter));
            const double Degrees=FMath::RadiansToDegrees(GuideStart.GetRotation().AngularDistance(GuidedPartGoal.GetRotation()));
            // Bound time-based feed and look-ahead independently. Only advance
            // after observing the workpiece inside the current tracking limits.
            const bool MovingFront=FrontTracking && Phase==EPhase::Traverse;
            const bool OpenTurn=CertifiedBackGuide && SeatWaypoint<IngressCount-3;
            const double RailCm=bTimedSeatRoute?FMath::Max(RailGuideStepCm,DatumBudgetCm):RailGuideStepCm;
            const double RailDeg=bTimedSeatRoute?FMath::Max(RailGuideStepDeg,FMath::RadiansToDegrees(.8*DatumBudgetCm/RadiusCm)):RailGuideStepDeg;
            // Damping can last a complete span. Once the measured load has
            // recovered, increase the guide increment gradually while leaving
            // the velocity servo engaged. Re-check the free side margin every
            // sample. Keep the original profile at the rail, on a rejoin or
            // immediately after contact. The total rim step is also capped below.
            const bool CleanStroke=Part.Verified.IsValid() && Part.Settings.FastParts.Contains(Part.Id) &&
                !Part.bInterrupted && !Rejoined && !FreshWristObstacle && Clock-Part.SampleTime<=MaxAge &&
                (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.25);
            const bool DampedTransfer=CurrentSweep && bLoadVelocityServo && !FrontDocking;
            const double Spare=AvailableSweepCm-CorridorDeviation-CrossTrackStoppingCm-SampleDrift;
            const double Blend=DampedTransfer?FMath::Clamp((Spare/AvailableSweepCm-.42)/.36,0.,1.):0.;
            const bool PaneFeed=RearPane && CleanStroke && Phase==EPhase::Traverse && SeatWaypoint>0 &&
                SeatWaypoint<RearPaneApproach.Num()-1 && GuideTrackingCm<.018 && GuideTrackingDeg<.025;
            const double ToGo=(1.-GuideFraction)*(Cm+RadiusCm*FMath::DegreesToRadians(Degrees));
            const bool FastRail=FastCycle && FrontTracking && bTimedSeatRoute && !Rejoined &&
                !bBackingOff && (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.25) &&
                (Phase==EPhase::Seat || FrontDocking) && ToGo>.40;
            // Slow to the original incremental feed before touching the
            // receiver. The four rail feet are inspected at the same tolerance.
            const bool FinePane=FastCycle && RearPane && !Rejoined && !bBackingOff &&
                (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.25) && ToGo>.14;
            const double Ramp=FastRail?1.35*FMath::Clamp((ToGo-.4)/.60,0.,1.):0.;
            const double FineStep=FinePane?FMath::Min(.075,.15*ToGo):PaneFeed?.024:.02;
            const double LinearLeadCm=MovingFront?(FrontDocking?RailCm+.09*Ramp:.12+(FreeCarry?.17:.10)*Blend):
                OpenTurn?.08:PrecisionSeat?FMath::Min(.02*BolsterFeed,.22*GapCm):FastRail?.02+.09*Ramp:FineStep;
            const double AngleLeadDeg=MovingFront?(FrontDocking?RailDeg+.045*Ramp:.10+(FreeCarry?.095:.07)*Blend):
                OpenTurn?.10:PrecisionSeat?FMath::Min(.015*BolsterFeed,FMath::RadiansToDegrees(.16*GapCm/RadiusCm)):FinePane?.035:.015;
            // During a loaded turn the far seat edge moves faster than its
            // centre. Leave clearance for the finite wrist to arrest the roll.
            double RollRate=(MovingFront||OpenTurn)?4.+(FreeCarry?2.*Blend:0.):.8*BolsterFeed;
            if(MovingFront && TransferClearance && Degrees>2.)
            {
                const double Used=(GuideTrackingCm+Chord(GuideTrackingDeg)+SampleDrift)/AvailableSweepCm;
                const double Braking=FMath::Clamp((Used-.25)/.45,0.,1.);
                const double SafeRate=FMath::Clamp(FMath::RadiansToDegrees(.5*FrontGap/(RadiusCm*.40)),.6,4.);
                RollRate=FMath::Lerp(RollRate,SafeRate,Braking);
            }
            const double Segments=FMath::Max(Cm/FMath::Min(Dt*PhaseRate*(MovingFront?8.+(FreeCarry?4.*Blend:0.):OpenTurn?4.:FastRail?3.:FinePane?1.5:BolsterFeed),LinearLeadCm),
                Degrees/FMath::Min(Dt*PhaseRate*RollRate,AngleLeadDeg));
            double Advance=1./FMath::Max(1.,Segments);
            if(Blend>0.)
            {
                const double RimStep=Cm+RadiusCm*FMath::DegreesToRadians(Degrees);
                Advance=FMath::Min(Advance,FMath::Min(FreeCarry?.43:.32,.5*Spare)/FMath::Max(UE_SMALL_NUMBER,RimStep));
            }
            if(BolsterGuide)
                Advance=FMath::Min(Advance,1./SeatSectionGapsCm[SeatWaypoint].Num());
            if(MeasuredStepEnd>GuideFraction)Advance=FMath::Min(Advance,MeasuredStepEnd-GuideFraction);
            else if(UseSweepBudget)
            {
                const double Room=AvailableSweepCm-CorridorCentreCm-Chord(CorridorAngleDeg)-SampleDrift;
                Advance=FMath::Min(Advance,FMath::Max(0.,Room)/FMath::Max(UE_SMALL_NUMBER,Cm+RadiusCm*FMath::DegreesToRadians(Degrees)));
            }
            GuideFraction=FMath::Max(GuideFraction,FMath::Min(LeadFractionLimit,GuideFraction+Advance));
        }
        Command=LoadedTCP*BlendAtCenter(GuideStart,GuidedPartGoal,PartCenter,GuideFraction);
        // Feed the changing pane guide into the existing bounded wrist
        // drive. Never feed forward through final glass contact or rework.
        const bool GlassGuide=RearPane && Phase==EPhase::Traverse && SeatWaypoint>0 &&
            SeatWaypoint<RearPaneApproach.Num()-1 && Part.Settings.FastParts.Contains(Part.Id) &&
            (Part.Verified.IsValid() || ProfilePane) && !Part.bInterrupted && !FreshWristObstacle && ContactRetries==0 &&
            (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.25);
        if((bTimedSeatRoute || GlassGuide || ProfilePane) && !bLoadVelocityServo)
        {
            FeedFrom=LoadedTCP*GuideTarget;
            FeedTo=Command;
        }
    }
    const bool CarryingSeat=!Glass && Held && Phase>=EPhase::Entry && Phase<=EPhase::Upright && !PrecisionBolster && !GuidedPath;
    // Carry to the 8 cm pre-alignment plane with a ramp instead of
    // driving a slow constant positional step along the entire normal.
    const bool PaneTransit=Glass && Phase==EPhase::Traverse && (!RearPane || SeatWaypoint==0) &&
        !Part.bInterrupted && ContactRetries==0;
    const bool GlassTransfer=Glass && (Phase==EPhase::Lift || Phase==EPhase::Entry || PaneTransit);
    const bool TimedTransfer=(bTimedSeatRoute && LoadedSeatTransfer) || GlassTransfer;
    if(TimedTransfer)
    {
        // The glazing planner sweeps a wrist-space blend. The seat planner
        // instead rotates around the payload centre. Follow the checked curve.
        const FTransform& Measured=GlassTransfer?Actual:Part.Measured;
        if(!bEmptyStrokeStarted){EmptyStrokeStart=Measured;bEmptyStrokeStarted=true;}
        const FTransform To=GlassTransfer?Goal:LoadedTCP.Inverse()*Goal;
        const double Radius=GlassTransfer?Part.Rigid->Body->Bounds.SphereRadius+
            FVector::Distance(Actual.GetLocation(),Part.Rigid->Body->Bounds.Origin):RadiusCm;
        const FSeatRouteSpan Span(EmptyStrokeStart,To,Measured,GlassTransfer?FVector::ZeroVector:PartCenter,Radius,GlassTransfer);
        auto PoseAt=[&](double T)
        {
            if(!GlassTransfer)return LoadedTCP*BlendAtCenter(EmptyStrokeStart,To,PartCenter,T);
            FTransform Wrist; Wrist.Blend(EmptyStrokeStart,To,T); return Wrist;
        };
        const bool Lift=Phase==EPhase::Lift;
        const double LoadKg=Part.Rigid->MassKg+Tool->MassKg;
        const double Accel=GlassTransfer&&Lift?FMath::Min3(25.,50.*SeatAxisLimitN/LoadKg,5000.*SeatTorqueLimitNm/(LoadKg*Radius)):
            FMath::Min3(Lift?35.:140.,60.*SeatAxisLimitN/LoadKg,6000.*SeatTorqueLimitNm/(LoadKg*Radius));
        FeedFrom=PoseAt(EmptyStrokeFraction);
        // A validated preset entry is a usable program too. bReusedEntry
        // alone is only set on the automatic planner branch.
        const bool VerifiedGlass=GlassTransfer && (bReusedEntry ||
            (!Part.AutomaticPath.Get(false) && Part.Verified.IsValid()));
        const bool FastOpen=Part.Settings.FastParts.Contains(Part.Id) && !Part.bInterrupted && !Lift &&
            Clock-Part.SampleTime<=MaxAge && (VerifiedGlass || (LoadedSeatTransfer && Part.bUsedSeatRoute)) &&
            !FreshHit(*Tool.Get()) && !FreshHit(*Part.Rigid.Get()) && CapacityN>1.5*LoadKg*.01*FMath::Abs(Owner->GetWorld()->GetGravityZ()) &&
            (1.-EmptyStrokeFraction)*Span.Length>35.;
        const double Lead=Lift?.8:PaneTransit?1.35:FastOpen?5.:3.;
        // Leave margin below the .85 m/s disturbance threshold even on a
        // high-refresh workstation. The finite grip still governs the ramp.
        const double Cruise=Lift?(GlassTransfer?16.:20.):PaneTransit?23.:FastOpen?(GlassTransfer?80.:110.):(GlassTransfer?50.:95.);
        EmptyStrokeFraction=Span.Advance(EmptyStrokeFraction,Dt,Cruise*PhaseRate,(GlassTransfer?28.:45.)*PhaseRate,
            PaneTransit?FMath::Min(55.,Accel):Accel,Lead,RouteFeedCmS);
        Command=PoseAt(EmptyStrokeFraction);
        FeedTo=Command;
    }
    else if (CarryingSeat)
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
    if(!bLoadVelocityServo && (FrontDocking || PrecisionBolster || GuidedPath))
    {
        // An unloaded contact-free prealignment can still settle ~0.12 deg off
        // target due to wrist/grip compliance. Relative TCP compensation alone
        // cannot reject a common tool + part attitude bias. Close a slow outer
        // loop on the sensed PART, keeping the same force/torque/command caps.
        FTransform CommandedPart=LoadedTCP.Inverse()*Command;
        const FVector WantedCenter=CommandedPart.TransformPosition(PartCenter);
        // Nominal advance is already present in FeedTo. During a clean
        // transfer, integrate the error at the previous sample, not the
        // next step. Otherwise the integral stores a false forward bias
        // that the controller must remove at every change of direction.
        const bool TrackingGuide=FeedFrom.IsSet() && FeedTo.IsSet() && GuideFraction<1. &&
            ((TimedCarry && CurrentSweep && GuideTrackingCm+Chord(GuideTrackingDeg)<.45*FrontGap) ||
             (ProfilePane && InsideGuide && GuideTrackingCm+Chord(GuideTrackingDeg)<.7*PaneRoom));
        const FVector Expected=TrackingGuide?GuideTarget.TransformPosition(PartCenter):WantedCenter;
        const FQuat DesiredAngle=TrackingGuide?GuideTarget.GetRotation():CommandedPart.GetRotation();
        const FVector PositionError=Expected-Part.Measured.TransformPosition(PartCenter);
        const FVector RotVector=SmallRotationVector(DesiredAngle*Part.Measured.GetRotation().Inverse());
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
                    DockPositionIntegralCm=(DockPositionIntegralCm+PositionError*(.75*Dt)).GetClampedToMaxSize(FrontTracking?.65:.12);
                if(SpringNm.Size()<.85*SeatTorqueLimitNm || FVector::DotProduct(RotVector,SpringNm)<=0.)
                    DockRotationIntegralRad=(DockRotationIntegralRad+RotVector*(.75*Dt)).GetClampedToMaxSize(FMath::DegreesToRadians(FrontTracking?1.:.45));
            }
            else
            {
                DockPositionIntegralCm*=FMath::Exp(-2.*Dt);
                DockRotationIntegralRad*=FMath::Exp(-2.*Dt);
            }
            const FVector Trim=(DockRotationIntegralRad+.35*RotVector).GetClampedToMaxSize(FMath::DegreesToRadians(FrontTracking?1.1:.5));
            CommandedPart=RotateAtCenter(CommandedPart,PartCenter,SmallRotationQuat(Trim));
            CommandedPart.AddToTranslation((DockPositionIntegralCm+.35*PositionError).GetClampedToMaxSize(FrontTracking?.65:.15));
            Command=LoadedTCP*CommandedPart;
        }
    }
    // A rail foot that is already carrying a measured contact load ends
    // insertion. Hold the finite drive at its current reference while the
    // four measured feet and gripped workpiece settle for fastening.
    if(SupportingFoot!=INDEX_NONE || CushionSupported)Command=Reference;
    // Inspect the corridor before the servo moves. Source CAD still checks the complete
    // load, links, aperture and fixtures while the depth camera supplies live obstacles.
    auto& Depth=*Arm->WristCamera;
    const auto* Factory=Cast<AFactoryRuntime>(Owner);
    if(Depth.ScanTravel(Goal.GetLocation(),Clock,Tool.Get(),Held?Part.Rigid.Get():nullptr,Factory && Factory->bShowTravelDepth))
    {++Part.TravelScans;Part.TravelReturns+=Depth.DepthReturns.Num();}
    const auto Start=Actual.GetLocation();
    const FVector Look=Start+(Goal.GetLocation()-Start).GetClampedToMaxSize(45.);
    const auto* Obstruction=Depth.InTravelCorridor(Start,Look,5.,Part.Rigid.Get(),&Vehicle);
    // A return close to the TCP in a door opening can be a measured, cleared jamb.
    // Stop only if the observed surface intersects the projected tool on this stroke.
    if(Obstruction && (Phase==EPhase::Traverse || Phase==EPhase::Seat || Phase==EPhase::Retreat))
    {
        const auto* Surface=Obstruction->Surface.Get();
        const FVector Forward=(Goal.GetLocation()-Start).GetClampedToMaxSize(8.);
        const auto Extent=Tool->Body->GetScaledBoxExtent()+FVector(.2);
        bool Intersects=false;
        for(int I=1;I<=4 && !Intersects;++I)
            Intersects=Surface->OverlapComponent(Start+Forward*(I*.25),Actual.GetRotation(),FCollisionShape::MakeBox(Extent));
        if(!Intersects)Obstruction=nullptr;
    }
    if(DepthVia.IsSet() || Obstruction)
    {
        const bool FreeTravel=Phase==EPhase::CrossAisle || Phase==EPhase::RaiseEmpty || Phase==EPhase::Park ||
            Phase==EPhase::Entry || (Phase==EPhase::Lift && FVector::Dist(Start,PickupStandoff.GetLocation())>25.);
        auto ClearEdge=[&](const FTransform& From,const FTransform& To,const FFactorySeatClearance* Space)
        {
            const int32 Steps=FMath::Max(1,FMath::CeilToInt(FMath::Max(FVector::Distance(From.GetLocation(),To.GetLocation())/3.,
                FMath::RadiansToDegrees(From.GetRotation().AngularDistance(To.GetRotation()))/3.)));
            for(int32 I=1;I<=Steps;++I)
            {
                FTransform At;At.Blend(From,To,double(I)/Steps);
                const FTransform Load=Held?LoadedTCP.Inverse()*At:FTransform::Identity;
                FString Why;
                if(!Arm->LoadPathClear(At,Tool.Get(),Why,Held?Part.Rigid.Get():nullptr,Held?&Load:nullptr) ||
                   (Space && Space->CargoBlocked(Load,Why)))return false;
            }
            return true;
        };
        if(!DepthVia.IsSet() && Obstruction && FreeTravel && DepthHoldStarted<0.)
        {
            const auto* Surface=Obstruction->Surface.Get();
            const double Clearance=Held?FMath::Max(20.,Part.Rigid->Body->Bounds.BoxExtent.GetMin()):14.;
            const auto Heading=(Goal.GetLocation()-Start).GetSafeNormal();
            const auto Across=FVector::CrossProduct(Heading,FVector::UpVector).GetSafeNormal(UE_SMALL_NUMBER,FVector::RightVector);
            TUniquePtr<FFactorySeatClearance> Space;
            if(Held)Space=MakeUnique<FFactorySeatClearance>(*Part.Rigid.Get(),Tool.Get(),Part.MeasuredTarget);
            for(const FVector& Dir:{FVector::UpVector,Across,-Across})
            {
                const double Reach=FVector::DotProduct(Surface->Bounds.BoxExtent,Dir.GetAbs())+Clearance;
                FTransform Via=Actual;Via.SetLocation(Obstruction->World+Dir*Reach);
                if(ClearEdge(Actual,Via,Space.Get()) && ClearEdge(Via,Goal,Space.Get()))
                {DepthVia=Via;++Depth.Detours;++Part.TravelDetours;Depth.AvoidanceState=TEXT("우회 이동");break;}
            }
        }
        if(DepthVia.IsSet())
        {
            if(FVector::Dist(Start,DepthVia->GetLocation())>1.)
            {
                if(Held)
                {
                    FFactorySeatClearance Space(*Part.Rigid.Get(),Tool.Get(),Part.MeasuredTarget);
                    if(!ClearEdge(Actual,DepthVia.GetValue(),&Space)){DepthVia.Reset();Hold();return EFactoryModuleStep::Running;}
                }
                else if(!ClearEdge(Actual,DepthVia.GetValue(),nullptr)){DepthVia.Reset();Hold();return EFactoryModuleStep::Running;}
                Drive(DepthVia.GetValue(),Held?12.:25.,Dt);
                return EFactoryModuleStep::Running;
            }
            DepthVia.Reset();Depth.AvoidanceState.Empty();
        }
        else if(Obstruction)
        {
            if(DepthHoldStarted<0.)DepthHoldStarted=Clock;
            Hold();Depth.AvoidanceState=TEXT("장애물 제거 대기");Status=Depth.AvoidanceState;
            if(Clock-DepthHoldStarted>6.)return Fail(Status+TEXT(" · ")+GetNameSafe(Obstruction->Surface.Get()));
            return EFactoryModuleStep::Running;
        }
    }
    else {if(DepthHoldStarted>=0.)bHoldingStop=false;DepthHoldStarted=-1.;Depth.AvoidanceState.Empty();}
    if(!Arm->Tracks(Command))return Fail(TEXT("작업 경로가 로봇 링크 도달 범위를 벗어났습니다."));
    if(bLoadVelocityServo)DriveLoadVelocity(Part,LoadedTCP.Inverse()*Command,Dt,(MovingFrontGuide||SectionedGuide)?&GuideTarget:nullptr,
        FineBackHold?FMath::Clamp((NoProgressSeconds-.3)/.65,0.,1.):0.);
    else
    {
        // Ramp the first 16 cm from rest under the finite grip. At a long
        // editor frame the empty-wrist drive otherwise commands a 2 cm step.
        const double ServoSpeed=LoadedSeatTransfer?(Phase==EPhase::Lift?FMath::Min(16.,25.*Elapsed):32.):
            FrontTracking&&!FrontDocking?8.:FMath::Max(2.,BolsterFeed);
        if(TimedCarry || TimedTransfer)Speed=90.;
        else if(bSeatServo && !(Glass && Phase<=EPhase::Traverse))Speed=FMath::Min(Speed,ServoSpeed);
        else if(ContactRetries>0)Speed=FMath::Min(Speed,3.);
        Drive(Command,Speed,Dt,PhaseRate,FeedFrom.IsSet()?&FeedFrom.GetValue():nullptr,FeedTo.IsSet()?&FeedTo.GetValue():nullptr);
    }
    // Intermediate measured path points need continuity. The next guide
    // starts at this same pose and waits for fresh feedback before advancing.
    const bool StopAtGate=Phase==EPhase::Traverse && SeatWaypoint+1==FrontStopBefore;
    const bool PassThrough=!StopAtGate && FollowingGuide && Phase==EPhase::Traverse && SeatWaypoint+1<IngressCount &&
        !RearPane && !FreshWristObstacle && (Part.Rigid->LastContactTimeSeconds<0. || SinceLoadHit>.2);
    const bool Arrived = Close(Actual,Goal,.55,1.) && (PassThrough || Stationary(*Tool.Get(),1.5) || ObservedRest);
    bool Ready = Arrived && (!EmptyStroke || EmptyStrokeFraction>=1.);
    if(FrontDocking)
    {
        // The rail feet move with the measured seat, not the commanded wrist.
        // Keep the existing TCP gate and also settle the load before descent.
        Ready &= FVector::Dist(Part.Measured.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter))<=.15
            && Part.Measured.GetRotation().AngularDistance(GuidedPartGoal.GetRotation())<=FMath::DegreesToRadians(.25)
            && (PassThrough || Stationary(*Part.Rigid.Get(),.3) || ObservedRest);
    }
    if(GuidedPath)
    {
        const double CenterErrorCm=FVector::Distance(Part.Measured.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter));
        const double EndAngleDeg=FMath::RadiansToDegrees(Part.Measured.GetRotation().AngularDistance(GuidedPartGoal.GetRotation()));
        Ready &= (!FollowingGuide || GuideFraction>=1. || (LeadEndpoint && ObservedRest)) && WithinGuide(CenterErrorCm,EndAngleDeg)
            && (PassThrough || Stationary(*Part.Rigid.Get(),.3) || ObservedRest);
        if(PassThrough)
        {
            // Bound motion until the next two 60 Hz samples, even if the next
            // segment immediately changes direction. Retain the tighter
            // separately verified budget in the rear backrest approach.
            const double Horizon=FMath::Max(2.*Dt,.04);
            const double Drift=Horizon*(Part.Rigid->Body->GetPhysicsLinearVelocity().Size()+
                RadiusCm*Part.Rigid->Body->GetPhysicsAngularVelocityInRadians().Size());
            const double LimitCm=PrecisionSeat?.20*GapCm:FrontDocking?DatumBudgetCm:FMath::Max(.15,KnotSpeedCmS*Horizon);
            Ready &= Drift<=LimitCm;
            // Near the rails the next knot can still be a transit target several
            // centimetres above the mounts. Resolve at the measured endpoint
            // against both swept intervals, including the stopping distance.
            const bool TailHandoff=CertifiedTail && FrontTracking && !DetourInVehicle.IsSet() &&
                CenterErrorCm<=.015 && EndAngleDeg<=.025 && Close(Actual,Goal,.05,.05) &&
                FVector::Dist(GuideTarget.TransformPosition(PartCenter),GuidedPartGoal.TransformPosition(PartCenter))+
                    RadiusCm*GuideTarget.GetRotation().AngularDistance(GuidedPartGoal.GetRotation())<=.01;
            if(!Ready && bTimedSeatRoute && ((CertifiedFrontGuide && CanSkipKnot && GuideFraction>=1.) || TailHandoff) &&
               (NoProgressSeconds>.20 || (CurrentSweep && !TailHandoff &&
                    (KnotSpeedCmS>0. || (FreeCarry && CenterErrorCm+Chord(EndAngleDeg)<.25*FrontGap)))) &&
               TransitGapsCm.IsValidIndex(SeatWaypoint+1))
            {
                // Two successive swept corridors meet here. Use the smaller
                // clearance to bound off-path displacement, sensor latency
                // and a complete stop of the gripped seat's outermost point.
                const double V=Drift/Horizon;
                const double Mass=Tool->MassKg+Part.Rigid->MassKg;
                const double Brake=FMath::Min3(80.,40.*SeatAxisLimitN/Mass,
                    3500.*SeatTorqueLimitNm/(Mass*RadiusCm));
                const double LoadOffsetCm=CenterErrorCm+Chord(EndAngleDeg);
                const double Reserve=.65*FMath::Min(TransitGapsCm[SeatWaypoint],TransitGapsCm[SeatWaypoint+1]);
                const double BrakeTravel=Drift+V*V/(2.*Brake);
                if(LoadOffsetCm+BrakeTravel<Reserve)
                {
                    const FTransform Next=SeatTarget(SeatWaypoint+1);
                    const FSeatRouteSpan Span(GuidedPartGoal,Next,Part.Measured,PartCenter,RadiusCm);
                    const double Fraction=FMath::Min(1.,FMath::Max(.3,TailHandoff?BrakeTravel:Drift)/FMath::Max(.01,Span.Length));
                    const FTransform Join=BlendAtCenter(GuidedPartGoal,Next,PartCenter,Fraction);
                    Ready=true;
                    if(TailHandoff)
                    {
                        FFactorySeatClearance Scene(*Part.Rigid.Get(),Tool.Get(),Part.MeasuredTarget);
                        Ready=Scene.HasTransitGap(Part.Measured,Join,PartCenter,Reserve,Obstacle);
                    }
                    Arm->SetTrackingLeg(101+SeatWaypoint);
                    for(double Sample:{0.,.5,1.})
                    {
                        if(!Ready)break;
                        const FTransform Check=BlendAtCenter(Part.Measured,Join,PartCenter,Sample);
                        if(!Arm->LoadPathClear(LoadedTCP*Check,Tool.Get(),Obstacle,Part.Rigid.Get(),&Check))
                        {Ready=false;break;}
                    }
                    Arm->SetTrackingLeg(100+SeatWaypoint);
                    if(Ready)UE_LOG(LogTemp,Display,TEXT("SEAT_CONTINUOUS_JOIN part=%s waypoint=%d error_mm=%.2f reserve_mm=%.2f braking_mm=%.2f rail_approach=%d"),
                        *PartId,SeatWaypoint,10.*LoadOffsetCm,10.*Reserve,10.*BrakeTravel,TailHandoff);
                }
            }
        }
    }
    if (PrecisionBolster)
        Ready &= BracketAligned && FMath::Abs(AxialCm-(Phase==EPhase::Upright?BolsterLeadCm:0.))<=.05
            && Stationary(*Part.Rigid.Get(),.3) && Part.Rigid->Body->GetPhysicsAngularVelocityInDegrees().Size()<=.3;
    if(BolsterDockServo)
    {
        // The following backrest needs a 0.30 mm passage. The previous
        // 0.50 mm axial window let the side bracket bolt 0.45 mm too low.
        // Reserve half the passage for the incoming part. Bound displacement
        // at every point of the installed bolster, including its upper edge.
        Ready &= CenterDelta.Size()+Chord(AttitudeDeg)<=.015;
    }
    const double RailFitMm=FMath::Min(Part.Settings.PositionMm,FFactorySeatDatumInspection::LimitMm);
    const bool ObservedRailFit=ObservedRest && Datums.Count==4 && Datums.Passed() &&
        Datums.Points[Datums.Worst].ErrorMm()+10.*RailDwell.UnobservedCm<=RailFitMm;
    const bool AtMountPlane=Phase==EPhase::Upright || (GuideFraction>=1. && Part.ErrorMm<=1.5) || SupportingFoot!=INDEX_NONE;
    if(RailServo && AtMountPlane && Datums.Count==4 && Datums.Passed() && !FreshWristObstacle && Arrived)
    {
        // Close the last alignment loop on the four measured interfaces. Their
        // lever arms and the station gauge define fit at the receiver.
        const double FitMm=FMath::Min(Part.Settings.PositionMm,FFactorySeatDatumInspection::LimitMm);
        if(Datums.Points[Datums.Worst].ErrorMm()<=.9*FitMm &&
            Close(Part.Measured,Part.MeasuredTarget,FitMm*.1,Part.Settings.AngleDeg) &&
            Part.Rigid->InCaptureRegion(FTransform::Identity,Part.MountInVehicle*Vehicle.VisualPose(),FitMm*.1,Part.Settings.AngleDeg) &&
            ((Stationary(*Part.Rigid.Get(),.3) && Stationary(*Tool.Get(),.5)) || ObservedRailFit) &&
            (!Part.FoldingSeat.IsValid() || Part.FoldingSeat->AlignedToJig(Part)))
            Ready=true;
    }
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
        if(SupportingFoot!=INDEX_NONE || CushionSupported)
            Ready=(Stationary(*Part.Rigid.Get(),.3) && Stationary(*Tool.Get(),.5)) || ObservedRailFit;
        if(CushionSeating)Ready &= CushionSupported;
        const bool Fit = Part.ErrorMm <= Part.Settings.PositionMm && Close(Part.Measured,Target,Part.Settings.PositionMm*.1,Part.Settings.AngleDeg)
            && Part.Rigid->InCaptureRegion(FTransform::Identity,Part.MountInVehicle*Vehicle.VisualPose(),Part.Settings.PositionMm*.1,Part.Settings.AngleDeg);
        Ready &= Fit && Part.SpeedMps <= .01;
        if(Phase>=EPhase::Retain)
        {
            const bool OutOfFit=!Fit || (Datums.bValid && Datums.Count>0 && !Datums.Passed());
            // Time consecutive failed observations, not time since the arm
            // started retreating. Every invalid observation resets the good dwell.
            const bool Consecutive=OutOfFit && MountDeviationSeconds>0.;
            MountDeviationSeconds=OutOfFit?MountDeviationSeconds+Dt:0.;
            if(Consecutive && MountDeviationSeconds>.4)
                return Fail(!Fit?FString(TEXT("해제 후 장착 자세 이탈")):Datums.Failure());
        }
        if(Datums.Count>0)
        {
            if(!Datums.bValid)return Fail(Datums.Failure());
            Ready &= Datums.Passed();
            if(Datums.Count==2)
                CushionAnchorErrorMm=FVector2D(Datums.Points[0].SensedMm,Datums.Points[1].SensedMm);
            if(Datums.Count==4&&Ready&&Stable+Dt>=(Phase==EPhase::Retain?.5:.20))
                UE_LOG(LogTemp,Display,TEXT("MODULE_FRONT_RAIL_FIT part=%s stage=%d feet=4 worst_set=%d worst_mm=%.4f support_set=%d"),
                    *PartId,int32(Phase),Datums.Points[Datums.Worst].RigidSet,Datums.Points[Datums.Worst].ErrorMm(),SupportingFoot);
        }
    }
    Stable = Ready ? Stable+Dt : 0.;
    if (Stable < (PassThrough?Dt:Phase==EPhase::Retain?.5:.20)) return EFactoryModuleStep::Running;
    // Continue sensing, grip forces, PID and collision checks at the gate.
    // Only the transition to the next swept segment is reserved.
    if(StopAtGate)
    {
        if(!bFrontWaiting)UE_LOG(LogTemp,Display,TEXT("FRONT_PAIR_WAIT part=%s before=%d"),*PartId,FrontStopBefore);
        bFrontWaiting=true;RouteFeedCmS=0.;Elapsed=NoProgressSeconds=0.;
        return EFactoryModuleStep::Running;
    }
    if(bFrontWaiting)
    {
        bFrontWaiting=false;
        UE_LOG(LogTemp,Display,TEXT("FRONT_PAIR_RELEASE part=%s after=%d"),*PartId,SeatWaypoint);
    }
    if(ObservedRest && (LeadEndpoint||ObservedRailFit) && !Stationary(*Part.Rigid.Get(),.3))
        UE_LOG(LogTemp,Display,TEXT("SEAT_MEASURED_DWELL part=%s stage=%d waypoint=%d window_s=%.3f edge_mm_s=%.3f substep_mm=%.3f"),
            *PartId,int32(Phase),SeatWaypoint,RailDwell.Duration,10.*RailDwell.ObservedEdgeCmS,10.*RailDwell.UnobservedCm);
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
    if(PrecisionBolster && Phase==EPhase::Upright)BolsterDescentHeightCm=FMath::Max(0.,BolsterLeadCm);
    if (Phase == EPhase::Capture)
    {
        if (!FMath::IsFinite(CapacityN) || CapacityN <= 0) return Fail(TEXT("툴의 파지 유지력 없음"));
        Part.Grip = AFactoryPhysicsBody::Connect(Owner,Part.Rigid->Body,Tool->Body,Actual,CapacityN,CapacityN*.20);
        if (!IsValid(Part.Grip)) return Fail(TEXT("물리 파지 구속 생성 실패"));
        ToolInPart = Actual.GetRelativeTransform(Part.Rigid->VisualPose());
        if(SeatSet)Reference=Actual;
        if(Glass)
        {
            Supply=Part.Rigid->VisualPose();
            Reference=Actual;
            Drive(Actual,0.,Dt);
            const FVector Weight=FVector::UpVector*Part.Rigid->MassKg*FMath::Abs(Owner->GetWorld()->GetGravityZ());
            Tool->Body->AddForceAtLocation(Weight,Part.Rigid->Body->GetCenterOfMass());
        }
        else if(TracksRigidSeat(PartId))
        {
            // Transfer the stationary load from its nest to the measured pad
            // in this physics step, before the next controller sample.
            Reference=Actual;
            Drive(Actual,0.,Dt);
            CounterbalanceAtWrist(FMath::Abs(Owner->GetWorld()->GetGravityZ()));
        }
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
    if (Phase==EPhase::Retreat && (PlanSeatLinks(PartId)?RetreatWaypoint+1<ExitInVehicle.Num():RearPiece && RetreatWaypoint<2))
    {
        ++RetreatWaypoint;
        bEmptyStrokeStarted=false;
        EmptyStrokeFraction=0.;
        Elapsed=Stable=NoProgressSeconds=0;
        BestGoalDistanceCm=TNumericLimits<double>::Max();
        return EFactoryModuleStep::Running;
    }
    if (Phase==EPhase::Retreat)
    {
        // Exit the aperture on the measured retreat first, then ascend in
        // place. Rail release requires an actually parked wrist on the last job.
        if(HomeWaypoints.IsEmpty())return Fail(TEXT("계획된 빈팔 원위치 경로 누락"));
        HomeIndex=0;ParkPose=HomeWaypoints[0];
    }
    if(Phase==EPhase::Park)
    {
        if(!Close(Actual,ParkPose,.55,.5) || !Stationary(*Tool.Get(),.5))return EFactoryModuleStep::Running;
        if(HomeIndex+1<HomeWaypoints.Num())
        {
            ParkPose=HomeWaypoints[++HomeIndex];Next(EPhase::Park);return EFactoryModuleStep::Running;
        }
        Part.bHomeConfirmed=Close(Actual,Arm->Home(),.55,.5);
        if(!Part.bHomeConfirmed)return Fail(TEXT("빈팔 원위치 측정 불일치"));
    }
    if(Phase==EPhase::Entry && GlassTransferIndex+1<GlassTransferInVehicle.Num())
    {
        ++GlassTransferIndex;
        Next(EPhase::Entry);
        return EFactoryModuleStep::Running;
    }
    if (!Glass && Phase==EPhase::Entry) SeatWaypoint=RearPiece?0:1;
    if(Phase==EPhase::Traverse && DetourInVehicle.IsSet())
    {
        MeasuredGuideStartInVehicle=DetourInVehicle;DetourInVehicle.Reset();
        TransitGapsCm[SeatWaypoint]=DetourExitGapCm;LastReplanClock=Clock;
        MeasuredSeatQuarter=0;LastSeatQuarterSeconds=0.;GuideFraction=RouteFeedCmS=Elapsed=Stable=NoProgressSeconds=0.;
        BestGoalDistanceCm=TNumericLimits<double>::Max();return EFactoryModuleStep::Running;
    }
    if (Phase==EPhase::Traverse && ((!Glass && SeatWaypoint+1<IngressCount) || (RearPane && SeatWaypoint+1<RearPaneApproach.Num())))
    {
        // A compliant correction belongs to this span. Return to the timed
        // travel drive on the next certified transfer after the load catches up.
        if(CertifiedFrontGuide && bTimedSeatRoute && bLoadVelocityServo)SetLoadVelocityServo(false);
        ++SeatWaypoint;
        MeasuredSeatQuarter=0;LastSeatQuarterSeconds=0.;
        ReplansAtKnot=0;
        GuideFraction=0.;
        RouteFeedCmS=FMath::Min(KnotSpeedCmS,Part.Rigid->Body->GetPhysicsLinearVelocity().Size()+
            RadiusCm*Part.Rigid->Body->GetPhysicsAngularVelocityInRadians().Size());
        Elapsed=Stable=0;
        BestGoalDistanceCm=TNumericLimits<double>::Max();
        NoProgressSeconds=0;
        UE_LOG(LogTemp,Display,TEXT("MODULE_STATION_WAYPOINT %s index=%d"),*Part.Id,SeatWaypoint);
        return EFactoryModuleStep::Running;
    }
    GuideFraction=0.;
    Next(static_cast<EPhase>(static_cast<uint8>(Phase)+1));
    return Phase==EPhase::Done && !Part.FoldingSeat.IsValid() ? EFactoryModuleStep::Complete : EFactoryModuleStep::Running;
}

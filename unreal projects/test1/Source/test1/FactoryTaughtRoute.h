#pragma once

#include "RobotMotionTrajectory.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"

// Development baking is explicit. Production only reads shipped route data.
namespace FactoryTaughtRoute
{
    inline FString Filename(const FString& Directory, const FString& Id)
    {
        return Directory / (FPaths::MakeValidFileName(Id) + TEXT(".route"));
    }

    inline void Bake(const FString& Id, const FRobotMotionRequest& R)
    {
        if (Id.IsEmpty() || !FParse::Param(FCommandLine::Get(),TEXT("FactoryBakeRoutes"))) return;
        const FString Dir=FPaths::ProjectSavedDir()/TEXT("BakedFactoryRoutes");
        if (!IFileManager::Get().MakeDirectory(*Dir,true)) return;
        TArray<uint8> Bytes;
        FMemoryWriter Out(Bytes);
        uint32 Version=1;
        FTransform Base=R.Base, Goal=R.Goal, Start=R.From;
        double Speed=R.LinearPeakSpeedCmPerSecond, Duration=R.Trial.Duration;
        bool Linear=R.bLinear;
        int32 Count=R.Trial.Samples.Num();
        Out << Version << Base << Goal << Start << Linear << Speed << Duration << Count;
        for (const auto& Pose:R.Trial.Samples)
            for (double Angle:Pose) Out << Angle;
        if (!Out.IsError()) FFileHelper::SaveArrayToFile(Bytes,*Filename(Dir,Id));
    }

    // Keep the recorded branch and interior joint waypoints. A straight stroke
    // also needs its intermediate poses fitted to the measured line. The caller
    // submits the fitted edges for live geometry and speed checks before use.
    inline bool FitToMeasurement(FRobotMotionTrajectory& Trial,const FRobotMotionRequest& R,
        const TArray<FRobotJointDefinition>& Joints,const FTransform& Tool)
    {
        if(Trial.Samples.Num()<2 || R.Start.Num()!=6 || Joints.Num()!=6)return false;
        constexpr double MaxJointCorrection=5.*PI/180.;
        if(Trial.Samples[0].Num()!=6)return false;
        for(int32 J=0;J<6;++J)
            if(FMath::Abs(R.Start[J]-Trial.Samples[0][J])>MaxJointCorrection)return false;

        Trial.StartTCP=R.From;Trial.GoalTCP=R.Goal;Trial.Samples[0]=R.Start;
        FRobotIKSettings IK;IK.MaxRestarts=0;IK.MaxIterations=100;IK.PositionToleranceCm=.005;IK.OrientationToleranceRadians=.0001;
        const int32 Last=Trial.Samples.Num()-1;
        for(int32 I=Trial.bLinear?1:Last;I<=Last;++I)
        {
            const auto& Recorded=Trial.Samples[I];
            if(Recorded.Num()!=6)return false;
            FTransform Target=R.Goal;
            if(Trial.bLinear)Target.Blend(R.From,R.Goal,double(I)/Last);
            auto Sol=FRobotKinematics::SolveInverseKinematics(Joints,Tool,Target.GetRelativeTransform(R.Base),Recorded,IK);
            if(!Sol.IsSuccess())return false;
            for(int32 J=0;J<6;++J)
                if(!FRobotMotionPlanner::ClosestEquivalent(Joints[J],Recorded[J],Sol.JointRadians[J]) ||
                    FMath::Abs(Sol.JointRadians[J]-Recorded[J])>MaxJointCorrection)return false;
            Trial.Samples[I]=MoveTemp(Sol.JointRadians);
        }
        return true;
    }

    inline bool Load(const FString& Id, FRobotMotionRequest& R, const TArray<FRobotJointDefinition>& Joints,
        const FTransform& Tool,
        TArray<double>* ApproachPosture=nullptr,bool FromHome=false)
    {
        if (Id.IsEmpty() || FParse::Param(FCommandLine::Get(),TEXT("FactoryBakeRoutes"))) return false;
        TArray<uint8> Bytes;
        const FString Path=Filename(FPaths::ProjectContentDir()/TEXT("DigitalTwin/Routes"),Id);
        if (!FFileHelper::LoadFileToArray(Bytes,*Path) || Bytes.Num()>512*1024) return false;
        FMemoryReader In(Bytes);
        uint32 Version=0; FTransform Base,Goal,Start; bool Linear=false;
        double Speed=0,Duration=0; int32 Count=0;
        In << Version << Base << Goal << Start << Linear << Speed << Duration << Count;
        if(FromHome && !In.IsError())
        {
            UE_LOG(LogTemp,Display,TEXT("PRESET_HOME_MEASUREMENT route=%s start_cm=%.4f start_deg=%.4f goal_cm=%.4f goal_deg=%.4f"),
                *Id,FVector::Dist(Start.GetLocation(),R.From.GetLocation()),FMath::RadiansToDegrees(Start.GetRotation().AngularDistance(R.From.GetRotation())),
                FVector::Dist(Goal.GetLocation(),R.Goal.GetLocation()),FMath::RadiansToDegrees(Goal.GetRotation().AngularDistance(R.Goal.GetRotation())));
        }
        auto Near=[](const FTransform& A,const FTransform& B,double Cm=.08,double Degrees=.1)
        {
            return A.IsValid() && FVector::Dist(A.GetLocation(),B.GetLocation())<=Cm
                && A.GetRotation().AngularDistance(B.GetRotation())<=FMath::DegreesToRadians(Degrees);
        };
        if (In.IsError() || Version!=1 || Count<2 || Count>10000 || Joints.Num()!=6 || R.Start.Num()!=6 ||
            In.TotalSize()-In.Tell()!=int64(Count)*6*sizeof(double) || !Base.Equals(R.Base,.0001) ||
            !Near(Goal,R.Goal,1.5,2.) || Linear!=R.bLinear || !FMath::IsFinite(Duration) ||
            Duration<=0 || !FMath::IsFinite(Speed) || Speed<=0.) return false;
        const bool WithinStartWindow=Near(Start,R.From,1.5,2.);
        if(!WithinStartWindow && !ApproachPosture)return false;
        FRobotMotionTrajectory Trial;
        Trial.Samples.SetNum(Count); Trial.StartTCP=R.From; Trial.GoalTCP=R.Goal; Trial.bLinear=Linear;
        for (auto& Pose:Trial.Samples)
        {
            Pose.SetNum(6);
            for (int J=0;J<6;++J)
            {
                In << Pose[J];
                if (!FMath::IsFinite(Pose[J]) || Pose[J]<Joints[J].MinRadians-1.e-7 || Pose[J]>Joints[J].MaxRadians+1.e-7) return false;
            }
        }
        // A changed start invalidates the path but its final redundant-arm posture
        // remains an IK seed for the same registered base, target, and tool motion.
        if(ApproachPosture)*ApproachPosture=Trial.Samples.Last();
        if(!WithinStartWindow)return false;
        bool Exact=Near(Goal,R.Goal) && Near(Start,R.From);
        for(int32 J=0;J<6;++J)
            Exact &= FMath::Abs(Trial.Samples[0][J]-R.Start[J])<=FMath::DegreesToRadians(FromHome?.5:.15);
        if(!Exact)
        {
            if(!FitToMeasurement(Trial,R,Joints,Tool))return false;
            R.bRecheckingTaughtRoute=true;
            UE_LOG(LogTemp,Display,TEXT("FACTORY_PRESET_FITTED route=%s start_mm=%.2f goal_mm=%.2f"),
                *Id,10.*FVector::Dist(Start.GetLocation(),R.From.GetLocation()),10.*FVector::Dist(Goal.GetLocation(),R.Goal.GetLocation()));
        }
        if(Linear && !FMath::IsNearlyEqual(Speed,R.LinearPeakSpeedCmPerSecond))
        {
            // Recheck the retimed path from the actual joints before admitting it.
            Trial.Samples[0]=R.Start;
            R.bRecheckingTaughtRoute=true;
        }
        Trial.SetDuration(Joints,Linear?R.LinearPeakSpeedCmPerSecond:10.);
        if(!R.bRecheckingTaughtRoute || R.bMonitorFastTransit)Trial.Duration=FMath::Max(Trial.Duration,Duration);
        R.Trial=MoveTemp(Trial);
        return true;
    }
}

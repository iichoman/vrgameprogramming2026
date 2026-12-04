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

    inline bool Load(const FString& Id, FRobotMotionRequest& R, const TArray<FRobotJointDefinition>& Joints)
    {
        if (Id.IsEmpty() || FParse::Param(FCommandLine::Get(),TEXT("FactoryBakeRoutes"))) return false;
        TArray<uint8> Bytes;
        const FString Path=Filename(FPaths::ProjectContentDir()/TEXT("DigitalTwin/Routes"),Id);
        if (!FFileHelper::LoadFileToArray(Bytes,*Path) || Bytes.Num()>512*1024) return false;
        FMemoryReader In(Bytes);
        uint32 Version=0; FTransform Base,Goal,Start; bool Linear=false;
        double Speed=0,Duration=0; int32 Count=0;
        In << Version << Base << Goal << Start << Linear << Speed << Duration << Count;
        auto Near=[](const FTransform& A,const FTransform& B)
        {
            return A.IsValid() && FVector::Dist(A.GetLocation(),B.GetLocation())<=.08
                && A.GetRotation().AngularDistance(B.GetRotation())<=FMath::DegreesToRadians(.1);
        };
        if (In.IsError() || Version!=1 || Count<2 || Count>10000 || Joints.Num()!=6 || R.Start.Num()!=6 ||
            In.TotalSize()-In.Tell()!=int64(Count)*6*sizeof(double) || !Base.Equals(R.Base,.0001) ||
            !Near(Start,R.From) || !Near(Goal,R.Goal) || Linear!=R.bLinear || !FMath::IsFinite(Duration) ||
            Duration<=0 || !FMath::IsNearlyEqual(Speed,R.LinearPeakSpeedCmPerSecond)) return false;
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
        for (int J=0;J<6;++J)
            if (FMath::Abs(Trial.Samples[0][J]-R.Start[J])>FMath::DegreesToRadians(.15)) return false;
        Trial.SetDuration(Joints);
        Trial.Duration=FMath::Max(Trial.Duration,Duration);
        R.Trial=MoveTemp(Trial);
        return true;
    }
}

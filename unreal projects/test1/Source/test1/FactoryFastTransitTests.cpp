#include "RobotMotionTrajectory.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/MemoryReader.h"

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFactoryFastTransitTests,"DigitalTwin.Assembly.FastTransit",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFactoryFastTransitTests::RunTest(const FString&)
{
    const FFactoryTransportGrip Vacuum{.16,.16,600.,.75,true};
    const FFactoryTransportGrip Jaw{.12,.10,1200.,.65,false};
    const FVector Side(0.,0.,200.);
    TestTrue(TEXT("wheel clamp force is shared, not quadrupled"),
        FMath::IsNearlyEqual(Jaw.Use(Side,FVector::ZeroVector),200./(1200.*.65)));
    TestTrue(TEXT("off-centre door loads the outer pad more"),Vacuum.Use(Side,FVector(40.,0.,0.))>Vacuum.Use(Side,FVector::ZeroVector));
    TestTrue(TEXT("torque capacity reflects the pad footprint"),Vacuum.TorqueLimitNm()>90. && Vacuum.TorqueLimitNm()<100.);
    auto Leak=Vacuum;Leak.NormalN=20.;
    TestTrue(TEXT("vacuum loss cannot approve a cruise move"),Leak.Use(Side,FVector::ZeroVector)>1.);

    TArray<uint8> Bytes;
    const FString Filename=FPaths::ProjectContentDir()/TEXT("DigitalTwin/Routes/default_door_second_door_rr_part_door_rr_3_0.route");
    if(!TestTrue(TEXT("shipped rear right door transfer is readable"),FFileHelper::LoadFileToArray(Bytes,*Filename)))return false;
    FMemoryReader Input(Bytes);uint32 Version=0;FTransform Base,Goal,Start;bool Linear=false;
    double RecordedSpeed=0.,RecordedDuration=0.;int32 Count=0;
    Input<<Version<<Base<<Goal<<Start<<Linear<<RecordedSpeed<<RecordedDuration<<Count;
    if(!TestTrue(TEXT("production transfer has one free joint edge"),
        !Input.IsError() && Version==1 && Count==2 && !Linear && Input.TotalSize()-Input.Tell()==Count*6*int64(sizeof(double))))return false;
    FRobotMotionTrajectory Move;Move.StartTCP=Start;Move.GoalTCP=Goal;
    for(int32 I=0;I<Count;++I)
    {
        auto& Pose=Move.Samples.AddDefaulted_GetRef();Pose.SetNum(6);
        for(double& Angle:Pose)Input<<Angle;
    }
    TArray<FRobotJointDefinition> Joints;Joints.SetNum(6);
    Move.SetDuration(Joints);
    const double Normal=Move.Duration;
    TestTrue(TEXT("calibration-limited cruise shortens the same edge"),Move.SetCruiseDuration(Joints) && Move.Duration<Normal);
    TArray<double> Pose,Rate,PreviousRate;
    const double Dt=Move.Duration/240.;
    bool WithinLimits=true;
    for(int32 I=0;I<=240;++I)
    {
        Move.Reference(I*Dt,Pose,Rate);
        for(int32 J=0;J<6;++J)
        {
            WithinLimits&=FMath::Abs(Rate[J])<=Joints[J].MaxVelocityRadians+1.e-7;
            if(I)WithinLimits&=FMath::Abs(Rate[J]-PreviousRate[J])/Dt<=Joints[J].MaxAccelerationRadians+1.e-6;
            WithinLimits&=Pose[J]>=FMath::Min(Move.Samples[0][J],Move.Samples[1][J])-1.e-9 &&
                          Pose[J]<=FMath::Max(Move.Samples[0][J],Move.Samples[1][J])+1.e-9;
        }
        PreviousRate=Rate;
    }
    TestTrue(TEXT("all references stay on the edge and within calibrated rates"),WithinLimits);
    TestTrue(TEXT("arrives at the recorded joints at rest"),Rate.ContainsByPredicate([](double V){return FMath::Abs(V)>1.e-8;})==false);
    for(int32 J=0;J<6;++J)TestTrue(TEXT("endpoint retained"),FMath::IsNearlyEqual(Pose[J],Move.Samples.Last()[J],1.e-9));
    FFactoryTransportLoad Load;Load.Grip=Vacuum;Load.MassKg=1.;Load.GravityMps2=FVector(0,0,-9.81);
    TestTrue(TEXT("adequate contact footprint admits a light load"),Move.CruiseGripUse(Joints,FTransform::Identity,Base,Load,1.)<1.);
    Load.MassKg=200.;
    TestTrue(TEXT("overweight payload fails contact admission"),Move.CruiseGripUse(Joints,FTransform::Identity,Base,Load,1.)>1.);
    Move.bLinear=true;TestFalse(TEXT("precision insertion never receives cruise timing"),Move.SetCruiseDuration(Joints));
    AddInfo(FString::Printf(TEXT("Shipped RR door edge with test joint ratings: normal %.3fs, cruise %.3fs."),Normal,Move.Duration));
    return true;
}
#endif

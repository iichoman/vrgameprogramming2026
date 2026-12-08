#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "FactoryPhysicsBody.h"
#include "FactoryWristCamera.h"
#include "RobotArm.h"
#include "Engine/World.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFactoryWristCameraTest,"DigitalTwin.Assembly.WristDepthCamera",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFactoryWristCameraTest::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(true)
        .CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false);
    UWorld* World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto* Left=World->SpawnActor<ARobotArm>()->WristCamera.Get();
    auto* Right=World->SpawnActor<ARobotArm>()->WristCamera.Get();
    Left->SetMount(FTransform(FVector(-140,-35,65)));
    Right->SetMount(FTransform(FRotator(0,180,0),FVector(140,40,80)));
    const FVector Nominal(0,0,50);
    auto* Part=World->SpawnActor<AFactoryPhysicsBody>();Part->PartId=TEXT("survey_target");
    const FTransform Shifted(FRotator(5,19,-3),Nominal+FVector(2.,-4.,3.));
    Part->ConfigureBox(Shifted,FVector(15,20,14),10.,false);
    auto Expose=[&](UFactoryWristCamera* Cam,const FString& Id,double Start)
    {
        FFactoryWristReading R;
        for(int I=0;I<32&&!R.Valid();++I)Cam->Observe(*Part,Nominal,FTransform::Identity,Id,Start+.06*I,R);
        return R;
    };
    const auto A=Expose(Left,TEXT("left"),0.),B=Expose(Right,TEXT("right"),0.);
    TestTrue(TEXT("both wrist cameras recover the shifted and rotated workpiece"),
        A.Valid()&&B.Valid()&&A.ObjectWorld.Equals(Shifted,.04)&&B.ObjectWorld.Equals(Shifted,.04));
    TestTrue(TEXT("measurements use separate optical frames"),A.CameraId!=B.CameraId&&
        FVector::Dist(A.CameraWorld.GetLocation(),B.CameraWorld.GetLocation())>200.&&
        FVector::Dist(A.CentreInCameraCm,B.CentreInCameraCm)>1.);
    auto* Screen=World->SpawnActor<AFactoryPhysicsBody>();Screen->PartId=TEXT("opaque_screen");
    Screen->ConfigureBox(FTransform(FVector(-65,0,65)),FVector(4,90,90),10.,false);
    const auto Hidden=Expose(Left,TEXT("left"),3.),Other=Expose(Right,TEXT("right"),3.);
    TestTrue(TEXT("only the blocked camera loses the target"),!Hidden.Valid()&&Hidden.Reason.Contains(TEXT("opaque_screen"))&&Other.Valid());
    for(int I=0;I<5;++I)Left->ScanTravel(Nominal,5.+I*.11,nullptr,nullptr,false);
    const auto* Hit=Left->InTravelCorridor(Left->DepthOrigin,Nominal,12.,Part);
    TestTrue(TEXT("travel depth locates the intervening physical screen"),Hit && Hit->Surface.IsValid() && Hit->Surface->GetOwner()==Screen);
    Screen->SetActorEnableCollision(false);
    Left->ScanTravel(Nominal,5.7,nullptr,nullptr,false);
    TestNull(TEXT("removing the screen clears the next exposure"),Left->InTravelCorridor(Left->DepthOrigin,Nominal,12.,Part));
    Right->MaxRangeCm=30.;
    TestFalse(TEXT("out-of-range depth never authorizes a pose"),Expose(Right,TEXT("right"),6.).Valid());
    World->DestroyWorld(false);
    return true;
}
#endif

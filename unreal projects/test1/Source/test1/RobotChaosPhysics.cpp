#include "RobotChaosPhysics.h"
#include "RobotArm.h"
#include "FactoryPhysicsBody.h"
#include "FactoryCollisionShape.h"
#include "Components/BoxComponent.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "Chaos/ChaosConstraintSettings.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"

URobotChaosPhysics::URobotChaosPhysics()
{PrimaryComponentTick.bCanEverTick=true;PrimaryComponentTick.TickGroup=TG_PrePhysics;}
void URobotChaosPhysics::Clear()
{
    bActive=false;Payload.Reset();PayloadMassKg=0;CalibratedPairs.Reset();
    for(auto J:Joints)if(IsValid(J)){J->BreakConstraint();J->DestroyComponent();}Joints.Reset();
    for(auto B:Links)if(IsValid(B))B->Destroy();Links.Reset();
    if(IsValid(Base))Base->Destroy();Base=nullptr;
}
bool URobotChaosPhysics::Build(ARobotArm* Robot,const TArray<TObjectPtr<USceneComponent>>& Nodes)
{
    Clear();Arm=Robot;if(!Robot||Nodes.Num()!=6||Robot->LinkMassKg.Num()!=6)return false;
    if(!FMath::IsFinite(PositionGain)||PositionGain<=0||!FMath::IsFinite(VelocityGain)||VelocityGain<0
        ||!FMath::IsFinite(IntegralGain)||IntegralGain<0||!FMath::IsFinite(Robot->TorqueLimitScale)||Robot->TorqueLimitScale<=0
        ||Robot->JointDriveLimitNm.Num()!=6)return false;
    for(int I=0;I<6;++I)if(!Nodes[I]||!FMath::IsFinite(Robot->LinkMassKg[I])||Robot->LinkMassKg[I]<=0
        ||!FMath::IsFinite(Robot->JointDriveLimitNm[I])||Robot->JointDriveLimitNm[I]<=0)return false;
    auto Spawn=[&](){FActorSpawnParameters P;P.Owner=Robot;P.ObjectFlags|=RF_Transient;
        P.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        return GetWorld()->SpawnActor<AFactoryPhysicsBody>(P);};
    Base=Spawn();if(!Base)return false;
    FBox BaseBounds(ForceInit);
    for(const auto& Binding:Robot->MeshBindings)if(Binding.JointIndex<0&&Binding.Mesh)
        BaseBounds+=Binding.Mesh->GetBoundingBox().TransformBy(Binding.RelativePoseCm.ToMatrixWithScale());
    if(!BaseBounds.IsValid){Clear();return false;}
    Base->PartId=Robot->GetName()+TEXT("/base");
    Base->ConfigureBox(FTransform(BaseBounds.GetCenter())*Robot->GetActorTransform(),BaseBounds.GetExtent(),100,false);
    if(!CastChecked<UFactoryCollisionShape>(Base->Body)->UseComponentHulls(Robot->GetRootComponent(),BaseBounds))
    {Clear();return false;}
    for(int I=0;I<6;++I)
    {
        // Each link only uses its bound meshes, not all downstream child links.
        FBox Bounds(ForceInit);
        for(const auto& Binding:Robot->MeshBindings)if(Binding.JointIndex==I&&Binding.Mesh)
            Bounds+=Binding.Mesh->GetBoundingBox().TransformBy(Binding.RelativePoseCm.ToMatrixWithScale());
        if(!Bounds.IsValid){Clear();return false;}
        auto* B=Spawn();if(!B){Clear();return false;}
        B->PartId=FString::Printf(TEXT("%s/link_%d"),*Robot->GetName(),I);
        B->ShapeInVisual=FTransform(Bounds.GetCenter());
        B->ConfigureBox(B->ShapeInVisual*Nodes[I]->GetComponentTransform(),Bounds.GetExtent(),Robot->LinkMassKg[I],false);
        if(!CastChecked<UFactoryCollisionShape>(B->Body)->UseComponentHulls(Nodes[I],Bounds))
        {B->Destroy();Clear();return false;}
        B->Body->SetMassOverrideInKg(NAME_None,Robot->LinkMassKg[I],true);
        // Loaded six-link chains need tighter constraint convergence than loose
        // props. Improve the iterative solve; do not use projection/pose snaps.
        B->Body->BodyInstance.SetPositionSolverIterationCount(32);
        B->Body->BodyInstance.SetVelocitySolverIterationCount(8);

        B->Visual=Nodes[I];B->Body->SetCollisionObjectType(ECC_GameTraceChannel1);
        if(I>0)B->PrimaryActorTick.AddPrerequisite(Links[I-1],Links[I-1]->PrimaryActorTick);
        Links.Add(B);
    }
    for(int I=0;I<Links.Num();++I)
    {
        auto* B=Links[I].Get();
        B->EnableDynamics(true);
        if(Robot->LinkCOMCm.IsValidIndex(I))
        {
            // UE COMNudge is relative to the cooked mass center. A compound
            // mesh hull does not generally have the AABB center as its COM.
            const FVector CookedCenter=B->Body->GetComponentTransform().InverseTransformPosition(B->Body->GetCenterOfMass());
            const FVector Desired=Robot->LinkCOMCm[I]-B->ShapeInVisual.GetLocation();
            B->Body->SetCenterOfMass(Desired-CookedCenter);
        }
    }
    for(int I=0;I<6;++I)
    {
        auto* Parent=I?Links[I-1].Get():Base.Get();auto* Child=Links[I].Get();
        const auto Zero=Robot->Joints[I].HomeLocalCm*(I?Links[I-1]->VisualPose():Robot->GetActorTransform());
        const FVector Axis=Zero.TransformVectorNoScale(Robot->Joints[I].AxisLocal).GetSafeNormal();
        const FQuat Basis=FRotationMatrix::MakeFromX(Axis).ToQuat();
        const double Mid=(Robot->Joints[I].MinimumDegrees+Robot->Joints[I].MaximumDegrees)*.5;
        const double Half=(Robot->Joints[I].MaximumDegrees-Robot->Joints[I].MinimumDegrees)*.5;
        const auto Anchor=FTransform(Basis,Zero.GetLocation());
        // UE ConstraintInstance uses body/frame 1 as child, 2 as parent;
        // Chaos swaps these into solver parent/child order. Respect that order
        // for both relative-angle targets and angular velocity feed-forward.
        auto* J=AFactoryPhysicsBody::Connect(Robot,Child->Body,Parent->Body,Anchor);
        J->SetAngularTwistLimit(Half<179.9?ACM_Limited:ACM_Free,FMath::Min(Half,179.9));
        FTransform PFrame(Basis*FQuat(FVector::ForwardVector,FMath::DegreesToRadians(Mid)),Zero.GetLocation());
        FTransform CFrame(Basis*FQuat(FVector::ForwardVector,Robot->GetAnglesRadians()[I]),Zero.GetLocation());
        J->SetConstraintReferenceFrame(EConstraintFrame::Frame1,CFrame.GetRelativeTransform(Child->Body->GetComponentTransform()));
        J->SetConstraintReferenceFrame(EConstraintFrame::Frame2,PFrame.GetRelativeTransform(Parent->Body->GetComponentTransform()));
        J->SetAngularDriveMode(EAngularDriveMode::TwistAndSwing);
        J->SetOrientationDriveTwistAndSwing(true,false);
        J->SetAngularVelocityDriveTwistAndSwing(true,false);
        J->SetAngularDriveAccelerationMode(false);
        Joints.Add(J);
    }
    // Imported housings can occupy the same volume in their reset assembly.
    // Only exempt pairs with actual convex overlap in that calibrated pose.
    for(int A=0;A<6;++A)for(int B=A+2;B<6;++B)
    {
        if(!Links[A]->Body->Bounds.GetBox().Intersect(Links[B]->Body->Bounds.GetBox()))continue;
        const auto* BodyA=Links[A]->Body.Get();
        if(!BodyA->BodyInstance.OverlapTestForBody(BodyA->GetComponentLocation(),BodyA->GetComponentQuat(),
            &Links[B]->Body->BodyInstance))continue;
        CalibratedPairs.Add(A*6+B);
        auto* J=AFactoryPhysicsBody::Connect(Robot,Links[A]->Body,Links[B]->Body,FTransform::Identity);
        J->SetLinearXLimit(LCM_Free,0);J->SetLinearYLimit(LCM_Free,0);J->SetLinearZLimit(LCM_Free,0);
        J->SetAngularTwistLimit(ACM_Free,0);J->SetAngularSwing1Limit(ACM_Free,0);J->SetAngularSwing2Limit(ACM_Free,0);Joints.Add(J);
    }
    Reference=Robot->GetAnglesRadians();Feed.Init(0,6);Integral.Init(0,6);TorqueNm.Init(0,6);return true;
}
void URobotChaosPhysics::ActivatePhysics(bool Enabled)
{bActive=Enabled;for(auto B:Links)if(IsValid(B))B->EnableDynamics(Enabled);}
void URobotChaosPhysics::ReadState(TArray<double>& Q,TArray<double>& V) const
{
    if(!Ready()||!Arm.IsValid())return;Q.SetNum(6);V.SetNum(6);
    for(int I=0;I<6;++I)
    {
        const auto Parent=I?Links[I-1]->VisualPose():Arm->GetActorTransform();
        const auto Zero=Arm->Joints[I].HomeLocalCm*Parent;
        const FQuat Delta=(Zero.GetRotation().Inverse()*Links[I]->VisualPose().GetRotation()).GetNormalized();
        const auto Axis=Arm->Joints[I].AxisLocal.GetSafeNormal();
        double Angle=2*FMath::Atan2(FVector::DotProduct(FVector(Delta.X,Delta.Y,Delta.Z),Axis),Delta.W);
        Angle=FMath::UnwindRadians(Angle);
        // Choose the equivalent angle nearest the last reference (multi-turn wrap).
        if(Reference.IsValidIndex(I))Angle=Reference[I]+FMath::UnwindRadians(Angle-Reference[I]);
        Q[I]=Angle;
        const FVector Omega=Links[I]->Body->GetPhysicsAngularVelocityInRadians()-(I?Links[I-1]->Body->GetPhysicsAngularVelocityInRadians():FVector::ZeroVector);
        V[I]=FVector::DotProduct(Omega,Zero.TransformVectorNoScale(Axis));
    }
}
void URobotChaosPhysics::SetReference(const TArray<double>& Q,const TArray<double>& V)
{
    if(Q.Num()!=6||V.Num()!=6)return;
    bool Changed=Reference.Num()!=6||Feed.Num()!=6;
    for(int I=0;I<6&&!Changed;++I)Changed=!FMath::IsNearlyEqual(Q[I],Reference[I],1.e-8)||!FMath::IsNearlyEqual(V[I],Feed[I],1.e-8);
    Reference=Q;Feed=V;
    // A motor target update must wake an articulation that slept while waiting
    // for the carriage. Updating constraint parameters alone need not wake it.
    if(Changed&&Active())for(auto B:Links)if(IsValid(B))B->Body->WakeAllRigidBodies();
}
void URobotChaosPhysics::SetPayload(UPrimitiveComponent* Body,double EstimatedMassKg)
{
    Payload=Body;PayloadMassKg=Body?FMath::Max(0.,EstimatedMassKg):0;
    // A known load handover invalidates the accumulated load/contact bias.
    // Reset controller memory, not the physical pose or momentum.
    Integral.Init(0,6);
    if(Active())for(auto B:Links)if(IsValid(B))B->Body->WakeAllRigidBodies();
}
UPrimitiveComponent* URobotChaosPhysics::ToolBody() const {return Ready()?Links[5]->Body.Get():nullptr;}
FTransform URobotChaosPhysics::TCPWorld() const
{return Ready()&&Arm.IsValid()?Arm->ToolInLastJointCm*Links[5]->VisualPose():FTransform::Identity;}
void URobotChaosPhysics::TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick)
{
    Super::TickComponent(Dt,Type,Tick);if(!Active()||!Arm.IsValid()||Dt<=0)return;
    // An energized position servo must keep evaluating small errors and the
    // gravity/integral bias. Solver sleep would freeze a residual pose error
    // even though the controller is still commanding a correction.
    for(auto B:Links)if(IsValid(B) && !B->Body->IsAnyRigidBodyAwake())B->Body->WakeAllRigidBodies();
    const double Step=FMath::Clamp(double(Dt),1.e-4,double(UPhysicsSettings::Get()->MaxPhysicsDeltaTime));
    TArray<double> Q,V;ReadState(Q,V);auto* R=Arm.Get();
    // Capture each rigid body's measured properties once for this controller sample.
    // Downstream links contribute the same inertia and gravity to all upstream joints.
    struct FMeasuredLink { FVector Centre,Principal; FQuat Rotation; };
    auto Measure=[](UPrimitiveComponent* Body)->FMeasuredLink
    {
        return {Body->GetCenterOfMass(),Body->GetInertiaTensor()/10000.,Body->GetComponentQuat()};
    };
    FMeasuredLink Measured[6];FVector NetTorque[6];
    for(int32 K=0;K<6;++K){Measured[K]=Measure(Links[K]->Body.Get());NetTorque[K]=FVector::ZeroVector;}
    TOptional<FMeasuredLink> Held;
    if(auto* Load=Payload.Get())Held=Measure(Load);
    const FVector GravityMps2(0,0,GetWorld()->GetGravityZ()/100.);
    const double SpringScale=FMath::Max(Chaos::ConstraintSettings::AngularDriveStiffnessScale(),1.e-6);
    const double DampingScale=FMath::Max(Chaos::ConstraintSettings::AngularDriveDampingScale(),1.e-6);
    for(int I=0;I<6;++I)
    {
        const auto Zero=R->Joints[I].HomeLocalCm*(I?Links[I-1]->VisualPose():R->GetActorTransform());
        const FVector Axis=Zero.TransformVectorNoScale(R->Joints[I].AxisLocal).GetSafeNormal();
        double Gravity=0,Inertia=.05;
        auto AddLoad=[&](const FMeasuredLink& Link,double Mass)
        {
            const FVector Lever=(Link.Centre-Zero.GetLocation())/100.;
            const FVector LocalAxis=Link.Rotation.UnrotateVector(Axis);
            Gravity+=FVector::DotProduct(Axis,FVector::CrossProduct(Lever,GravityMps2*Mass));
            Inertia+=Mass*FVector::CrossProduct(Lever,Axis).SizeSquared()+FVector::DotProduct(LocalAxis*LocalAxis,Link.Principal);
        };
        for(int32 K=I;K<6;++K)AddLoad(Measured[K],Links[K]->MassKg);
        if(Held.IsSet())AddLoad(Held.GetValue(),PayloadMassKg);
        const double Error=Reference[I]-Q[I],PreviousIntegral=Integral[I];Integral[I]=FMath::Clamp(Integral[I]+Error*Step,-.25,.25);
        const double DesiredVelocity=FMath::Clamp(Feed[I],-R->GetDefinitions()[I].MaxVelocityRadians,R->GetDefinitions()[I].MaxVelocityRadians);
        const double Limit=R->JointDriveLimitNm.IsValidIndex(I)?R->JointDriveLimitNm[I]*R->TorqueLimitScale:0;
        // UE interprets a zero drive force limit as unlimited. Loss of motor
        // capacity must instead disable actuation and leave passive physics on.
        if(!FMath::IsFinite(Limit)||Limit<=1.e-6)
        {
            Joints[I]->SetOrientationDriveTwistAndSwing(false,false);
            Joints[I]->SetAngularVelocityDriveTwistAndSwing(false,false);
            Integral[I]=0;TorqueNm[I]=0;continue;
        }
        if(!Joints[I]->ConstraintInstance.ProfileInstance.AngularDrive.TwistDrive.bEnablePositionDrive)
        {
            Joints[I]->SetOrientationDriveTwistAndSwing(true,false);
            Joints[I]->SetAngularVelocityDriveTwistAndSwing(true,false);
        }
        const double Spring=Inertia*PositionGain,Damping=Inertia*VelocityGain;
        const double Bias=Inertia*IntegralGain*Integral[I]-Gravity;
        const double Request=Spring*Error+Damping*(DesiredVelocity-V[I])+Bias;
        if(FMath::Abs(Request)>Limit)Integral[I]=PreviousIntegral; // anti-windup
        // PD runs in the solver. Slow integral/gravity feed-forward is an
        // external torque with an equal-and-opposite parent reaction. Reserve
        // its magnitude from the drive limit so the combined motor remains
        // finite. Do not encode gravity as a displaced angular spring target:
        // that preloads the position solver throughout a coupled articulation.
        const double MinimumDriveBudgetNm=FMath::Min(1.e-4,Limit*.01);
        const double FeedTorque=FMath::Clamp(Inertia*IntegralGain*Integral[I]-Gravity,-Limit+MinimumDriveBudgetNm,Limit-MinimumDriveBudgetNm);
        const double DriveBudget=FMath::Max(MinimumDriveBudgetNm,Limit-FMath::Abs(FeedTorque));
        // Controller demand estimate; NOT a measured solver/motor torque sensor.
        TorqueNm[I]=FeedTorque+FMath::Clamp(Spring*Error+Damping*(DesiredVelocity-V[I]),-DriveBudget,DriveBudget);
        const double Mid=FMath::DegreesToRadians((R->Joints[I].MinimumDegrees+R->Joints[I].MaximumDegrees)*.5);
        Joints[I]->SetAngularDriveParams(Spring*10000/SpringScale,Damping*10000/DampingScale,DriveBudget*10000);
        // Roll in FRotator uses the opposite sign to an axis-angle quaternion.
        // Send the connector-space twist directly to avoid reversing the motor.
        Joints[I]->ConstraintInstance.SetAngularOrientationTarget(FQuat(FVector::ForwardVector,Reference[I]-Mid));
        Joints[I]->SetAngularVelocityTarget(FVector(DesiredVelocity/(2*PI),0,0));
        const FVector Applied=Axis*(FeedTorque*10000.);
        NetTorque[I]+=Applied;
        if(I>0)NetTorque[I-1]-=Applied;
    }
    // The solver sees the sum of motor torque and its equal-and-opposite reactions.
    for(int32 I=0;I<6;++I)if(!NetTorque[I].IsZero())Links[I]->Body->AddTorqueInRadians(NetTorque[I]);
}
void URobotChaosPhysics::EndPlay(const EEndPlayReason::Type Reason){Clear();Super::EndPlay(Reason);}

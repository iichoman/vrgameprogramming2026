#include "RobotChaosPhysics.h"
#include "RobotArm.h"
#include "FactoryPhysicsBody.h"
#include "Components/BoxComponent.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"

URobotChaosPhysics::URobotChaosPhysics()
{PrimaryComponentTick.bCanEverTick=true;PrimaryComponentTick.TickGroup=TG_PrePhysics;}
void URobotChaosPhysics::Clear()
{
    bActive=false;Payload.Reset();PayloadMassKg=0;
    for(auto J:Joints)if(IsValid(J)){J->BreakConstraint();J->DestroyComponent();}Joints.Reset();
    for(auto B:Links)if(IsValid(B))B->Destroy();Links.Reset();
    if(IsValid(Base))Base->Destroy();Base=nullptr;
}
bool URobotChaosPhysics::Build(ARobotArm* Robot,const TArray<TObjectPtr<USceneComponent>>& Nodes)
{
    Clear();Arm=Robot;if(!Robot||Nodes.Num()!=6||Robot->LinkMassKg.Num()!=6)return false;
    if(!FMath::IsFinite(PositionGain)||PositionGain<0||!FMath::IsFinite(VelocityGain)||VelocityGain<0
        ||!FMath::IsFinite(IntegralGain)||IntegralGain<0||!FMath::IsFinite(Robot->TorqueLimitScale)||Robot->TorqueLimitScale<=0
        ||Robot->JointDriveLimitNm.Num()!=6)return false;
    for(int I=0;I<6;++I)if(!Nodes[I]||!FMath::IsFinite(Robot->LinkMassKg[I])||Robot->LinkMassKg[I]<=0
        ||!FMath::IsFinite(Robot->JointDriveLimitNm[I])||Robot->JointDriveLimitNm[I]<=0)return false;
    auto Spawn=[&](){FActorSpawnParameters P;P.Owner=Robot;P.ObjectFlags|=RF_Transient;
        P.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        return GetWorld()->SpawnActor<AFactoryPhysicsBody>(P);};
    Base=Spawn();if(!Base)return false;
    Base->ConfigureBox(Robot->GetActorTransform(),FVector(25,25,5),100,false);
    for(int I=0;I<6;++I)
    {
        // Each link only uses its bound meshes, not all downstream child links.
        FBox Bounds(ForceInit);
        for(const auto& Binding:Robot->MeshBindings)if(Binding.JointIndex==I&&Binding.Mesh)
            Bounds+=Binding.Mesh->GetBoundingBox().TransformBy(Binding.RelativePoseCm.ToMatrixWithScale());
        if(!Bounds.IsValid)Bounds=FBox(FVector(-5),FVector(5));
        auto* B=Spawn();if(!B){Clear();return false;}
        B->PartId=FString::Printf(TEXT("%s/link_%d"),*Robot->GetName(),I);
        B->ShapeInVisual=FTransform(Bounds.GetCenter());
        B->ConfigureBox(B->ShapeInVisual*Nodes[I]->GetComponentTransform(),Bounds.GetExtent()*.85,Robot->LinkMassKg[I],false);
        if(Robot->LinkCOMCm.IsValidIndex(I))B->Body->SetCenterOfMass(Robot->LinkCOMCm[I]-Bounds.GetCenter());
        B->Visual=Nodes[I];B->Body->SetCollisionObjectType(ECC_GameTraceChannel1);
        if(I>0)B->PrimaryActorTick.AddPrerequisite(Links[I-1],Links[I-1]->PrimaryActorTick);
        Links.Add(B);
    }
    for(auto B:Links)B->EnableDynamics(true);
    for(int I=0;I<6;++I)
    {
        auto* Parent=I?Links[I-1].Get():Base.Get();auto* Child=Links[I].Get();
        const auto Zero=Robot->Joints[I].HomeLocalCm*(I?Links[I-1]->VisualPose():Robot->GetActorTransform());
        const FVector Axis=Zero.TransformVectorNoScale(Robot->Joints[I].AxisLocal).GetSafeNormal();
        const FQuat Basis=FRotationMatrix::MakeFromX(Axis).ToQuat();
        const double Mid=(Robot->Joints[I].MinimumDegrees+Robot->Joints[I].MaximumDegrees)*.5;
        const double Half=(Robot->Joints[I].MaximumDegrees-Robot->Joints[I].MinimumDegrees)*.5;
        const auto Anchor=FTransform(Basis,Zero.GetLocation());
        auto* J=AFactoryPhysicsBody::Connect(Robot,Parent->Body,Child->Body,Anchor);
        J->SetAngularTwistLimit(Half<179.9?ACM_Limited:ACM_Free,FMath::Min(Half,179.9));
        FTransform PFrame(Basis*FQuat(FVector::ForwardVector,FMath::DegreesToRadians(Mid)),Zero.GetLocation());
        FTransform CFrame(Basis*FQuat(FVector::ForwardVector,Robot->GetAnglesRadians()[I]),Zero.GetLocation());
        J->SetConstraintReferenceFrame(EConstraintFrame::Frame1,PFrame.GetRelativeTransform(Parent->Body->GetComponentTransform()));
        J->SetConstraintReferenceFrame(EConstraintFrame::Frame2,CFrame.GetRelativeTransform(Child->Body->GetComponentTransform()));
        Joints.Add(J);
    }
    // Coarse OBBs overlap at joint housings. Exempt only pairs already overlapping
    // in the calibrated reset pose. Other self pairs and other robots still collide.
    for(int A=0;A<6;++A)for(int B=A+2;B<6;++B)
    {
        if(!Links[A]->Body->Bounds.GetBox().Intersect(Links[B]->Body->Bounds.GetBox()))continue;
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
{if(Q.Num()==6&&V.Num()==6){Reference=Q;Feed=V;}}
void URobotChaosPhysics::SetPayload(UPrimitiveComponent* Body,double EstimatedMassKg)
{Payload=Body;PayloadMassKg=Body?FMath::Max(0.,EstimatedMassKg):0;}
UPrimitiveComponent* URobotChaosPhysics::ToolBody() const {return Ready()?Links[5]->Body.Get():nullptr;}
FTransform URobotChaosPhysics::TCPWorld() const
{return Ready()&&Arm.IsValid()?Arm->ToolInLastJointCm*Links[5]->VisualPose():FTransform::Identity;}
void URobotChaosPhysics::TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick)
{
    Super::TickComponent(Dt,Type,Tick);if(!Active()||!Arm.IsValid()||Dt<=0)return;
    TArray<double> Q,V;ReadState(Q,V);auto* R=Arm.Get();
    for(int I=0;I<6;++I)
    {
        const auto Zero=R->Joints[I].HomeLocalCm*(I?Links[I-1]->VisualPose():R->GetActorTransform());
        const FVector Axis=Zero.TransformVectorNoScale(R->Joints[I].AxisLocal).GetSafeNormal();
        double Gravity=0,Inertia=.05;
        for(int K=I;K<6;++K)
        {
            const FVector Lever=(Links[K]->Body->GetCenterOfMass()-Zero.GetLocation())/100;
            const FVector GravityForce(0,0,GetWorld()->GetGravityZ()/100*Links[K]->MassKg);
            Gravity+=FVector::DotProduct(Axis,FVector::CrossProduct(Lever,GravityForce));
            Inertia+=Links[K]->MassKg*FVector::CrossProduct(Lever,Axis).SizeSquared();
            const FVector LocalAxis=Links[K]->Body->GetComponentQuat().UnrotateVector(Axis);
            const FVector Principal=Links[K]->Body->GetInertiaTensor()/10000;
            Inertia+=FVector::DotProduct(LocalAxis*LocalAxis,Principal);
        }
        if(Payload.IsValid())
        {
            const FVector Lever=(Payload->GetCenterOfMass()-Zero.GetLocation())/100;
            Gravity+=FVector::DotProduct(Axis,FVector::CrossProduct(Lever,FVector(0,0,GetWorld()->GetGravityZ()/100*PayloadMassKg)));
            const FVector LocalAxis=Payload->GetComponentQuat().UnrotateVector(Axis);
            Inertia+=PayloadMassKg*FVector::CrossProduct(Lever,Axis).SizeSquared()+FVector::DotProduct(LocalAxis*LocalAxis,Payload->GetInertiaTensor()/10000);
        }
        const double Error=Reference[I]-Q[I],PreviousIntegral=Integral[I];Integral[I]=FMath::Clamp(Integral[I]+Error*Dt,-.25,.25);
        const double DesiredVelocity=FMath::Clamp(Feed[I],-R->GetDefinitions()[I].MaxVelocityRadians,R->GetDefinitions()[I].MaxVelocityRadians);
        const double Limit=R->JointDriveLimitNm.IsValidIndex(I)?R->JointDriveLimitNm[I]*R->TorqueLimitScale:0;
        // Implicit PD discretization: keep the motor stable when rendering is
        // slower than the solver substeps. This still applies bounded torque;
        // it never integrates or overwrites the physical joint angle.
        const double Step=FMath::Clamp(double(Dt),1.e-4,1./15.);
        const double Denominator=1+VelocityGain*Step+PositionGain*Step*Step;
        const double Acceleration=(PositionGain*(Error+(DesiredVelocity-V[I])*Step)
            +VelocityGain*(DesiredVelocity-V[I])+IntegralGain*Integral[I])/Denominator;
        const double Request=Inertia*Acceleration-Gravity;
        TorqueNm[I]=FMath::Clamp(Request,-Limit,Limit);
        if(FMath::Abs(Request)>Limit)Integral[I]=PreviousIntegral; // anti-windup
        const FVector Torque=Axis*(TorqueNm[I]*10000);
        Links[I]->Body->AddTorqueInRadians(Torque,NAME_None,false);
        if(I)Links[I-1]->Body->AddTorqueInRadians(-Torque,NAME_None,false);
    }
}
void URobotChaosPhysics::EndPlay(const EEndPlayReason::Type Reason){Clear();Super::EndPlay(Reason);}

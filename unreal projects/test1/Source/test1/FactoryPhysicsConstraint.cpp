#include "FactoryPhysicsConstraint.h"
#include "Components/PrimitiveComponent.h"

UFactoryPhysicsConstraint::UFactoryPhysicsConstraint()
{
    PrimaryComponentTick.bCanEverTick=true;PrimaryComponentTick.TickGroup=TG_PostPhysics;
    OnConstraintBroken.AddDynamic(this,&UFactoryPhysicsConstraint::RememberBreak);
}
void UFactoryPhysicsConstraint::ObserveIntegrity()
{
    bSolverBroken|=IsBroken();
    if(bSolverBroken||bIntegrityLost)return;
    // Rail/prismatic and unconstrained collision-filter joints legitimately separate.
    if(ConstraintInstance.GetLinearXMotion()!=LCM_Locked||ConstraintInstance.GetLinearYMotion()!=LCM_Locked||ConstraintInstance.GetLinearZMotion()!=LCM_Locked)return;
    UPrimitiveComponent* A=nullptr;UPrimitiveComponent* B=nullptr;FName BoneA,BoneB;
    GetConstrainedComponents(A,BoneA,B,BoneB);if(!IsValid(A))return;
    FTransform BodyA=A->GetComponentTransform(),BodyB=IsValid(B)?B->GetComponentTransform():FTransform::Identity;
    BodyA.RemoveScaling();BodyB.RemoveScaling();
    const FTransform FrameA=ConstraintInstance.GetRefFrame(EConstraintFrame::Frame1)*BodyA;
    const FTransform FrameB=ConstraintInstance.GetRefFrame(EConstraintFrame::Frame2)*BodyB;
    AnchorSeparationCm=FVector::Distance(FrameA.GetLocation(),FrameB.GetLocation());
    bIntegrityLost=AnchorSeparationCm>SeparationLimitCm;
}
void UFactoryPhysicsConstraint::TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick)
{Super::TickComponent(Dt,Type,Tick);ObserveIntegrity();}
bool UFactoryPhysicsConstraint::Broken(UPhysicsConstraintComponent* C)
{
    if(!IsValid(C))return true;
    if(auto* J=Cast<UFactoryPhysicsConstraint>(C)){J->ObserveIntegrity();return J->bSolverBroken||J->bIntegrityLost;}
    return C->IsBroken();
}

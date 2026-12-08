#include "FactoryChaosSimulation.h"
#include "FactoryPhysicsBody.h"
#include "FactoryRuntime.h"
#include "Components/BoxComponent.h"
#include "ProceduralMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Engine/World.h"

void UFactoryChaosSimulation::ClearDoorLaserScan()
{
    DoorLaser=FDoorLaserState();DoorLaserAutoStages.Reset();
    if(DoorLaserSurface)DoorLaserSurface->ClearAllMeshSections();
}

void UFactoryChaosSimulation::StartDoorLaserScan(int32 PreferredIndex)
{
    if(auto* Product=const_cast<UFactoryChaosSimulation*>(ObservationProduct(true));Product!=this)
    {Product->StartDoorLaserScan(PreferredIndex);return;}
    if(DoorLaser.Active)return;
    int32 Index=INDEX_NONE,StageIndex=0;FVector Door,Hinge;FQuat Rotation;FString Stage;
    if(!DoorCloseupTarget(PreferredIndex,Index,Door,Hinge,Rotation,Stage,StageIndex))
    {DoorLaser.Status=TEXT("실행 후 문 형상이 준비되면 스캔할 수 있습니다.");return;}
    DoorLaser=FDoorLaserState();DoorLaser.Index=Index;DoorLaser.Active=true;
    DoorLaser.Status=StageIndex>=11?TEXT("장착 후 문 표면 관측"):TEXT("장착 전 문 표면 관측");
    if(DoorLaserSurface)DoorLaserSurface->ClearAllMeshSections();
}

bool UFactoryChaosSimulation::IsDoorLaserScanning(int32 Index) const
{
    if(const auto* Product=ObservationProduct(true);Product!=this)return Product->IsDoorLaserScanning(Index);
    return DoorLaser.Active&&DoorLaser.Index==Index;
}

FString UFactoryChaosSimulation::DoorLaserSummary(bool Detailed) const
{
    if(const auto* Product=ObservationProduct(true);Product!=this)return Product->DoorLaserSummary(Detailed);
    static const TCHAR* Names[]={TEXT("왼쪽 앞문"),TEXT("왼쪽 뒷문"),TEXT("오른쪽 앞문"),TEXT("오른쪽 뒷문")};
    if(DoorLaser.Index==INDEX_NONE)return DoorLaser.Status+TEXT(" · 힌지 정렬/닫힘 단계에서 자동 실행");
    FString Out=FString::Printf(TEXT("%s · %s · %.0f%%\n표면 적중 %d/%d · 다른 강체 차폐 %d"),
        Names[DoorLaser.Index],*DoorLaser.Status,100.*DoorLaser.Rows/40.,DoorLaser.Hits,DoorLaser.Rays,DoorLaser.Occluded);
    if(!Detailed)return Out;
    if(DoorLaser.Hits)Out+=FString::Printf(TEXT("\n거리 %.1f–%.1f mm · 마지막 측정 %.2f s"),
        DoorLaser.MinRangeCm*10.,DoorLaser.MaxRangeCm*10.,DoorLaser.SampleTime);
    return Out+TEXT("\n가상 고정 스캐너 · Chaos 충돌 표면 측정\n치수/조립 합격 판정과 별개");
}

void UFactoryChaosSimulation::UpdateDoorLaserScan(float Dt)
{
    // Observe only: no collision response, assembly timing or constraint is changed.
    if(!DoorLaser.Active&&Runtime()&&(LineStage==ELineStage::Doors||LineStage==ELineStage::Inspection)
        &&(bRunning||Runtime()->RunState==EFactoryRunState::Complete))
        for(const auto& Job:Jobs)
        {
            if(Job.Task.PartType!=TEXT("door"))continue;
            const uint8 Bit=Job.Stage>=12?2:Job.Stage>=4&&Job.Stage<=6?1:0;
            if(!Bit||(DoorLaserAutoStages.FindRef(Job.Task.Id)&Bit))continue;
            DoorLaserAutoStages.FindOrAdd(Job.Task.Id)|=Bit;
            const int32 I=Job.Task.Id.EndsWith(TEXT("fl"))?0:Job.Task.Id.EndsWith(TEXT("rl"))?1:Job.Task.Id.EndsWith(TEXT("fr"))?2:3;
            StartDoorLaserScan(I);break;
        }
    if(!DoorLaser.Active)return;
    static const TCHAR* Ids[]={TEXT("door_fl"),TEXT("door_rl"),TEXT("door_fr"),TEXT("door_rr")};
    const auto* Job=Jobs.FindByPredicate([&](const auto& J){return J.Task.Id==Ids[DoorLaser.Index];});
    const auto* Part=Job?Parts.Find(Job->Task.PartId):nullptr;
    if(!Part||!Part->Rigid.IsValid()||!Part->Settings.SensorsConnected||Part->SampleTime<0||Clock-Part->SampleTime>MaxSampleAge)
    {
        DoorLaser.Active=false;DoorLaser.Status=TEXT("스캔 중지 · 문 관측 유효하지 않음");
        if(DoorLaserSurface)DoorLaserSurface->ClearAllMeshSections();return;
    }
    DoorLaser.Accumulator+=Dt;
    if(DoorLaser.Accumulator<.05)return;
    DoorLaser.Accumulator=0; // Bounded work: one 25-ray strip per update, never a catch-up burst.
    AFactoryPhysicsBody* Target=Part->Rigid.Get();
    UBoxComponent* Body=Target->Body;
    const FTransform Frame=Body->GetComponentTransform();
    if(!DoorLaser.Rows){DoorLaser.ScanFrame=Frame;DoorLaser.ScanExtent=Body->GetUnscaledBoxExtent();}
    const FTransform& ScanFrame=DoorLaser.ScanFrame;
    const FVector Extent=DoorLaser.ScanExtent;
    const double Side=DoorLaser.Index>=2?1.:-1.;
    const double X=FMath::Lerp(-Extent.X*.95,Extent.X*.95,DoorLaser.Rows/39.);
    const FVector Origin=ScanFrame.TransformPosition(FVector(0,Side*(Extent.Y+100.),0));
    TArray<FVector> Points;TArray<bool> Hits;
    FCollisionQueryParams Params(SCENE_QUERY_STAT(FactoryDoorLaser),false);
    for(int32 I=0;I<25;++I)
    {
        const FVector Aim=ScanFrame.TransformPosition(FVector(X,0,FMath::Lerp(-Extent.Z*.95,Extent.Z*.95,I/24.)));
        const FVector End=Aim+(Aim-Origin).GetSafeNormal()*(Extent.Size()*2.+20.);
        FHitResult Hit;
        bool Found=Body->LineTraceComponent(Hit,Origin,End,Params);
        bool Blocked=false;
        if(Found)
        {
            FHitResult Occlusion;
            const FVector BeforeSurface=Hit.ImpactPoint-(Hit.ImpactPoint-Origin).GetSafeNormal()*.12;
            // Use the same optical scene as the wrist cameras, including other products.
            Blocked=GetWorld()->LineTraceSingleByChannel(Occlusion,Origin,BeforeSurface,FactoryOptics::TraceChannel,Params)
                &&Occlusion.Distance+.2<Hit.Distance;
        }
        ++DoorLaser.Rays;
        if(Blocked)++DoorLaser.Occluded;
        Found&=!Blocked;Hits.Add(Found);
        Points.Add(Found?Hit.ImpactPoint+Frame.GetUnitAxis(EAxis::Y)*Side*.12:Aim);
        if(!Found)continue;
        const double Range=FVector::Distance(Origin,Hit.ImpactPoint);
        if(!DoorLaser.Hits)DoorLaser.MinRangeCm=DoorLaser.MaxRangeCm=Range;
        DoorLaser.MinRangeCm=FMath::Min(DoorLaser.MinRangeCm,Range);
        DoorLaser.MaxRangeCm=FMath::Max(DoorLaser.MaxRangeCm,Range);
        ++DoorLaser.Hits;
        DoorLaser.Trail.Add(Frame.InverseTransformPosition(Points.Last()));
    }
    DoorLaser.SampleTime=Clock;++DoorLaser.Rows;
    if(!DoorLaserSurface)
    {
        AActor* Owner=GetOwner();
        DoorLaserSurface=NewObject<UProceduralMeshComponent>(Owner,NAME_None,RF_Transient);
        Owner->AddInstanceComponent(DoorLaserSurface);DoorLaserSurface->SetupAttachment(Owner->GetRootComponent());
        DoorLaserSurface->SetCollisionEnabled(ECollisionEnabled::NoCollision);DoorLaserSurface->SetCastShadow(false);
        DoorLaserSurface->RegisterComponent();
        UMaterialInterface* Outer=LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/VREditor/LaserPointer/M_LaserPointer-Outer.M_LaserPointer-Outer"));
        UMaterialInterface* Core=LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/VREditor/LaserPointer/M_LaserPointer-Core.M_LaserPointer-Core"));
        if(!Outer)Outer=LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
        if(!Core)Core=Outer;
        if(Outer)
        {
            DoorLaserGlow=UMaterialInstanceDynamic::Create(Outer,this);
            DoorLaserGlow->SetVectorParameterValue(TEXT("UserColor"),FLinearColor(1.f,.008f,.003f,.45f));
            DoorLaserGlow->SetVectorParameterValue(TEXT("Tint"),FLinearColor(1.f,.008f,.003f));
            DoorLaserGlow->SetScalarParameterValue(TEXT("Glow"),1.5);
            DoorLaserSurface->SetMaterial(0,DoorLaserGlow);DoorLaserSurface->SetMaterial(2,DoorLaserGlow);
        }
        if(Core)
        {
            DoorLaserCore=UMaterialInstanceDynamic::Create(Core,this);
            DoorLaserCore->SetVectorParameterValue(TEXT("UserColor"),FLinearColor(1.f,.8f,.65f,1.f));
            DoorLaserCore->SetScalarParameterValue(TEXT("Glow"),2.);
            DoorLaserSurface->SetMaterial(1,DoorLaserCore);
        }
    }
    // Attach to the scanned rigid body. Historical points cannot float away from a moving door.
    DoorLaserSurface->AttachToComponent(Body,FAttachmentTransformRules::SnapToTargetIncludingScale);
    const FTransform RenderFrame=DoorLaserSurface->GetComponentTransform();
    TArray<FVector> Glow,Core,Trail;TArray<int32> GT,CT,TT;
    const FVector Across=Frame.GetUnitAxis(EAxis::X),Up=Frame.GetUnitAxis(EAxis::Z);
    auto Ribbon=[&](TArray<FVector>& V,TArray<int32>& T,const FVector& A,const FVector& B,const FVector& Width)
    {
        const int32 N=V.Num();
        for(const FVector& P:{A-Width,A+Width,B-Width,B+Width})V.Add(RenderFrame.InverseTransformPosition(P));
        T.Append({N,N+1,N+2,N+2,N+1,N+3,N+2,N+1,N,N+3,N+1,N+2});
    };
    for(int32 I=0;I<Points.Num();++I)
    {
        if(!Hits[I])continue;
        Ribbon(Core,CT,Points[I]-Across*.22,Points[I]+Across*.22,Up*.08);
        // Never bridge empty windows or large discontinuities with a made-up surface line.
        if(I&&Hits[I-1]&&FVector::Distance(Points[I],Points[I-1])<12.)
        {
            Ribbon(Glow,GT,Points[I-1],Points[I],Across*.18);
            Ribbon(Core,CT,Points[I-1],Points[I],Across*.045);
        }
    }
    // Last eight strips only: bounded geometry and a short, sparse scan afterimage.
    for(int32 I=FMath::Max(0,DoorLaser.Trail.Num()-200);I<DoorLaser.Trail.Num();I+=2)
    {
        const FVector P=Frame.TransformPosition(DoorLaser.Trail[I]);
        Ribbon(Trail,TT,P-Up*.12,P+Up*.12,Across*.07);
    }
    const TArray<FVector> Normals;const TArray<FVector2D> UVs;const TArray<FLinearColor> Colors;const TArray<FProcMeshTangent> Tangents;
    DoorLaserSurface->ClearAllMeshSections();
    if(!Glow.IsEmpty())DoorLaserSurface->CreateMeshSection_LinearColor(0,Glow,GT,Normals,UVs,Colors,Tangents,false);
    if(!Core.IsEmpty())DoorLaserSurface->CreateMeshSection_LinearColor(1,Core,CT,Normals,UVs,Colors,Tangents,false);
    if(!Trail.IsEmpty())DoorLaserSurface->CreateMeshSection_LinearColor(2,Trail,TT,Normals,UVs,Colors,Tangents,false);
    if(DoorLaser.Rows>=40)
    {
        DoorLaser.Active=false;DoorLaser.Status=DoorLaser.Hits?TEXT("표면 스캔 완료"):TEXT("스캔 완료 · 적중 없음");
        DoorLaserSurface->ClearAllMeshSections();
        UE_LOG(LogTemp,Display,TEXT("DOOR_LASER index=%d rays=%d hits=%d occluded=%d range_mm=%.2f..%.2f"),
            DoorLaser.Index,DoorLaser.Rays,DoorLaser.Hits,DoorLaser.Occluded,DoorLaser.MinRangeCm*10.,DoorLaser.MaxRangeCm*10.);
    }
}

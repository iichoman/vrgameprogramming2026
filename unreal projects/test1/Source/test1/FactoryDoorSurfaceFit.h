#pragma once

#include "CoreMinimal.h"

// Camry v5a joint 20–27 approach and closure. The table contains only the
// local regions in which a coarse hull crossed the original opposite surface
// or both hulls bridged the original clearance. Asset-space units are mm.
namespace FactoryDoorSurfaceFit
{
enum class EKind : uint8 { Body, FrontLeft, FrontRight, RearLeft, RearRight, InteriorTrim, Cockpit, None };

inline EKind KindFor(const FString& AssetName)
{
    if(AssetName.StartsWith(TEXT("SM_CamryFull_Body_")))return EKind::Body;
    if(AssetName.StartsWith(TEXT("SM_CamryFull_Door_FL_")))return EKind::FrontLeft;
    if(AssetName.StartsWith(TEXT("SM_CamryFull_Door_FR_")))return EKind::FrontRight;
    if(AssetName.StartsWith(TEXT("SM_CamryFull_Door_RL_")))return EKind::RearLeft;
    if(AssetName.StartsWith(TEXT("SM_CamryFull_Door_RR_")))return EKind::RearRight;
    if(AssetName.StartsWith(TEXT("SM_CamryFull_InteriorFixed_Review_")))return EKind::InteriorTrim;
    if(AssetName.StartsWith(TEXT("SM_CamryFull_Cockpit_")))return EKind::Cockpit;
    // The editor's original front pose actor can also contain the individual
    // panel render assets. If visible they must meet the same clearance.
    if(AssetName.StartsWith(TEXT("SM_p2000352_"))||AssetName.StartsWith(TEXT("SM_p2000358_"))||
       AssetName.StartsWith(TEXT("SM_p2000359_")))return EKind::FrontLeft;
    if(AssetName.StartsWith(TEXT("SM_p2000551_"))||AssetName.StartsWith(TEXT("SM_p2000552_"))||
       AssetName.StartsWith(TEXT("SM_p2000553_")))return EKind::FrontRight;
    return EKind::None;
}

struct FRegion
{
    EKind Kind;
    uint8 Tier;
    int16 X0,Y0,Z0,X1,Y1,Z1;
};

inline constexpr FRegion Regions[]={
#include "FactoryDoorSurfaceRegions.inl"
};

inline FIntVector Bin(const FVector& LocalCm)
{
    return FIntVector(FMath::FloorToInt(LocalCm.X/10.),FMath::FloorToInt(LocalCm.Y/10.),
        FMath::FloorToInt(LocalCm.Z/10.));
}

struct FRegionIndex
{
    TMap<FIntVector,TArray<uint16>> ByKind[static_cast<int32>(EKind::None)];
    FRegionIndex()
    {
        static_assert(UE_ARRAY_COUNT(Regions)<65536);
        for(uint16 I=0;I<UE_ARRAY_COUNT(Regions);++I)
        {
            const auto& R=Regions[I];
            const FIntVector A=Bin(FVector(R.X0,R.Y0,R.Z0)*.1),B=Bin(FVector(R.X1,R.Y1,R.Z1)*.1);
            for(int32 X=A.X;X<=B.X;++X)for(int32 Y=A.Y;Y<=B.Y;++Y)for(int32 Z=A.Z;Z<=B.Z;++Z)
                ByKind[static_cast<int32>(R.Kind)].FindOrAdd(FIntVector(X,Y,Z)).Add(I);
        }
    }
};

// 1 selects 4 cm cells and 2 selects 1 cm cells. Both grades separate
// imported meshes and signed dominant face directions.
inline uint8 Tier(EKind Kind,const FBox& AssetTriangleCm)
{
    if(Kind==EKind::None)return 0;
    static const FRegionIndex Index;
    const auto& Grid=Index.ByKind[static_cast<int32>(Kind)];
    const auto A=Bin(AssetTriangleCm.Min),B=Bin(AssetTriangleCm.Max);
    const FVector Low=AssetTriangleCm.Min*10.,High=AssetTriangleCm.Max*10.;
    uint8 Result=0;
    for(int32 X=A.X;X<=B.X;++X)for(int32 Y=A.Y;Y<=B.Y;++Y)for(int32 Z=A.Z;Z<=B.Z;++Z)
    {
        const auto* Candidates=Grid.Find(FIntVector(X,Y,Z));
        if(!Candidates)continue;
        for(uint16 Id:*Candidates)
        {
            const auto& R=Regions[Id];
            if(High.X<R.X0||High.Y<R.Y0||High.Z<R.Z0||Low.X>R.X1||Low.Y>R.Y1||Low.Z>R.Z1)continue;
            if(R.Tier==2)return 2;
            Result=1;
        }
    }
    return Result;
}

inline int32 Group(int32 MeshIndex,int32 FoldAxis,double NormalComponent,double CellCm)
{
    // Four address ranges keep 1, 1.25, 2.5 and 4 cm grids distinct when this
    // fit borders the older hinge and glass meshes in the same compound.
    const int32 SizeIndex=CellCm<=1.01?0:CellCm<=1.26?1:CellCm<3.99?2:3;
    return 8000+MeshIndex*24+SizeIndex*6+FoldAxis*2+(NormalComponent>0.?1:0);
}
}

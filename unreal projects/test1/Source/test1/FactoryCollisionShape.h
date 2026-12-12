#pragma once
#include "Components/BoxComponent.h"
#include "FactoryCollisionShape.generated.h"

struct FStaticMeshLODResources;
class UStaticMesh;
enum class EFactorySurfaceProfile : uint8 { Uniform, BodyShell, Wheel, Axle, RearSeatPort, TrunkGlazingReturn };

/** A bounded simple shape with optional cooked convex collision (no render mesh). */
UCLASS(NotBlueprintable)
class TEST1_API UFactoryCollisionShape : public UBoxComponent
{
    GENERATED_BODY()
public:
    /** Pin the resident CPU-readable source LOD for the whole vertex/index read. */
    static TRefCountPtr<const FStaticMeshLODResources> ReadableLOD0(const UStaticMesh* Mesh);
    bool UseSurfaceSections(USceneComponent* Visual,const FBox& LocalBounds,double CellCm=8,bool SplitX=true,double HalfSkinCm=.02,
        const TArray<USceneComponent*>* SourceRoots=nullptr,EFactorySurfaceProfile Profile=EFactorySurfaceProfile::Uniform,
        const TArray<USceneComponent*>* ReferenceRoots=nullptr,const FBox& CushionInterface=FBox(ForceInit));
    bool UseComponentHulls(USceneComponent* Visual,const FBox& LocalBounds,bool IncludeChildren=false);
    static bool ExportMeshRevisions();
    static bool MatchesSourceGeometry(const FGuid& Expected,const FGuid& Stored);
    void UseCookedProductShape(UBodySetup* Setup);
    virtual void UpdateBodySetup() override;
private:
    bool RestoreGeometry(const FString& Key);
    bool CookGeometry(const FString& Key,bool SaveSource);
    TArray<TArray<FVector>> ConvexHulls;
    bool bHullDirty=false;
    bool bMeshGeometry=false;
};

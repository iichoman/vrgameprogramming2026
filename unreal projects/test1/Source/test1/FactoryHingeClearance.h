#pragma once

#include "CoreMinimal.h"

// Procurement CAD meshes preserve the original Camry node coordinates.
// Use mesh-space centimetres (already Unreal handedness), never a rack,
// actor or world position. The same surface follows the part after editing.
namespace FactoryHingeClearance
{
inline bool IsCamryDoorOrBody(const FString& AssetName)
{
    return AssetName.StartsWith(TEXT("SM_CamryFull_Door_"))||AssetName.StartsWith(TEXT("SM_CamryFull_Body_"));
}

inline bool NearKnuckle(const FBox& TriangleInAsset)
{
    // Combined bounds of left/right FE 1000-1007 with 1.5–2 cm of nearby
    // door and pillar skin. Mirror only this refinement mask about the vehicle
    // centre plane; the physical left/right triangle meshes stay independent.
    const double MinY=TriangleInAsset.Min.Y,MaxY=TriangleInAsset.Max.Y;
    if(!((MinY<=91.&&MaxY>=79.)||(MinY<=-79.&&MaxY>=-91.)))return false;
    const double X0=TriangleInAsset.Min.X,X1=TriangleInAsset.Max.X,Z0=TriangleInAsset.Min.Z,Z1=TriangleInAsset.Max.Z;
    if(X0<=-131.&&X1>=-148.)
        return (Z0<=52.5&&Z1>=37.)||(Z0<=87.5&&Z1>=73.);
    if(X0<=-247.5&&X1>=-263.)
        return (Z0<=57.5&&Z1>=43.)||(Z0<=91.&&Z1>=76.);
    return false;
}
}

#include "FactoryBakedCollision.h"
#include "Chaos/Convex.h"
#include "PhysicsEngine/BodySetup.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Compression.h"
#include "Misc/Crc.h"
#include "Misc/Paths.h"
#include "Serialization/CustomVersion.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"

namespace
{
    constexpr uint32 Magic = 0x46434E32;
    constexpr int32 MaxBytes = 256 * 1024 * 1024;
    constexpr int32 MaxHulls = 65536;
    int32 Reads = 0;
    int32 Cooks = 0;

    FString SourceFile(const FString& Key)
    {
        return FPaths::ProjectContentDir() / TEXT("DigitalTwin/Physics") / (Key + TEXT(".fcol"));
    }

    // The reduced vertices and face topology already belong to the solver's
    // hull. Feeding them through BuildIndices would run the convex cooker again.
    bool InstallHull(FKConvexElem& Element, Chaos::FConvexPtr Convex)
    {
        if (!Convex->IsValidGeometry() || Convex->NumVertices() < 4 || Convex->NumPlanes() < 4)
            return false;
        Element.VertexData.Reserve(Convex->NumVertices());
        for (int32 I = 0; I < Convex->NumVertices(); ++I)
            Element.VertexData.Add(FVector(Convex->GetVertex(I)));
        for (int32 Face = 0; Face < Convex->NumPlanes(); ++Face)
        {
            const int32 Count = Convex->NumPlaneVertices(Face);
            if (Count < 3) return false;
            const int32 First = Convex->GetPlaneVertex(Face, 0);
            for (int32 J = 2; J < Count; ++J)
            {
                Element.IndexData.Add(First);
                Element.IndexData.Add(Convex->GetPlaneVertex(Face, J - 1));
                Element.IndexData.Add(Convex->GetPlaneVertex(Face, J));
            }
        }
        Element.SetConvexMeshObject(MoveTemp(Convex), FKConvexElem::EConvexDataUpdateMethod::UpdateConvexDataOnlyIfMissing);
        return true;
    }
}

bool FactoryBakedCollision::IsBaking()
{
    static const bool Enabled = FParse::Param(FCommandLine::Get(), TEXT("FactoryBakeCollision"));
    return Enabled;
}
int32 FactoryBakedCollision::LoadedCount() { return Reads; }
int32 FactoryBakedCollision::CookCount() { return Cooks; }
void FactoryBakedCollision::RecordCook() { ++Cooks; }

bool FactoryBakedCollision::Load(const FString& Key, UBodySetup& Setup)
{
    if (IsBaking()) return false;
    FGuid Expected;
    if (!FGuid::ParseExact(Key, EGuidFormats::Digits, Expected)) return false;
    TUniquePtr<FArchive> File(IFileManager::Get().CreateFileReader(*SourceFile(Key), FILEREAD_Silent));
    if (!File || File->TotalSize() < 32 || File->TotalSize() > MaxBytes) return false;
    uint32 Tag = 0, Checksum = 0;
    FGuid Id;
    int32 Size = 0, CompressedSize = 0;
    *File << Tag << Id << Size << CompressedSize << Checksum;
    if (File->IsError() || Tag != Magic || Id != Expected || Size < 4 || Size > MaxBytes ||
        CompressedSize <= 0 || CompressedSize != File->TotalSize() - File->Tell()) return false;
    TArray<uint8> Packed, Raw;
    Packed.SetNumUninitialized(CompressedSize);
    File->Serialize(Packed.GetData(), CompressedSize);
    Raw.SetNumUninitialized(Size);
    if (File->IsError() || !FCompression::UncompressMemory(NAME_Zlib, Raw.GetData(), Size, Packed.GetData(), CompressedSize) ||
        FCrc::MemCrc32(Raw.GetData(), Size) != Checksum) return false;
    Packed.Empty();
    FMemoryReader Reader(Raw, true);
    Reader.SetCustomVersions(FCurrentCustomVersions::GetAll());
    int32 Count = 0;
    FGuid CookedGuid;
    Reader << Count << CookedGuid;
    if (!CookedGuid.IsValid()) return false;
    if (Count < 1 || Count > MaxHulls) return false;
    TArray<FKConvexElem> Hulls;
    Hulls.Reserve(Count);
    for (int32 I = 0; I < Count; ++I)
    {
        auto& Element = Hulls.AddDefaulted_GetRef();
        Reader << Element.ElemBox;
        Chaos::FConvexPtr Convex(new Chaos::FConvex());
        Convex->Serialize(Reader);
        if (Reader.IsError() || !Element.ElemBox.IsValid || !InstallHull(Element, MoveTemp(Convex))) return false;
    }
    if (!Reader.AtEnd() || Reader.IsError()) return false;
    Setup.BodySetupGuid = CookedGuid;
    Setup.CollisionTraceFlag = CTF_UseSimpleAsComplex;
    Setup.AggGeom.ConvexElems = MoveTemp(Hulls);
    Setup.bCreatedPhysicsMeshes = true;
    Setup.bFailedToCreatePhysicsMeshes = false;
    ++Reads;
    UE_LOG(LogTemp, Display, TEXT("FACTORY_COLLISION_LOADED key=%s hulls=%d"), *Key, Count);
    return true;
}

bool FactoryBakedCollision::Write(const FString& Key, const UBodySetup& Setup)
{
    FGuid Id;
    if (!FGuid::ParseExact(Key, EGuidFormats::Digits, Id)) return false;
    int32 Count = Setup.AggGeom.ConvexElems.Num();
    if (Count < 1 || Count > MaxHulls) return false;
    TArray<uint8> Raw;
    FMemoryWriter Writer(Raw, true);
    Writer.SetCustomVersions(FCurrentCustomVersions::GetAll());
    FGuid CookedGuid = Setup.BodySetupGuid;
    Writer << Count << CookedGuid;
    for (const auto& Element : Setup.AggGeom.ConvexElems)
    {
        auto Convex = Element.GetChaosConvexMesh();
        if (!Convex || !Convex->IsValidGeometry() || !Element.GetTransform().Equals(FTransform::Identity)) return false;
        FBox Bounds = Element.ElemBox;
        Writer << Bounds;
        Convex->Serialize(Writer);
    }
    if (Writer.IsError() || Raw.Num() > MaxBytes) return false;
    int64 Bound = 0;
    if (!FCompression::CompressMemoryBound(NAME_Zlib, Bound, Raw.Num()) || Bound > MAX_int32) return false;
    TArray<uint8> Packed;
    Packed.SetNumUninitialized(static_cast<int32>(Bound));
    if (!FCompression::CompressMemory(NAME_Zlib, Packed.GetData(), Bound, Raw.GetData(), Raw.Num(), COMPRESS_BiasSpeed)) return false;
    int32 Size = Raw.Num(), CompressedSize = static_cast<int32>(Bound);
    uint32 Tag = Magic, Checksum = FCrc::MemCrc32(Raw.GetData(), Size);
    const FString Dir = FPaths::ProjectSavedDir() / TEXT("FactoryBake/Collision");
    auto& Files = IFileManager::Get();
    if (!Files.MakeDirectory(*Dir, true)) return false;
    const FString Path = Dir / (Key + TEXT(".fcol"));
    const FString Temp = Path + TEXT(".") + FGuid::NewGuid().ToString(EGuidFormats::Digits) + TEXT(".tmp");
    TUniquePtr<FArchive> File(Files.CreateFileWriter(*Temp));
    if (!File) return false;
    *File << Tag << Id << Size << CompressedSize << Checksum;
    File->Serialize(Packed.GetData(), CompressedSize);
    const bool Written = File->Close() && !File->IsError();
    File.Reset();
    if (!Written || !Files.Move(*Path, *Temp, true))
    {
        Files.Delete(*Temp);
        return false;
    }
    UE_LOG(LogTemp, Display, TEXT("FACTORY_COLLISION_BAKED key=%s hulls=%d bytes=%d"), *Key, Count, CompressedSize);
    return true;
}

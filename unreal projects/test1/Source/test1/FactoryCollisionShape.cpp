#include "FactoryCollisionShape.h"
#include "FactoryBakedCollision.h"
#include "Misc/CommandLine.h"
#include "FactoryHingeClearance.h"
#include "FactoryRearSeatFit.h"
#include "FactoryDoorSurfaceFit.h"
#include "PhysicsEngine/BodySetup.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "VehicleProcessTest.h"
#include "StaticMeshResources.h"
#include "HAL/FileManager.h"
#include "Misc/Compression.h"
#include "Misc/FileHelper.h"
#include "Misc/Crc.h"
#include "Misc/EngineVersion.h"
#include "Misc/Paths.h"
#include "Misc/PackageName.h"
#include "Misc/SecureHash.h"
#include "Serialization/Archive.h"
#include "UObject/Package.h"

TRefCountPtr<const FStaticMeshLODResources> UFactoryCollisionShape::ReadableLOD0(const UStaticMesh* Mesh)
{
    if(!Mesh||!IsInGameThread())return {};
    if (FPlatformProperties::RequiresCookedData() && !Mesh->bAllowCPUAccess)
    {
        const FString Name = Mesh->GetName();
        if ((Name == TEXT("Cube") || Name == TEXT("Cylinder") || Name == TEXT("Sphere")) &&
            Mesh->GetOutermost()->GetName() == TEXT("/Engine/BasicShapes/") + Name)
        {
            const FString Path = FString::Printf(TEXT("/Game/DigitalTwin/Factory/CPUPrimitives/%s.%s"), *Name, *Name);
            if (const auto* Copy = LoadObject<UStaticMesh>(nullptr, *Path)) Mesh = Copy;
        }
    }
    const auto* Data=Mesh->GetRenderData();
    if(Data&&!Data->LODResources.IsEmpty()&&Data->CurrentFirstLODIdx==0)
    {
        TRefCountPtr<const FStaticMeshLODResources> LOD(&Data->LODResources[0]);
        const auto& Vertices=LOD->VertexBuffers.PositionVertexBuffer;
        if((!FPlatformProperties::RequiresCookedData()||Mesh->bAllowCPUAccess)&&
            Vertices.GetAllowCPUAccess()&&LOD->IndexBuffer.GetAllowCPUAccess()&&
            Vertices.GetVertexData()&&Vertices.GetNumVertices()>=3&&LOD->IndexBuffer.GetIndexDataSize()>0)
            return LOD;
    }
    UE_LOG(LogTemp,Warning,TEXT("FACTORY_CPU_LOD_UNAVAILABLE asset=%s cooked=%d allow_cpu=%d; resident CPU-readable LOD0 is required."),
        *Mesh->GetPathName(),int32(FPlatformProperties::RequiresCookedData()),int32(Mesh->bAllowCPUAccess));
    return {};
}

namespace
{
    // Cooked local geometry can be shared by identical robots and vehicles.
    // Weak references let GC discard assets once the active bodies are gone.
    TMap<FString,TWeakObjectPtr<UBodySetup>> CookedGeometry;

    struct FSourceRevision
    {
        FString Content, EditorKey, PackageHash;
    };
    TMap<FString,FSourceRevision> SourceRevisions;
    bool CollectSourceRevisions()
    {
        static const bool Enabled=FParse::Param(FCommandLine::Get(),TEXT("FactoryExportMeshRevisions"));
        return Enabled && !FPlatformProperties::RequiresCookedData();
    }
    void ReadSourceRevisions()
    {
        static bool Read=false;
        if(Read)return;
        Read=true;
        TArray<FString> Rows;
        FFileHelper::LoadFileToStringArray(Rows,*(FPaths::ProjectContentDir()/TEXT("DigitalTwin/Physics/MeshRevisions.tsv")));
        for(const auto& Row:Rows)
        {
            TArray<FString> Fields;
            Row.ParseIntoArray(Fields,TEXT("\t"),false);
            if(Fields.Num()==4 && Fields[1].Len()==32 && !Fields[2].IsEmpty())
                SourceRevisions.Add(Fields[0],{Fields[1],Fields[2],Fields[3]});
        }
    }
    FString PackageHash(const UStaticMesh* Asset)
    {
        FString Filename;
        if(Asset->GetOutermost()->IsDirty() || !FPackageName::DoesPackageExist(Asset->GetOutermost()->GetName(),&Filename))return {};
        const auto Hash=FMD5Hash::HashFile(*Filename);
        return Hash.IsValid()?BytesToHex(Hash.GetBytes(),16):FString();
    }
    FString GeometryRevision(const UStaticMesh* Mesh)
    {
        const auto* Render=Mesh->GetRenderData();
        if(!Render||Render->LODResources.IsEmpty())return {};
        const bool Export=CollectSourceRevisions();
#if WITH_EDITORONLY_DATA
        if(!Export && !Render->DerivedDataKey.IsEmpty())return Render->DerivedDataKey;
#endif
        static TMap<TWeakObjectPtr<const UStaticMesh>,FString> Digests;
        if(const auto* Found=Digests.Find(Mesh))return *Found;
        const auto LOD=UFactoryCollisionShape::ReadableLOD0(Mesh);
        if(!LOD)return {};
        const auto& Positions=LOD->VertexBuffers.PositionVertexBuffer;
        const auto Indices=LOD->IndexBuffer.GetArrayView();
        if(Indices.Num()==0)return {};
        FMD5 Digest;
        Digest.Update(static_cast<const uint8*>(Positions.GetVertexData()),uint64(Positions.GetStride())*Positions.GetNumVertices());
        uint32 Chunk[256];
        for(int32 Start=0;Start<Indices.Num();Start+=256)
        {
            const int32 Count=FMath::Min(256,Indices.Num()-Start);
            for(int32 I=0;I<Count;++I)Chunk[I]=Indices[Start+I];
            Digest.Update(reinterpret_cast<const uint8*>(Chunk),Count*sizeof(Chunk[0]));
        }
        uint8 Hash[16];Digest.Final(Hash);
        FString Result=BytesToHex(Hash,16);
        const FString Name=Mesh->GetPathName();
#if WITH_EDITORONLY_DATA
        if(Export && !Render->DerivedDataKey.IsEmpty())
        {
            SourceRevisions.Add(Name,{Result,Render->DerivedDataKey,PackageHash(Mesh)});
            Result=Render->DerivedDataKey;
        }
#endif
        if(FPlatformProperties::RequiresCookedData())
        {
            ReadSourceRevisions();
            if(const auto* Source=SourceRevisions.Find(Name); Source && Source->Content==Result)
                Result=Source->EditorKey;
        }
        Digests.Add(Mesh,Result);
        return Result;
    }

    FMatrix MeshToFrame(const UStaticMeshComponent* Mesh,const USceneComponent* Frame,bool MountedReference=false)
    {
        if(MountedReference)
        {
            const auto* Module=Cast<AVehicleProcessModule>(Mesh->GetOwner());
            if(Module&&Module->bHasReferencePose&&Module->VehicleFrame==Frame->GetOwner())
                return Mesh->GetComponentTransform().ToMatrixWithScale()*Module->GetActorTransform().ToInverseMatrixWithScale()
                    *Module->ReferencePoseInVehicle.ToMatrixWithScale()*Module->VehicleFrame->GetActorTransform().ToMatrixWithScale()
                    *Frame->GetComponentTransform().ToInverseMatrixWithScale();
            const auto* FrameModule=Cast<AVehicleProcessModule>(Frame->GetOwner());
            if(Module&&FrameModule&&Module->bHasReferencePose&&FrameModule->bHasReferencePose&&
                Module->VehicleFrame&&Module->VehicleFrame==FrameModule->VehicleFrame)
                return Mesh->GetComponentTransform().ToMatrixWithScale()*Module->GetActorTransform().ToInverseMatrixWithScale()
                    *Module->ReferencePoseInVehicle.ToMatrixWithScale()*FrameModule->ReferencePoseInVehicle.ToInverseMatrixWithScale()
                    *FrameModule->GetActorTransform().ToMatrixWithScale()*Frame->GetComponentTransform().ToInverseMatrixWithScale();
        }
        return Mesh->GetComponentTransform().ToMatrixWithScale()*Frame->GetComponentTransform().ToInverseMatrixWithScale();
    }

    FString ShapeKey(const TArray<UStaticMeshComponent*>& Meshes,USceneComponent* Frame,
        const FBox& Bounds,double Cell,bool SplitX,double Skin,EFactorySurfaceProfile Profile=EFactorySurfaceProfile::Uniform,bool MountedReference=false)
    {
        TArray<FString> Entries;
        for(const auto* Mesh:Meshes)
        {
            FString Entry=Mesh->GetStaticMesh()->GetPathName();
            const FString Revision=GeometryRevision(Mesh->GetStaticMesh());
            if(Revision.IsEmpty())return {};
            Entry+=TEXT("@")+Revision;
            const FMatrix Matrix=MeshToFrame(Mesh,Frame,MountedReference);
            for(int Row=0;Row<4;++Row)for(int Col=0;Col<3;++Col)
                Entry+=FString::Printf(TEXT("/%lld"),FMath::RoundToInt64(Matrix.M[Row][Col]*1.e5));
            Entries.Add(MoveTemp(Entry));
        }
        Entries.Sort();
        FString Definition=FString::Printf(TEXT("mesh-hulls-v3/%s/%f/%d/%f/%s/%s/"),
            *FEngineVersion::Current().ToString(),Cell,int32(SplitX),Skin,*Bounds.Min.ToString(),*Bounds.Max.ToString())+
            FString::Join(Entries,TEXT("|"));
        if(Profile!=EFactorySurfaceProfile::Uniform)Definition+=FString::Printf(TEXT("/profile-v1-%d"),int(Profile));
        FTCHARToUTF8 Bytes(*Definition);
        return FMD5::HashBytes(reinterpret_cast<const uint8*>(Bytes.Get()),Bytes.Length());
    }

    FString CachePath(const FString& Key)
    {
        return FPaths::ProjectSavedDir()/TEXT("FactoryCollisionCache")/(Key+TEXT(".hulls"));
    }

    // Each block is one exact hull vertex cloud. Independent compression caps
    // peak staging memory and allows malformed/truncated cache files to be
    // rejected before submitting any geometry to the solver.
    // Local seat/floor interface refinement puts the Camry shell above
    // 34,000 sections. The independent raw-byte and per-hull limits remain.
    constexpr int32 MaxCacheHulls=65536;
    constexpr int32 MaxHullVertices=2000000;
    constexpr int64 MaxRawBytes=512ll*1024*1024;

    bool ReadHullFile(const FString& Key,TArray<TArray<FVector>>& Output)
    {
        TUniquePtr<FArchive> File(IFileManager::Get().CreateFileReader(*CachePath(Key),FILEREAD_Silent));
        if(!File||File->TotalSize()<8||File->TotalSize()>MaxRawBytes)return false;
        uint32 Magic=0;int32 Count=0;
        *File<<Magic<<Count;
        if(Magic!=0x46434833||Count<1||Count>MaxCacheHulls)return false;
        TArray<TArray<FVector>> Decoded;
        Decoded.Reserve(Count);
        int64 RawTotal=0;
        TArray<uint8> Compressed;
        for(int32 I=0;I<Count;++I)
        {
            int32 N=0,Packed=0;uint32 Checksum=0;
            *File<<N<<Packed<<Checksum;
            const int64 Raw=int64(N)*sizeof(FVector);
            RawTotal+=Raw;
            if(File->IsError()||N<4||N>MaxHullVertices||RawTotal>MaxRawBytes||
                Packed<1||Packed>Raw+65536||Packed>File->TotalSize()-File->Tell())return false;
            Compressed.SetNumUninitialized(Packed);
            File->Serialize(Compressed.GetData(),Packed);
            if(File->IsError()||FCrc::MemCrc32(Compressed.GetData(),Packed)!=Checksum)return false;
            auto& Hull=Decoded.AddDefaulted_GetRef();Hull.SetNumUninitialized(N);
            if(!FCompression::UncompressMemory(NAME_Zlib,Hull.GetData(),Raw,Compressed.GetData(),int64(Packed)))return false;
        }
        if(File->Tell()!=File->TotalSize())return false;
        Output=MoveTemp(Decoded);return true;
    }

    void WriteHullFile(const FString& Key,const TArray<TArray<FVector>>& Hulls)
    {
        const FString Path=CachePath(Key);
        IFileManager& Files=IFileManager::Get();
        if(!Files.MakeDirectory(*FPaths::GetPath(Path),true))return;
        const FString Temp=Path+TEXT(".")+FGuid::NewGuid().ToString()+TEXT(".tmp");
        TUniquePtr<FArchive> File(Files.CreateFileWriter(*Temp));
        if(!File)return;
        uint32 Magic=0x46434833;int32 Count=Hulls.Num();*File<<Magic<<Count;
        bool Valid=Count>0&&Count<=MaxCacheHulls;
        int64 RawTotal=0;
        TArray<uint8> Compressed;
        for(const auto& Hull:Hulls)
        {
            const int64 Raw=int64(Hull.Num())*sizeof(FVector);
            int64 Bound=0;RawTotal+=Raw;
            if(!Valid||Hull.Num()<4||Hull.Num()>MaxHullVertices||RawTotal>MaxRawBytes||
                !FCompression::CompressMemoryBound(NAME_Zlib,Bound,Raw)||Bound>MAX_int32)
            {Valid=false;break;}
            Compressed.SetNumUninitialized(static_cast<int32>(Bound));
            if(!FCompression::CompressMemory(NAME_Zlib,Compressed.GetData(),Bound,Hull.GetData(),Raw,COMPRESS_BiasSpeed))
            {Valid=false;break;}
            int32 N=Hull.Num(),Packed=static_cast<int32>(Bound);
            uint32 Checksum=FCrc::MemCrc32(Compressed.GetData(),Packed);
            *File<<N<<Packed<<Checksum;File->Serialize(Compressed.GetData(),Packed);
            if(File->IsError()){Valid=false;break;}
        }
        Valid=File->Close()&&Valid;
        File.Reset();
        if(!Valid||!Files.Move(*Path,*Temp,true,false,false,true))Files.Delete(*Temp,false,true,true);
    }

    constexpr double FlangeBandCellCm=4.;
    FIntVector FlangeCell(const FVector& P)
    {
        return FIntVector(FMath::FloorToInt(P.X/FlangeBandCellCm),
            FMath::FloorToInt(P.Y/FlangeBandCellCm),FMath::FloorToInt(P.Z/FlangeBandCellCm));
    }

    // Mark only the perimeter of each fixed window in its actual mounted pose.
    // The Camry glass slopes over XY. Penetration at its rebated edge can be
    // millimetres even when the middle of a coarse shell cell looks accurate.
    constexpr double FlangeCellCm=2.5;
    FIntVector FlangeGridIndex(const FVector& V,const FVector& GridOrigin)
    {
        const FVector P=(V-GridOrigin)/FlangeCellCm;
        return FIntVector(FMath::FloorToInt(P.X),FMath::FloorToInt(P.Y),FMath::FloorToInt(P.Z));
    }

    bool CollectGlazingFlanges(const TArray<UStaticMeshComponent*>& Glazing,USceneComponent* Frame,
        const FVector& GridOrigin,TSet<FIntVector>& Band,TMap<FIntVector,uint8>& PaneCells)
    {
        for(const auto* Pane:Glazing)
        {
            const auto LOD=UFactoryCollisionShape::ReadableLOD0(Pane->GetStaticMesh());
            if(!LOD)return false;
            const auto& V=LOD->VertexBuffers.PositionVertexBuffer;
            const FMatrix ToFrame=MeshToFrame(Pane,Frame,true);
            TSet<FIntVector> Occupied;
            TSet<FIntPoint> Projection;
            FBox PaneBounds(ForceInit);
            TArray<FVector> Local;Local.Reserve(V.GetNumVertices());
            for(uint32 I=0;I<V.GetNumVertices();++I)
            {
                const FVector Point=ToFrame.TransformPosition(FVector(V.VertexPosition(I)));
                Local.Add(Point);PaneBounds+=Point;
                const FIntVector Key=FlangeCell(Point);
                Occupied.Add(Key);Projection.Add(FIntPoint(Key.X,Key.Y));
            }
            // Identify exactly which flange cells can touch the nominal pane.
            // 5 mm covers the measured maximum 2.57 mm pane approximation
            // and numerical skins. The band controls resolution, never contact.
            const auto Triangles=LOD->IndexBuffer.GetArrayView();
            const auto* Module=Cast<AVehicleProcessModule>(Pane->GetOwner());
            const bool RearPane=Module&&Module->ModuleId==TEXT("RearGlass");
            const double MidY=PaneBounds.GetCenter().Y,RearSideLimit=.75*PaneBounds.GetExtent().Y;
            for(int32 T=0;T+2<Triangles.Num();T+=3)
            {
                FBox Box(ForceInit);
                for(int K=0;K<3;++K)Box+=Local[Triangles[T+K]];
                // The rear C-pillar returns leave 2.16 mm CAD clearance. At
                // these two side margins 1.25 cm hulls still close the gap.
                const bool Cpillar=RearPane&&(Box.Max.Y>MidY+RearSideLimit||Box.Min.Y<MidY-RearSideLimit);
                const uint8 Divisions=Cpillar?4:2;
                const FIntVector A=FlangeGridIndex(Box.Min-FVector(.5),GridOrigin);
                const FIntVector B=FlangeGridIndex(Box.Max+FVector(.5),GridOrigin);
                for(int X=A.X;X<=B.X;++X)for(int Y=A.Y;Y<=B.Y;++Y)for(int Z=A.Z;Z<=B.Z;++Z)
                {
                    auto& Count=PaneCells.FindOrAdd(FIntVector(X,Y,Z));
                    Count=FMath::Max(Count,Divisions);
                }
            }
            for(const auto& Key:Occupied)
            {
                if(Projection.Contains(FIntPoint(Key.X-1,Key.Y))&&Projection.Contains(FIntPoint(Key.X+1,Key.Y))&&
                    Projection.Contains(FIntPoint(Key.X,Key.Y-1))&&Projection.Contains(FIntPoint(Key.X,Key.Y+1)))continue;
                for(int DX=-1;DX<=1;++DX)for(int DY=-1;DY<=1;++DY)for(int DZ=-1;DZ<=1;++DZ)
                    Band.Add(Key+FIntVector(DX,DY,DZ));
            }
        }
        return true;
    }

    // Sparse second-pass refinement measured against both nominal pane hulls
    // in this exact Camry shell. Coordinates are 2.5-cm parent cells in the
    // shell's CAD bounds. Asset or reference-pose changes take the general
    // dynamic pane-envelope path. Convex sweeps from the final 4 cm of
    // insertion and the measured six-axis stops select these same cells.
    void RestrictMeasuredFlanges(TMap<FIntVector,uint8>& PaneCells)
    {
        static const FIntVector Intersecting[]={
            {107,17,48}, {107,18,48}, {107,19,48}, {107,53,48}, {107,54,48},
            {107,55,48}, {107,56,48}, {107,60,47}, {108,12,47}, {108,21,48},
            {108,22,48}, {108,23,48}, {108,48,48}, {108,49,48}, {108,50,48},
            {108,51,48}, {108,60,47}, {112,11,45}, {112,61,45}, {113,11,45},
            {113,61,45}, {115,62,44}, {116,10,43}, {117,10,43}, {117,62,43},
            {119,63,42}, {121,9,41}, {121,63,41}, {123,64,40}, {124,8,39},
            {125,8,39}, {125,64,39}, {128,65,37}, {129,65,37}, {130,7,36},
            {131,7,36}, {134,66,34}, {19,59,36}, {19,60,36}, {19,61,36},
            {21,63,37}, {22,10,37}, {23,10,38}, {23,62,37}, {23,62,38},
            {24,10,38}, {24,62,38}, {25,62,38}, {26,10,39}, {26,62,39},
            {27,62,39}, {28,62,40}, {29,11,40}, {29,62,40}, {30,11,41},
            {31,11,41}, {31,61,41}, {32,11,41}, {32,61,41}, {33,11,42},
            {33,61,42}, {34,61,42}, {35,12,43}, {35,61,43}, {36,12,43},
            {36,60,43}, {37,12,43}, {37,12,44}, {37,60,43}, {37,60,44},
            {38,12,44}, {38,60,44}, {39,12,44}, {39,60,44}, {40,60,45},
            {41,60,45}, {42,13,46}, {43,13,46}, {43,59,46}, {44,13,46},
            {44,59,46}, {45,59,46}, {46,59,47}, {47,14,47}, {47,59,47},
            {48,14,48}, {48,28,49}, {48,29,49}, {48,30,49}, {48,31,49},
            {48,32,49}, {48,33,49}, {48,34,49}, {48,35,49}, {48,36,49},
            {48,37,49}, {48,38,49}, {48,39,49}, {48,40,49}, {48,41,49},
            {48,42,49}, {48,43,49}, {48,44,49}, {48,58,48}, {49,14,48},
            {49,47,49}, {49,48,49}, {49,58,48}, {50,14,48}, {50,15,48},
            {50,57,48}, {50,58,48},
        };
        TSet<FIntVector> Vicinity;for(const FIntVector& C:Intersecting)Vicinity.Add(C);
        for(auto It=PaneCells.CreateIterator();It;++It)
            if(!Vicinity.Contains(It.Key()))It.RemoveCurrent();
    }

    // Build this mask in the immutable mounted frames, independent of where
    // either bolster was placed on the supply rack. The interface window is
    // derived from the opposing hardware's actual CAD vertices on both sides.
    FIntVector SeatPortCell(const FVector& P)
    {
        constexpr double SizeCm=2.5;
        return FIntVector(FMath::FloorToInt(P.X/SizeCm),FMath::FloorToInt(P.Y/SizeCm),FMath::FloorToInt(P.Z/SizeCm));
    }

    bool CollectSeatPort(const TArray<UStaticMeshComponent*>& References,USceneComponent* Frame,TSet<FIntVector>& Band)
    {
        TSet<FIntVector> Occupied;
        for(const auto* Mesh:References)
        {
            const auto LOD=UFactoryCollisionShape::ReadableLOD0(Mesh->GetStaticMesh());
            if(!LOD)return false;
            const auto& V=LOD->VertexBuffers.PositionVertexBuffer;
            const FMatrix ToFrame=MeshToFrame(Mesh,Frame,true);
            for(uint32 I=0;I<V.GetNumVertices();++I)
                Occupied.Add(SeatPortCell(ToFrame.TransformPosition(FVector(V.VertexPosition(I)))));
        }
        for(const FIntVector& Key:Occupied)
            for(int I=-1;I<=1;++I)for(int J=-1;J<=1;++J)for(int K=-1;K<=1;++K)
                Band.Add(Key+FIntVector(I,J,K));
        return !Band.IsEmpty();
    }

    // A coarse shell hull can bridge a rear-floor recess even when none of
    // its source vertices are close to the moving bracket. Select whole
    // parent cells touched by either bracket's measured 5 cm last approach.
    bool CollectCarrierSeatCells(const TArray<UStaticMeshComponent*>& Metal,USceneComponent* Frame,
        const FVector& Origin,TSet<FIntVector>& Coarse,TSet<FIntVector>& Aperture)
    {
        for(auto* Mesh:Metal)
        {
            const auto LOD=UFactoryCollisionShape::ReadableLOD0(Mesh->GetStaticMesh());if(!LOD)return false;
            const FMatrix IntoBody=MeshToFrame(Mesh,Frame,true);
            const auto& Positions=LOD->VertexBuffers.PositionVertexBuffer;
            for(uint32 I=0;I<Positions.GetNumVertices();++I)
            {
                const FVector V=IntoBody.TransformPosition(FVector(Positions.VertexPosition(I)))-Origin;
                for(int32 Scale=0;Scale<2;++Scale)
                {
                    const double Cell=Scale?9.:18.;
                    auto& Cells=Scale?Aperture:Coarse;
                    const FVector Low=(V-FVector(5.))/Cell,High=(V+FVector(5.))/Cell;
                    for(int X=FMath::FloorToInt(Low.X);X<=FMath::FloorToInt(High.X);++X)
                        for(int Y=FMath::FloorToInt(Low.Y);Y<=FMath::FloorToInt(High.Y);++Y)
                            for(int Z=FMath::FloorToInt(Low.Z);Z<=FMath::FloorToInt(High.Z);++Z)Cells.Add(FIntVector(X,Y,Z));
                }
            }
        }
        return true;
    }

    // All calibrated clearance windows use the original source grid and
    // mounted orientation. An unrelated package, in-memory edit or moved
    // installation reference requires the general geometric calculation.
    bool MatchesMeasuredAsset(const UStaticMesh* Asset,const FMatrix& Transform,const FVector& GridOrigin)
    {
        static const TMap<FString,FString> SourcePackages={
            {TEXT("SM_CamryFull_Body_InterfaceReview_Paint_01"),TEXT("76fa6c74dab1adf4fc72ac235a26c5e0")},
            {TEXT("SM_CamryFull_Body_Review_Paint_01"),TEXT("07f25417bb6ea464366f6f4ea09b61a7")},
            {TEXT("SM_CamryFull_Body_Review_Paint_02"),TEXT("10631a59b7cebae272e9ecb60884fc30")},
            {TEXT("SM_CamryFull_Body_Review_Paint_03"),TEXT("e50d5d40fae684c0c80bdad8f496d001")},
            {TEXT("SM_CamryFull_Body_Review_Paint_04"),TEXT("81f65bf82f88a27792aabef2caccc7c2")},
            {TEXT("SM_CamryFull_Body_Review_Paint_05"),TEXT("712e0a2b00eac4e8b2ad22d5e0cdfa6f")},
            {TEXT("SM_CamryFull_Body_Review_Paint_06"),TEXT("2343f3903bad3535886b08c7bab6e095")},
            {TEXT("SM_CamryFull_Body_Review_Paint_07"),TEXT("1036fad7f39896d7524f656aa3b3c5de")},
            {TEXT("SM_CamryFull_Body_Review_Paint_08"),TEXT("a1c3c43ccc94aa9efc93e7ac03ba3f37")},
            {TEXT("SM_CamryFull_Body_Review_Paint_09"),TEXT("2343b9e6f0e697cb98bc0e0dea6f39f7")},
            {TEXT("SM_CamryFull_Body_Review_Paint_10"),TEXT("ff4a3a15ae187c927acdcafcc1c1161d")},
            {TEXT("SM_CamryFull_Body_Review_Paint_11"),TEXT("742825a1e632ed7162523d080da6b37f")},
            {TEXT("SM_CamryFull_RearGlass_Glass_01"),TEXT("55f5d7a9c263fc33e3a62a328a845fe8")},
            {TEXT("SM_CamryFull_RearGlass_Hidden_01"),TEXT("a7407fca1eb5ac84f79cf3670f145426")},
            {TEXT("SM_CamryFull_Windshield_Glass_01"),TEXT("1ff1bed902af63f660acd3cdcfe0f075")},
            {TEXT("SM_CamryFull_Windshield_Hidden_01"),TEXT("5f6cbb47074d005342f54a55abfe29f7")}
        };
        const FVector SourceOrigin(-471.2069,-91.32871,13.99433);
        const auto* Expected=SourcePackages.Find(Asset->GetName());
        if(!Expected||!FVector(Transform.TransformPosition(SourceOrigin)).Equals(GridOrigin,.02)||
            !FVector(Transform.TransformVector(FVector::ForwardVector)).Equals(FVector::ForwardVector,1.e-5)||
            !FVector(Transform.TransformVector(FVector::RightVector)).Equals(FVector::RightVector,1.e-5)||
            !FVector(Transform.TransformVector(FVector::UpVector)).Equals(FVector::UpVector,1.e-5))return false;
        if(FPlatformProperties::RequiresCookedData())
        {
            const FString Revision=GeometryRevision(Asset);
            const auto* Source=SourceRevisions.Find(Asset->GetPathName());
            return Source && Revision==Source->EditorKey && Source->PackageHash.Equals(*Expected,ESearchCase::IgnoreCase);
        }
        return PackageHash(Asset).Equals(*Expected,ESearchCase::IgnoreCase);
    }

    bool MatchesRearShelfSources(const TArray<UStaticMeshComponent*>& Meshes,USceneComponent* Frame,const FVector& GridOrigin)
    {
        static const TCHAR* const Sources[]={
            TEXT("SM_CamryFull_Body_Review_Paint_04"),TEXT("SM_CamryFull_Body_Review_Paint_06"),
            TEXT("SM_CamryFull_Body_Review_Paint_07"),TEXT("SM_CamryFull_Body_InterfaceReview_Paint_01")
        };
        for(const TCHAR* Source:Sources)
        {
            auto* const* Found=Meshes.FindByPredicate([&](const UStaticMeshComponent* M){return M->GetStaticMesh()->GetName()==Source;});
            if(!Found||!MatchesMeasuredAsset((*Found)->GetStaticMesh(),MeshToFrame(*Found,Frame),GridOrigin))return false;
        }
        return true;
    }

    // A repair below the sill, such as reassignment of the eight front-seat
    // pads, does not alter geometry at either glass flange. An unknown or
    // moved panel entering either window uses the full geometric fallback.
    bool MatchesGlazingSources(const TArray<UStaticMeshComponent*>& Panels,
        const TArray<UStaticMeshComponent*>& Panes,USceneComponent* Frame,const FVector& GridOrigin)
    {
        TArray<FBox,TInlineAllocator<4>> Windows;
        bool Front=false,Rear=false;
        for(const auto* Pane:Panes)
        {
            const UStaticMesh* Asset=Pane->GetStaticMesh();
            const FMatrix Transform=MeshToFrame(Pane,Frame,true);
            if(!MatchesMeasuredAsset(Asset,Transform,GridOrigin))
            {
                UE_LOG(LogTemp,Display,TEXT("CHAOS_GLAZING_PROFILE full_region pane=%s"),*Asset->GetPathName());
                return false;
            }
            const FString Name=Asset->GetName();
            Front|=Name.StartsWith(TEXT("SM_CamryFull_Windshield_"));
            Rear|=Name.StartsWith(TEXT("SM_CamryFull_RearGlass_"));
            const FBox B=Asset->GetBoundingBox().TransformBy(Transform);
            // Include both measured approaches, the flange parent cell (2.5
            // cm) and its margin (.5 cm). Both panes approach from above.
            Windows.Add(FBox(B.Min-FVector(12,12,4),B.Max+FVector(12,12,12)));
        }
        if(!Front||!Rear)return false;
        for(const auto* Panel:Panels)
        {
            const UStaticMesh* Asset=Panel->GetStaticMesh();
            const FMatrix Transform=MeshToFrame(Panel,Frame);
            const FBox Bounds=Asset->GetBoundingBox().TransformBy(Transform);
            if(Windows.ContainsByPredicate([&](const FBox& Window){return Window.Intersect(Bounds);})&&
                !MatchesMeasuredAsset(Asset,Transform,GridOrigin))
            {
                UE_LOG(LogTemp,Display,TEXT("CHAOS_GLAZING_PROFILE full_region panel=%s"),*Asset->GetPathName());
                return false;
            }
        }
        return true;
    }

    bool HasSpatialVolume(const TArray<FVector>& Points)
    {
        if(Points.Num()<4)return false;
        const FVector Origin=Points[0];FVector Edge=FVector::ZeroVector,Normal=FVector::ZeroVector;
        for(const FVector& P:Points)
            if((P-Origin).SizeSquared()>Edge.SizeSquared())Edge=P-Origin;
        for(const FVector& P:Points)
        {
            const FVector N=FVector::CrossProduct(Edge,P-Origin);
            if(N.SizeSquared()>Normal.SizeSquared())Normal=N;
        }
        // Below the clipping grid quantum, even a nonzero double-precision tetrahedron
        // can collapse in the float Chaos hull. Merge only when an adjacent hull
        // covers every source point to the same 0.001 cm bound.
        const double PlaneEpsilon=Normal.Size()*0.001;
        for(const FVector& P:Points)
            if(FMath::Abs(FVector::DotProduct(Normal,P-Origin))>PlaneEpsilon)return true;
        return false;
    }

    // Grid clipping can leave an isolated edge with two skin points at each
    // end. Four coplanar points have no rigid volume. Retain every vertex in
    // a volumetric neighbour only if every point lies within one grid
    // quantization unit of one of that neighbour's original vertices. Thus
    // the merged support function can grow by at most 0.001 cm in any direction.
    int32 JoinBoundaryFragments(TArray<TArray<FVector>>& Hulls)
    {
        constexpr double MaxGap=0.001;
        TBitArray<> Solid(false,Hulls.Num());
        TArray<int32> Fragments;
        for(int32 I=0;I<Hulls.Num();++I)
        {
            Solid[I]=HasSpatialVolume(Hulls[I]);
            if(!Solid[I])Fragments.Add(I);
        }
        if(Fragments.IsEmpty())return 0;
        TArray<FBox> NeighbourBounds;NeighbourBounds.Reserve(Hulls.Num());
        for(const auto& H:Hulls)NeighbourBounds.Add(FBox(H).ExpandBy(MaxGap));
        TArray<TPair<int32,int32>> Transfers;
        for(const int32 Fragment:Fragments)
        {
            if(Hulls[Fragment].IsEmpty())continue;
            int32 Neighbour=INDEX_NONE;double BestSquared=MaxGap*MaxGap;
            for(int32 I=0;I<Hulls.Num();++I)
            {
                if(!Solid[I]||!NeighbourBounds[I].IsInsideOrOn(Hulls[Fragment][0]))continue;
                double WorstSquared=0.;
                for(const FVector& P:Hulls[Fragment])
                {
                    double NearestSquared=TNumericLimits<double>::Max();
                    for(const FVector& V:Hulls[I])NearestSquared=FMath::Min(NearestSquared,FVector::DistSquared(P,V));
                    WorstSquared=FMath::Max(WorstSquared,NearestSquared);
                    if(WorstSquared>BestSquared)break;
                }
                if(WorstSquared<=BestSquared){BestSquared=WorstSquared;Neighbour=I;}
            }
            if(Neighbour!=INDEX_NONE)Transfers.Emplace(Fragment,Neighbour);
        }
        // Decide all transfers against the original vertex clouds to keep
        // the error bound independent of how many pieces meet at the seam.
        for(const auto& T:Transfers)
        {
            for(const FVector& P:Hulls[T.Key])Hulls[T.Value].AddUnique(P);
            Hulls[T.Key].Reset();
        }
        if(!Transfers.IsEmpty())Hulls.RemoveAll([](const TArray<FVector>& H){return H.IsEmpty();});
        return Transfers.Num();
    }

    FString JoinedKey(const FString& Key)
    {
        return FMD5::HashAnsiString(*(Key+TEXT("/joined-boundary-fragments-v2")));
    }

    enum class ERailFit:uint8 { None,Body,Left,Right };

    ERailFit FrontRailFit(const FString& Key)
    {
        if(Key.Equals(TEXT("0f180b916bbe1c02b988af1822c65815"),ESearchCase::IgnoreCase))return ERailFit::Body;
        if(Key.Equals(TEXT("a25cfc419e54664af527b5fdfd5d540b"),ESearchCase::IgnoreCase))return ERailFit::Left;
        if(Key.Equals(TEXT("78f4b0be00a8a421a1089adb1ecc0585"),ESearchCase::IgnoreCase))return ERailFit::Right;
        return ERailFit::None;
    }

    bool NeedsFrontRailFit(ERailFit Kind,const FBox& Patch)
    {
        if(Kind==ERailFit::None||Patch.Min.Z>32.54||Patch.Max.Z<16.99||
            Patch.Min.X>-183.16||Patch.Max.X<-255.27)return false;
        // Mounted Camry CAD (cm). Every box is a source hull that blocked the
        // final measured pitch and lowering sweep after ownership of the eight
        // attachment pads was corrected. Only its source triangles are re-cut.
        struct FRegion {ERailFit Kind;double X0,Y0,Z0,X1,Y1,Z1;};
        static constexpr FRegion Regions[]={
            {ERailFit::Body,-201.257301,-19.381541,18.537456,-183.165740,-1.287033,32.054303},
            {ERailFit::Body,-219.249271,-19.386073,18.563065,-201.156508,-1.287204,32.054284},
            {ERailFit::Body,-255.251780,-62.503327,17.308882,-237.162875,-55.283545,25.027581},
            {ERailFit::Body,-255.260519,-19.371326,17.151413,-237.163272,-1.278691,32.053831},
            {ERailFit::Body,-255.260984,-1.378728,16.996013,-237.163437,16.725821,32.054092},
            {ERailFit::Body,-219.247159,-1.370215,19.271071,-201.155863,16.724065,32.054321},
            {ERailFit::Body,-201.257946,-1.370387,19.264708,-183.165133,16.724967,32.054324},
            {ERailFit::Body,-255.254067,52.626855,17.389177,-237.163759,62.470684,25.149117},
            {ERailFit::Left,-249.070376,-21.059904,24.453674,-240.983270,-17.932780,32.325880},
            {ERailFit::Left,-249.842720,-19.705384,24.454742,-248.988225,-17.951741,24.667094},
            {ERailFit::Left,-249.814029,-18.033796,24.437514,-248.988126,-16.431897,24.681634},
            {ERailFit::Left,-249.070475,-18.052757,24.413574,-240.983088,-13.482417,32.514203},
            {ERailFit::Left,-247.995210,-61.975123,24.637427,-240.972119,-57.942095,32.515422},
            {ERailFit::Left,-201.079505,-19.794916,29.149544,-198.153677,-17.935484,30.719398},
            {ERailFit::Left,-201.082229,-18.050053,28.847214,-197.460724,-13.416882,30.659780},
            {ERailFit::Left,-207.265696,-18.049502,29.176089,-200.976372,-13.569853,32.527097},
            {ERailFit::Right,-249.070475,13.482417,24.413574,-240.983088,20.518689,32.514203},
            {ERailFit::Right,-247.078116,60.411331,24.711991,-240.972119,61.975123,32.514803},
            {ERailFit::Right,-247.994782,55.476688,24.652307,-240.971573,60.526171,32.515425},
            {ERailFit::Right,-207.265696,13.569853,29.176089,-200.976372,20.526477,32.527097},
            {ERailFit::Right,-201.082229,13.416882,28.847215,-197.460724,19.794916,30.719398}
        };
        for(const auto& R:Regions)
            if(R.Kind==Kind&&Patch.Min.X<=R.X1&&Patch.Max.X>=R.X0&&Patch.Min.Y<=R.Y1&&Patch.Max.Y>=R.Y0&&
                Patch.Min.Z<=R.Z1&&Patch.Max.Z>=R.Z0)return true;
        return false;
    }

    void StoreGeometry(FString Key, UBodySetup* Setup)
    {
        if(CookedGeometry.Num()>=128)
            for(auto It=CookedGeometry.CreateIterator();It;++It)
                if(!It.Value().IsValid())It.RemoveCurrent();
        if (FactoryBakedCollision::IsBaking() && !FactoryBakedCollision::Write(Key, *Setup))
            UE_LOG(LogTemp, Error, TEXT("FACTORY_COLLISION_BAKE_FAILED key=%s"), *Key);
        CookedGeometry.Add(MoveTemp(Key),Setup);
    }
}

bool UFactoryCollisionShape::ExportMeshRevisions()
{
    if(!CollectSourceRevisions() || SourceRevisions.IsEmpty())return false;
    TArray<FString> Names,Rows;
    SourceRevisions.GetKeys(Names);
    Names.Sort();
    for(const auto& Name:Names)
    {
        const auto& S=SourceRevisions.FindChecked(Name);
        Rows.Add(Name+TEXT("\t")+S.Content+TEXT("\t")+S.EditorKey+TEXT("\t")+S.PackageHash);
    }
    const FString Dir=FPaths::ProjectSavedDir()/TEXT("FactoryBake/Collision");
    return IFileManager::Get().MakeDirectory(*Dir,true) && FFileHelper::SaveStringArrayToFile(Rows,*(Dir/TEXT("MeshRevisions.tsv")),FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
}

bool UFactoryCollisionShape::MatchesSourceGeometry(const FGuid& Expected,const FGuid& Stored)
{
    if(Expected==Stored)return true;
    FGuid Repaired;
    return FGuid::ParseExact(JoinedKey(Stored.ToString(EGuidFormats::Digits).ToLower()),EGuidFormats::Digits,Repaired) && Repaired==Expected;
}

bool UFactoryCollisionShape::RestoreGeometry(const FString& Key)
{
    if(Key.IsEmpty())return false;
    if(auto* Cached=CookedGeometry.FindRef(Key).Get())
    {
        bMeshGeometry=true;bUseArchetypeBodySetup=false;ShapeBodySetup=Cached;
        RecreatePhysicsState();return true;
    }
    if (!FactoryBakedCollision::IsBaking())
    {
        auto* Baked = NewObject<UBodySetup>(this, NAME_None, RF_Transient);
        if (FactoryBakedCollision::Load(Key, *Baked))
        {
            StoreGeometry(Key, Baked);
            UseCookedProductShape(Baked);
            return true;
        }
    }
    const FString Corrected=JoinedKey(Key);
    if(ReadHullFile(Corrected,ConvexHulls)&&CookGeometry(Corrected,false))
    {
        StoreGeometry(Key,ShapeBodySetup);
        UE_LOG(LogTemp,Display,TEXT("CHAOS_BOUNDARY_CACHE original=%s key=%s"),*Key,*Corrected);
        return true;
    }
    if(!ReadHullFile(Key,ConvexHulls))return false;
    return CookGeometry(Key,false);
}

bool UFactoryCollisionShape::CookGeometry(const FString& Key,bool SaveSource)
{
    if(ConvexHulls.IsEmpty())return false;
    FactoryBakedCollision::RecordCook();
    const int32 Joined=JoinBoundaryFragments(ConvexHulls);
    const FString NativeKey=Joined&&!Key.IsEmpty()?JoinedKey(Key):Key;
    if(!FactoryBakedCollision::IsBaking() && (SaveSource||Joined) && !NativeKey.IsEmpty())WriteHullFile(NativeKey,ConvexHulls);
    if(Joined)UE_LOG(LogTemp,Display,TEXT("CHAOS_BOUNDARY_JOIN original=%s key=%s fragments=%d hulls=%d"),
        *Key,*NativeKey,Joined,ConvexHulls.Num());
    // UE's editor DDC incorporates BodySetupGuid. Newly generated transient
    // object names would miss an otherwise identical native Chaos cook.
#if WITH_EDITOR
    ShapeBodySetup=NewObject<UBodySetup>(GetTransientPackage(),NAME_None,RF_Transient);
#else
    // Runtime-only cooking distinguishes a game body by its outer's world.
    ShapeBodySetup=NewObject<UBodySetup>(this,NAME_None,RF_Transient);
#endif
    FGuid GeometryGuid;
    if(FGuid::ParseExact(NativeKey,EGuidFormats::Digits,GeometryGuid))ShapeBodySetup->BodySetupGuid=GeometryGuid;
    bMeshGeometry=true;bHullDirty=true;UpdateBodySetup();
    ConvexHulls.Empty();
    if(!ShapeBodySetup||ShapeBodySetup->bFailedToCreatePhysicsMeshes)return false;
    for(const auto& Hull:ShapeBodySetup->AggGeom.ConvexElems)
        if(!Hull.GetChaosConvexMesh())return false;
    if(!Key.IsEmpty())StoreGeometry(Key,ShapeBodySetup);
    RecreatePhysicsState();return true;
}

void UFactoryCollisionShape::UseCookedProductShape(UBodySetup* Setup)
{
    check(Setup && !Setup->AggGeom.ConvexElems.IsEmpty());
    bMeshGeometry=true;
    bUseArchetypeBodySetup=false;
    ShapeBodySetup=Setup;
    bHullDirty=false;
    RecreatePhysicsState();
}

void UFactoryCollisionShape::UpdateBodySetup()
{
    if(!bMeshGeometry){Super::UpdateBodySetup();return;}
    if(!bHullDirty&&ShapeBodySetup)return;
    if(!ShapeBodySetup)return;
    bUseArchetypeBodySetup=false;
    ShapeBodySetup->CollisionTraceFlag=CTF_UseSimpleAsComplex;
    ShapeBodySetup->AggGeom.ConvexElems.Reserve(ConvexHulls.Num());
    for(auto& Vertices:ConvexHulls)
    {FKConvexElem Hull;Hull.VertexData=MoveTemp(Vertices);Hull.UpdateElemBox();ShapeBodySetup->AggGeom.ConvexElems.Add(MoveTemp(Hull));}
    ShapeBodySetup->CreatePhysicsMeshes();bHullDirty=false;
}

bool UFactoryCollisionShape::UseComponentHulls(USceneComponent* Visual,const FBox& LocalBounds,bool IncludeChildren)
{
    if(!Visual||!LocalBounds.IsValid)return false;
    // For an end effector made from separate convex pads/plate/flange, retain
    // each visible component's volume. A union AABB fills the empty space
    // between fingers and spuriously traps a mounted part during withdrawal.
    TArray<TArray<FVector>> Hulls;
    // Visuals are attached directly to their owning joint. Recursing here
    // includes the meshes of every downstream link in the parent's inertia.
    TArray<UStaticMeshComponent*> Meshes;
    TArray<USceneComponent*> Children;
    Visual->GetChildrenComponents(IncludeChildren,Children);
    for(auto* Child:Children)if(auto* Mesh=Cast<UStaticMeshComponent>(Child))
        if(Mesh->GetStaticMesh()&&Mesh->IsVisible()&&!Mesh->bHiddenInGame)Meshes.Add(Mesh);
    if(Meshes.IsEmpty())return false;
    const FString Key=ShapeKey(Meshes,Visual,LocalBounds,0,false,0);
    if(RestoreGeometry(Key))return true;
    for(auto* Mesh:Meshes)
    {
        const auto LOD=ReadableLOD0(Mesh->GetStaticMesh());if(!LOD)return false;
        const auto& Positions=LOD->VertexBuffers.PositionVertexBuffer;
        if(Positions.GetNumVertices()<4)return false;
        const FMatrix IntoVisual=Mesh->GetComponentTransform().ToMatrixWithScale()*Visual->GetComponentTransform().ToInverseMatrixWithScale();
        TMap<FIntVector,FVector> Unique;
        for(uint32 I=0;I<Positions.GetNumVertices();++I)
        {
            const FVector P=IntoVisual.TransformPosition(FVector(Positions.VertexPosition(I)))-LocalBounds.GetCenter();
            Unique.FindOrAdd(FIntVector(FMath::RoundToInt(P.X*100),FMath::RoundToInt(P.Y*100),FMath::RoundToInt(P.Z*100)))=P;
        }
        if(Unique.Num()>=4)Unique.GenerateValueArray(Hulls.AddDefaulted_GetRef());
    }
    if(Hulls.IsEmpty())return false;
    ConvexHulls=MoveTemp(Hulls);return CookGeometry(Key,true);
}

bool UFactoryCollisionShape::UseSurfaceSections(USceneComponent* Visual,const FBox& LocalBounds,double BaseCell,bool SplitX,double HalfThickness,const TArray<USceneComponent*>* SourceRoots,EFactorySurfaceProfile Profile,const TArray<USceneComponent*>* ReferenceRoots,const FBox& CushionInterface)
{
    if(!Visual||!LocalBounds.IsValid||!FMath::IsFinite(BaseCell)||BaseCell<=0||!FMath::IsFinite(HalfThickness)||HalfThickness<=0)return false;
    // A wrapped bumper / running gear is concave. Clip triangles into spatial
    // cells before convex cooking; running gear also subdivides X to avoid
    // spanning empty wheel-arch space. The two-sided numerical skin is a
    // collision approximation, never material thickness or a shell stress model.
    TMap<FIntVector,TMap<FIntVector,FVector>> Sections;
    using FPolygon=TArray<FVector,TInlineAllocator<16>>;
    auto Clip=[](const FPolygon& Polygon,int Axis,double Limit,bool KeepAbove)
    {
        FPolygon Result;if(Polygon.IsEmpty())return Result;
        FVector Previous=Polygon.Last();double DP=(Previous[Axis]-Limit)*(KeepAbove?1:-1);
        for(FVector Point:Polygon)
        {
            const double D=(Point[Axis]-Limit)*(KeepAbove?1:-1);
            if((D>=0)!=(DP>=0))Result.Add(FMath::Lerp(Previous,Point,DP/(DP-D)));
            if(D>=0)Result.Add(Point);Previous=Point;DP=D;
        }
        return Result;
    };
    TArray<UStaticMeshComponent*> Meshes;
    auto Collect=[](USceneComponent* Root,TArray<UStaticMeshComponent*>& Out)
    {
        TArray<USceneComponent*> Components;
        Root->GetChildrenComponents(true,Components);
        Components.Add(Root);
        for(auto* C:Components)if(auto* M=Cast<UStaticMeshComponent>(C))
            if(M->GetStaticMesh()&&M->IsVisible()&&!M->bHiddenInGame)Out.AddUnique(M);
    };
    if(SourceRoots){for(auto* Root:*SourceRoots)if(Root)Collect(Root,Meshes);}
    else Collect(Visual,Meshes);
    if(Meshes.IsEmpty())return false;
    FString Key=ShapeKey(Meshes,Visual,LocalBounds,BaseCell,SplitX,HalfThickness,Profile);
    TArray<UStaticMeshComponent*> References;
    if(ReferenceRoots)for(auto* Root:*ReferenceRoots)if(Root)Collect(Root,References);
    const bool SeatProfile=Profile==EFactorySurfaceProfile::RearSeatPort;
    TArray<UStaticMeshComponent*> BolsterMetal;
    if(Profile==EFactorySurfaceProfile::BodyShell)
        References.RemoveAll([&](UStaticMeshComponent* M)
        {
            const auto* Module=Cast<AVehicleProcessModule>(M->GetOwner());
            if(!Module||!Module->ModuleId.ToString().StartsWith(TEXT("Seat_Rear_Bolster_")))return false;
            if(!M->GetStaticMesh()->GetName().EndsWith(TEXT("_Seat")))BolsterMetal.Add(M);
            return true;
        });
    if(SeatProfile)
        References.RemoveAll([](const UStaticMeshComponent* M){return M->GetStaticMesh()->GetName().EndsWith(TEXT("_Seat"));});
    bool MeasuredCamry=false;
    if(!References.IsEmpty()&&!Key.IsEmpty())
    {
        const FString Reference=ShapeKey(References,Visual,LocalBounds,BaseCell,SplitX,HalfThickness,Profile,true);
        if(Reference.IsEmpty())Key.Reset();
        else
        {
            const FString Combined=Key+(SeatProfile?TEXT("/metal-seat-port-v2/"):TEXT("/glass-flanges-v3/"))+Reference;
            FTCHARToUTF8 Bytes(*Combined);
            Key=FMD5::HashBytes(reinterpret_cast<const uint8*>(Bytes.Get()),Bytes.Length());
            MeasuredCamry=Key.Equals(TEXT("eda53a4235c877c78af062a6724339bb"),ESearchCase::IgnoreCase);
            if(MeasuredCamry)Key=FMD5::HashAnsiString(*(Key+TEXT("/sparse-flanges-v2")));
        }
    }
    if(!BolsterMetal.IsEmpty()&&!Key.IsEmpty())
    {
        const FString MetalKey=ShapeKey(BolsterMetal,Visual,LocalBounds,BaseCell,SplitX,HalfThickness,Profile,true);
        Key=MetalKey.IsEmpty()?FString():FMD5::HashAnsiString(*(Key+TEXT("/carrier-seat-port-v3/")+MetalKey));
    }
    const bool CheckWindowSources=!MeasuredCamry&&Profile==EFactorySurfaceProfile::BodyShell&&!References.IsEmpty();
    if(CheckWindowSources&&!Key.IsEmpty())Key=FMD5::HashAnsiString(*(Key+TEXT("/glazing-window-sources-v1")));
    const bool HingeProfile=Meshes.ContainsByPredicate([](const UStaticMeshComponent* Mesh)
        {return FactoryHingeClearance::IsCamryDoorOrBody(Mesh->GetStaticMesh()->GetName());});
    if(HingeProfile&&!Key.IsEmpty())Key=FMD5::HashAnsiString(*(Key+TEXT("/hinge-knuckles-v1")));
    const bool BackrestFit=Meshes.ContainsByPredicate([](const UStaticMeshComponent* M)
        { return FactoryRearSeatFit::UsesBackrestPort(M->GetStaticMesh()->GetName()); });
    if(BackrestFit&&!Key.IsEmpty())Key=FMD5::HashAnsiString(*(Key+TEXT("/backrest-interfaces-v2")));
    const bool LeftBackrestFit=Meshes.ContainsByPredicate([](const UStaticMeshComponent* M)
        {return FactoryRearSeatFit::UsesLeftBackrestFit(M->GetStaticMesh()->GetName());});
    if(LeftBackrestFit&&!Key.IsEmpty())Key=FMD5::HashAnsiString(*(Key+TEXT("/left-backrest-return-v1")));
    const bool DoorFit=Meshes.ContainsByPredicate([](const UStaticMeshComponent* M)
        {return FactoryDoorSurfaceFit::KindFor(M->GetStaticMesh()->GetName())!=FactoryDoorSurfaceFit::EKind::None;});
    if(DoorFit&&!Key.IsEmpty())Key=FMD5::HashAnsiString(*(Key+TEXT("/camry-door-clearance-v1")));
    const ERailFit RailFit=FrontRailFit(Key);
    if(RailFit!=ERailFit::None)Key=FMD5::HashAnsiString(*(Key+TEXT("/camry-front-seat-rails-v1")));
    if(!Key.IsEmpty()&&CushionInterface.IsValid)
        Key=FMD5::HashAnsiString(*(Key+TEXT("/rear-cushion-interface-v3/")+CushionInterface.ToString()));
    if(!Key.IsEmpty()&&SeatProfile&&CushionInterface.IsValid)
        Key=FMD5::HashAnsiString(*(Key+TEXT("/bolster-cushion-facets-v1")));
    const bool HasCushionPocket=Meshes.ContainsByPredicate([](const UStaticMeshComponent* M)
    {
        const FString N=M->GetStaticMesh()->GetName();
        return N.StartsWith(TEXT("SM_Seat_Rear_"))&&!N.StartsWith(TEXT("SM_Seat_Rear_Fixtures"));
    });
    if(!Key.IsEmpty()&&HasCushionPocket)Key=FMD5::HashAnsiString(*(Key+TEXT("/source-cushion-pocket-v1")));
    if(!Key.IsEmpty()&&Meshes.ContainsByPredicate([](const UStaticMeshComponent* M)
        {return M->GetStaticMesh()->GetName().StartsWith(TEXT("SM_Seat_Rear_Back_"));}))
        Key=FMD5::HashAnsiString(*(Key+TEXT("/centre-backrest-seam-v1")));
    if(!Key.IsEmpty()&&Meshes.ContainsByPredicate([](const UStaticMeshComponent* M)
        {const auto N=M->GetStaticMesh()->GetName();return N.StartsWith(TEXT("SM_Seat_Rear_Back_R"))||N.StartsWith(TEXT("SM_Seat_Rear_Bolster_R"));}))
        Key=FMD5::HashAnsiString(*(Key+TEXT("/outboard-backrest-seam-v1")));
    if(DoorFit||BackrestFit||SeatProfile||Profile==EFactorySurfaceProfile::TrunkGlazingReturn||SourceRoots||RailFit!=ERailFit::None)
    {
        const auto* ModuleOwner=Cast<AVehicleProcessModule>(Visual->GetOwner());
        UE_LOG(LogTemp,Display,TEXT("CHAOS_COLLISION_SOURCE owner=%s part=%s key=%s root=%s"),
            *Visual->GetOwner()->GetName(),ModuleOwner?*ModuleOwner->ModuleId.ToString():TEXT("vehicle"),*Key,*Visual->GetName());
    }
    if(RestoreGeometry(Key))return true;
    TSet<FIntVector> Flanges;
    TMap<FIntVector,uint8> PaneCells;
    TSet<FIntVector> SeatBand;
    if(SeatProfile)
    {
        if(!CollectSeatPort(References,Visual,SeatBand))return false;
    }
    else if(!CollectGlazingFlanges(References,Visual,LocalBounds.Min,Flanges,PaneCells))return false;
    const bool MeasuredWindows=MeasuredCamry||(CheckWindowSources&&MatchesGlazingSources(Meshes,References,Visual,LocalBounds.Min));
    if(MeasuredWindows)RestrictMeasuredFlanges(PaneCells);
    if(CheckWindowSources)UE_LOG(LogTemp,Display,TEXT("CHAOS_GLAZING_PROFILE measured=%d flange_cells=%d"),MeasuredWindows,PaneCells.Num());
    TSet<FIntVector> CarrierCoarse,CarrierAperture;
    if(!CollectCarrierSeatCells(BolsterMetal,Visual,LocalBounds.Min,CarrierCoarse,CarrierAperture))return false;
    const bool MeasuredShelf=!BolsterMetal.IsEmpty()&&(MeasuredCamry||MatchesRearShelfSources(Meshes,Visual,LocalBounds.Min));
    const FVector Center=LocalBounds.GetCenter(),Extent=LocalBounds.GetExtent();
    double SkinCenterOffset=0.,FacetSkin=HalfThickness;
    auto AddPolygon=[&](const FIntVector& Address,const FPolygon& Polygon,const FVector& Normal)
    {
        if(Polygon.Num()<3)return;
        auto& Points=Sections.FindOrAdd(Address);
        for(FVector P:Polygon)for(double Sign:{-1.,1.})
        {
            const FVector V=P-Center+Normal*(Sign*FacetSkin+SkinCenterOffset);
            Points.FindOrAdd(FIntVector(FMath::RoundToInt(V.X*1000),FMath::RoundToInt(V.Y*1000),FMath::RoundToInt(V.Z*1000)))=V;
        }
    };
    auto Subdivide=[&](const FPolygon& Polygon,const FVector& Corner,double Size,int32 Count,auto Visit)
    {
        if(Polygon.Num()<3)return;
        const double Step=Size/Count;
        FBox Bounds(ForceInit);for(const FVector& P:Polygon)Bounds+=P;
        FIntVector First,Last;
        for(int Axis=0;Axis<3;++Axis)
        {
            First[Axis]=FMath::Clamp(FMath::FloorToInt((Bounds.Min[Axis]-Corner[Axis])/Step),0,Count-1);
            Last[Axis]=FMath::Clamp(FMath::FloorToInt((Bounds.Max[Axis]-Corner[Axis])/Step),0,Count-1);
        }
        for(int X=First.X;X<=Last.X;++X)for(int Y=First.Y;Y<=Last.Y;++Y)for(int Z=First.Z;Z<=Last.Z;++Z)
        {
            const FIntVector Child(X,Y,Z);auto Sub=Polygon;
            for(int Axis=0;Axis<3;++Axis)if(First[Axis]!=Last[Axis])
            {
                const double Lower=Corner[Axis]+Child[Axis]*Step;
                Sub=Clip(Sub,Axis,Lower,true);Sub=Clip(Sub,Axis,Lower+Step,false);
            }
            if(Sub.Num()>=3)Visit(Child,Sub);
        }
    };
    for(int32 MeshIndex=0;MeshIndex<Meshes.Num();++MeshIndex)
    {
        auto* Mesh=Meshes[MeshIndex];
        const auto LOD=ReadableLOD0(Mesh->GetStaticMesh());if(!LOD)return false;
        const auto& Positions=LOD->VertexBuffers.PositionVertexBuffer;
        const auto Indices=LOD->IndexBuffer.GetArrayView();if(Indices.Num()==0)return false;
        const FMatrix IntoVisual=Mesh->GetComponentTransform().ToMatrixWithScale()*Visual->GetComponentTransform().ToInverseMatrixWithScale();
        const FString AssetName=Mesh->GetStaticMesh()->GetName();
        const auto DoorKind=FactoryDoorSurfaceFit::KindFor(AssetName);
        const auto* Module=Cast<AVehicleProcessModule>(Mesh->GetOwner());
        const bool BolsterHardware=SeatProfile&&Module&&Module->ModuleId.ToString().StartsWith(TEXT("Seat_Rear_Bolster_"))&&!AssetName.EndsWith(TEXT("_Seat"));
        const bool HingeMesh=HingeProfile&&FactoryHingeClearance::IsCamryDoorOrBody(AssetName);
        TArray<FVector> Local;
        Local.Reserve(Positions.GetNumVertices());
        for(uint32 Index=0;Index<Positions.GetNumVertices();++Index)
            Local.Add(IntoVisual.TransformPosition(FVector(Positions.VertexPosition(Index))));
        const bool BackrestMesh=FactoryRearSeatFit::UsesBackrestPort(AssetName);
        const bool LeftBackrestMesh=FactoryRearSeatFit::UsesLeftBackrestFit(AssetName);
        const bool LeftFoam=AssetName==TEXT("SM_Seat_Rear_Back_L_Seat");
        const bool PocketMesh=HasCushionPocket&&AssetName.StartsWith(TEXT("SM_Seat_Rear_"))&&
            !AssetName.StartsWith(TEXT("SM_Seat_Rear_Fixtures"));
        const bool PocketFoam=PocketMesh&&AssetName.EndsWith(TEXT("_Seat"));
        double FoamInwardOffset=0.;
        if(PocketFoam||LeftFoam||FactoryRearSeatFit::ClosedFoamAtRightSeam(AssetName))
        {
            // A closed, volumetric foam part has its physical boundary at its
            // exterior surface. Determine winding after the import transform.
            double SignedVolume6=0.;
            const FVector Origin=Local[0];
            for(int32 I=0;I+2<Indices.Num();I+=3)
                SignedVolume6+=FVector::Triple(Local[Indices[I]]-Origin,Local[Indices[I+1]]-Origin,Local[Indices[I+2]]-Origin);
            if(FMath::IsNearlyZero(SignedVolume6))return false;
            FoamInwardOffset=SignedVolume6>0.?-HalfThickness:HalfThickness;
        }
        // In the Camry CAD the tire axis is Y. Use this profile only for a
        // rubber tire of that orientation. Other wheel meshes retain the grid,
        // including the metal web, hub bore and local lug-hole geometry.
        const bool Tire=Profile==EFactorySurfaceProfile::Wheel&&Mesh->GetStaticMesh()->GetName().Contains(TEXT("Rubber"))
            &&Extent.Y<.55*FMath::Min(Extent.X,Extent.Z)&&FMath::Abs(Extent.X-Extent.Z)<.1*Extent.X;
        for(int T=0;T+2<Indices.Num();T+=3)
        {
            FPolygon Triangle;FBox TriangleBounds(ForceInit);
            for(int K=0;K<3;++K){const FVector V=Local[Indices[T+K]];Triangle.Add(V);TriangleBounds+=V;}
            const FVector Normal=FVector::CrossProduct(Triangle[1]-Triangle[0],Triangle[2]-Triangle[0]).GetSafeNormal();if(Normal.IsNearlyZero())continue;
            bool BackrestPort=false;
            SkinCenterOffset=0.;
            FacetSkin=HalfThickness;
            if(PocketMesh)
            {
                FBox SourceFacet(ForceInit);
                for(int K=0;K<3;++K)SourceFacet+=FVector(Positions.VertexPosition(Indices[T+K]));
                if(FactoryRearSeatFit::CushionPocket(SourceFacet) ||
                    (AssetName.StartsWith(TEXT("SM_Seat_Rear_Back_"))&&FactoryRearSeatFit::BackrestCentreSeam(SourceFacet)) ||
                    ((AssetName.StartsWith(TEXT("SM_Seat_Rear_Back_R"))||AssetName.StartsWith(TEXT("SM_Seat_Rear_Bolster_R")))&&
                        FactoryRearSeatFit::RightBolsterSeam(SourceFacet)))
                {
                    FacetSkin=FMath::Min(HalfThickness,.01);
                    if(PocketFoam)SkinCenterOffset=FMath::Sign(FoamInwardOffset)*FacetSkin;
                    AddPolygon(FIntVector(-4096-MeshIndex,T,0),Triangle,Normal);
                    continue;
                }
            }
            if(BackrestMesh)
            {
                FBox AssetBox(ForceInit);
                for(int K=0;K<3;++K)AssetBox+=FVector(Positions.VertexPosition(Indices[T+K]));
                BackrestPort=FactoryRearSeatFit::NearInterface(AssetBox);
                const bool InnerSkin=LeftFoam&&FactoryRearSeatFit::LeftFoamSurface(AssetBox);
                if(InnerSkin||(!LeftFoam&&BackrestPort))SkinCenterOffset=FoamInwardOffset;
                if(FactoryRearSeatFit::NeedsIndividualFacets(AssetBox)||InnerSkin||
                    (LeftBackrestMesh&&FactoryRearSeatFit::LeftBracketReturn(AssetBox)))
                {
                    AddPolygon(FIntVector(-4096-MeshIndex,T,0),Triangle,Normal);
                    continue;
                }
            }
            if(Tire)
            {
                // All measured tire CAD facets span <3.5 degrees. Separate
                // axial strips retain the open inner bead and both sidewalls.
                // Group complete triangles so the original surface has no seams.
                const FVector Mid=(Triangle[0]+Triangle[1]+Triangle[2])/3-Center;
                const double Angle=FMath::Atan2(Mid.Z,Mid.X)+UE_PI;
                constexpr int32 Sectors=48,Strips=4;
                const int32 Sector=FMath::FloorToInt(Angle*Sectors/(2*UE_PI))%Sectors;
                const double Step=2*Extent.Y/Strips;
                const int32 First=FMath::Clamp(FMath::FloorToInt((TriangleBounds.Min.Y-LocalBounds.Min.Y)/Step),0,Strips-1);
                const int32 Last=FMath::Clamp(FMath::FloorToInt((TriangleBounds.Max.Y-LocalBounds.Min.Y)/Step),0,Strips-1);
                for(int32 Strip=First;Strip<=Last;++Strip)
                {
                    auto Polygon=Triangle;
                    if(First!=Last)
                    {
                        Polygon=Clip(Polygon,1,LocalBounds.Min.Y+Strip*Step,true);
                        Polygon=Clip(Polygon,1,LocalBounds.Min.Y+(Strip+1)*Step,false);
                    }
                    AddPolygon(FIntVector(-1-Sector,Strip,0),Polygon,Normal);
                }
                continue;
            }
            // Door pillars, roof/sill edges and glass rebates bound the swept
            // installation paths. Retain the reference shell resolution there.
            const FVector Pos=TriangleBounds.GetCenter()-Center;
            const bool Aperture=Profile==EFactorySurfaceProfile::BodyShell&&
                ((FMath::Abs(Pos.Y)>.68*Extent.Y&&FMath::Abs(Pos.X)<.76*Extent.X)||Pos.Z>.26*Extent.Z);
            const bool WheelHub=Profile==EFactorySurfaceProfile::Axle&&FMath::Abs(Pos.Y)>.72*Extent.Y;
            const bool Flange=!Flanges.IsEmpty()&&(Flanges.Contains(FlangeCell(TriangleBounds.GetCenter()))||
                Flanges.Contains(FlangeCell(Triangle[0]))||Flanges.Contains(FlangeCell(Triangle[1]))||Flanges.Contains(FlangeCell(Triangle[2])));
            const bool SeatPort=SeatProfile&&(SeatBand.Contains(SeatPortCell(TriangleBounds.GetCenter()))||
                SeatBand.Contains(SeatPortCell(Triangle[0]))||SeatBand.Contains(SeatPortCell(Triangle[1]))||SeatBand.Contains(SeatPortCell(Triangle[2])));
            bool Hinge=false;
            uint8 DoorTier=0;
            if(HingeMesh||DoorKind!=FactoryDoorSurfaceFit::EKind::None||RailFit!=ERailFit::None)
            {
                FBox AssetPatch(ForceInit);
                for(int K=0;K<3;++K)AssetPatch+=FVector(Positions.VertexPosition(Indices[T+K]));
                Hinge=HingeMesh&&FactoryHingeClearance::NearKnuckle(AssetPatch);
                DoorTier=FactoryDoorSurfaceFit::Tier(DoorKind,AssetPatch);
                if(DoorTier==0&&NeedsFrontRailFit(RailFit,AssetPatch))DoorTier=1;
            }
            // The forward upper return of the closed decklid is alongside
            // the backlight. A common hull across inner/outer folds projects
            // past both CAD sheets on the measured, pitched glass approach.
            const bool DeckReturn=Profile==EFactorySurfaceProfile::TrunkGlazingReturn&&
                TriangleBounds.Max.X>=Center.X+Extent.X/3.&&TriangleBounds.Max.Z>=Center.Z+.55*Extent.Z;
            const double ExistingCell=SeatPort||Hinge?1.25:BackrestPort||BolsterHardware?4.:DeckReturn?10.:Flange?FlangeCellCm:WheelHub?4.:Aperture?9.:BaseCell;
            const bool CushionPatch=!BolsterHardware&&CushionInterface.IsValid&&CushionInterface.Intersect(TriangleBounds);
            const double FeatureCell=DoorTier?FMath::Min(ExistingCell,DoorTier==2?1.:4.):ExistingCell;
            const double Cell=CushionPatch?FMath::Min(FeatureCell,2.):FeatureCell;
            // Keep the folded return and the exterior sheet in different hulls.
            const FVector AbsNormal=Normal.GetAbs();
            const int32 FoldAxis=AbsNormal.X>AbsNormal.Y&&AbsNormal.X>AbsNormal.Z?0:AbsNormal.Y>AbsNormal.Z?1:2;
            // Partition folded brackets by their face orientation as well as
            // individual material mesh. Fine cells alone may still bridge a
            // curved hem to a neighbouring plate or to upholstery.
            // Opposing folds and neighbouring materials must not form a single
            // solid across the shell, cushion base or tank mating surfaces.
            const int32 Group=CushionPatch?6200+6*MeshIndex+2*FoldAxis+(Normal[FoldAxis]>0?1:0):
                DoorTier?FactoryDoorSurfaceFit::Group(MeshIndex,FoldAxis,Normal[FoldAxis],Cell):
                BackrestPort?4096+6*MeshIndex+2*FoldAxis+(Normal[FoldAxis]>0?1:0):
                Hinge?1024+3*MeshIndex+FoldAxis:SeatPort?5+3*MeshIndex+FoldAxis:
                BolsterHardware?512+3*MeshIndex+FoldAxis:DeckReturn?1+2*FoldAxis+(Normal[FoldAxis]>0?1:0):
                Flange?2+FoldAxis:(Aperture||WheelHub)?1:0;
            if(CushionPatch)
            {
                // Preserve whole FE facets. Intersecting a thin sheet with
                // three grid planes creates slivers below Chaos cook precision.
                // Two 0.2 mm numerical skins exceed the audited 0.30 mm
                // hard-surface gap. Use the 0.1 mm interface skin used on glass.
                FacetSkin=FMath::Min(HalfThickness,.01);
                // At the narrow upholstery seam an 8 cm lump can span the
                // bolster's concavity. Cook each original triangle separately.
                if(SeatProfile)
                {
                    AddPolygon(FIntVector(-4096-MeshIndex,T,0),Triangle,Normal);
                    continue;
                }
                const FVector Grid=(TriangleBounds.GetCenter()-LocalBounds.Min)/Cell;
                AddPolygon(FIntVector(Group*100000+FMath::FloorToInt(Grid.X),
                    FMath::FloorToInt(Grid.Y),FMath::FloorToInt(Grid.Z)),Triangle,Normal);
                continue;
            }
            const int Y0=FMath::FloorToInt((TriangleBounds.Min.Y-LocalBounds.Min.Y)/Cell),Y1=FMath::FloorToInt((TriangleBounds.Max.Y-LocalBounds.Min.Y)/Cell);
            const int Z0=FMath::FloorToInt((TriangleBounds.Min.Z-LocalBounds.Min.Z)/Cell),Z1=FMath::FloorToInt((TriangleBounds.Max.Z-LocalBounds.Min.Z)/Cell);
            const int X0=SplitX?FMath::FloorToInt((TriangleBounds.Min.X-LocalBounds.Min.X)/Cell):0;
            const int X1=SplitX?FMath::FloorToInt((TriangleBounds.Max.X-LocalBounds.Min.X)/Cell):0;
            for(int X=X0;X<=X1;++X)for(int Y=Y0;Y<=Y1;++Y)for(int Z=Z0;Z<=Z1;++Z)
            {
                auto Polygon=Triangle;
                if(X0!=X1){Polygon=Clip(Polygon,0,LocalBounds.Min.X+X*Cell,true);Polygon=Clip(Polygon,0,LocalBounds.Min.X+(X+1)*Cell,false);}
                if(Y0!=Y1){Polygon=Clip(Polygon,1,LocalBounds.Min.Y+Y*Cell,true);Polygon=Clip(Polygon,1,LocalBounds.Min.Y+(Y+1)*Cell,false);}
                if(Z0!=Z1){Polygon=Clip(Polygon,2,LocalBounds.Min.Z+Z*Cell,true);Polygon=Clip(Polygon,2,LocalBounds.Min.Z+(Z+1)*Cell,false);}
                const FIntVector Parent(X,Y,Z);
                const bool SameGrid=Cell==ExistingCell;
                const auto* PaneDivisions=SameGrid&&Flange&&!Hinge?PaneCells.Find(Parent):nullptr;
                const bool CarrierPort=SameGrid&&!Flange&&!Hinge&&(Aperture?CarrierAperture:CarrierCoarse).Contains(Parent);
                const int32 Count=PaneDivisions?*PaneDivisions:CarrierPort?(Aperture?2:4):1;
                if(Count>1&&Polygon.Num()>=3)
                {
                    const FVector Corner=LocalBounds.Min+FVector(Parent)*Cell;
                    const int32 SubGroup=CarrierPort?16+3*MeshIndex+FoldAxis:(Count==4?11:8)+FoldAxis;
                    Subdivide(Polygon,Corner,Cell,Count,[&](FIntVector Child,const FPolygon& Patch)
                    {
                        const FIntVector Grid=Parent*Count+Child;
                        // Six 4.5 cm cells of the rear package shelf bridged the
                        // bolster hardware during its measured 20 mm insertion.
                        const bool Shelf=MeasuredShelf&&CarrierPort&&Grid.X==22&&
                            (((Grid.Y==5||Grid.Y==33)&&(Grid.Z==15||Grid.Z==16))||
                            ((Grid.Y==6||Grid.Y==34)&&Grid.Z==15));
                        if(!Shelf)
                        {
                            AddPolygon(Grid+FIntVector(SubGroup*100000,0,0),Patch,Normal);
                            return;
                        }
                        const double ShelfSize=Cell/Count;
                        Subdivide(Patch,LocalBounds.Min+FVector(Grid)*ShelfSize,ShelfSize,3,[&](FIntVector Leaf,const FPolygon& P)
                        {
                            const FIntVector Fine=Grid*3+Leaf;
                            // Keep individual source facets at the single left
                            // return where even a 1.5 cm convex fills the fold.
                            const FIntVector Address=Fine==FIntVector(68,17,47)?FIntVector(-1024-MeshIndex,T,0):
                                Fine+FIntVector((2048+3*MeshIndex+FoldAxis)*100000,0,0);
                            AddPolygon(Address,P,Normal);
                        });
                    });
                }
                else AddPolygon(FIntVector(Group*100000+X,Y,Z),Polygon,Normal);
            }
        }
    }
    ConvexHulls.Reset();
    for(auto& Section:Sections)if(Section.Value.Num()>=4){auto& Hull=ConvexHulls.AddDefaulted_GetRef();Section.Value.GenerateValueArray(Hull);}
    Sections.Empty();
    if(ConvexHulls.IsEmpty())return false;
    UE_LOG(LogTemp,Display,TEXT("CHAOS_SURFACE_PROXY %s hulls=%d"),*Visual->GetOwner()->GetName(),ConvexHulls.Num());
    return CookGeometry(Key,true);
}

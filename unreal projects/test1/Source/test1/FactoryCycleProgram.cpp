#include "FactoryCycleProgram.h"
#include "HAL/FileManager.h"
#include "Misc/Crc.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/SecureHash.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"

namespace
{
constexpr uint32 StockGeometryVersion=0x52544303;
constexpr uint32 CacheVersion=0x52544304; // Bump for changes to the controller, gantry geometry or replay semantics.
constexpr int32 MaxProgramBytes=4*1024*1024;

bool TransferPose(FArchive& Archive,FTransform& Pose)
{
    Archive<<Pose;
    return !Archive.IsError() && Pose.IsValid();
}

bool TransferProgram(FArchive& Archive,FFactoryCycleProgram& Program,const FString& SeatSidecar={})
{
    if(!TransferPose(Archive,Program.Base) || !TransferPose(Archive,Program.Pickup) ||
        !TransferPose(Archive,Program.Mount) || !TransferPose(Archive,Program.Tool))return false;
    // Program identity, CAD and controller settings are already included in the filename.
    for(int32 Stage:{0,2,3,13})
    {
        uint8 Present=Program.Motions.Contains(Stage)?1:0;
        Archive<<Present;
        if(Archive.IsError() || Present>1)return false;
        if(!Present)continue;
        auto& Leg=Program.Motions.FindOrAdd(Stage);
        if(!TransferPose(Archive,Leg.StartTCP) || !TransferPose(Archive,Leg.GoalTCP))return false;
        Archive<<Leg.Duration;
        int32 Count=Leg.Samples.Num();Archive<<Count;
        if(Archive.IsError() || !FMath::IsFinite(Leg.Duration) || Leg.Duration<=0. || Count<2 || Count>4096)return false;
        if(Archive.IsLoading())Leg.Samples.SetNum(Count);
        for(auto& Q:Leg.Samples)
        {
            if(Archive.IsLoading())Q.SetNum(6);
            if(Q.Num()!=6)return false;
            for(double& Angle:Q){Archive<<Angle;if(Archive.IsError() || !FMath::IsFinite(Angle))return false;}
        }
    }
    auto TransferPath=[&](TArray<FTransform>& Poses,int32 Maximum)
    {
        int32 Count=Poses.Num();Archive<<Count;
        if(Archive.IsError() || Count<0 || Count>Maximum)return false;
        if(Archive.IsLoading())Poses.SetNum(Count);
        for(auto& Pose:Poses)if(!TransferPose(Archive,Pose))return false;
        return true;
    };
    if(!TransferPath(Program.GlassInVehicle,4096) || !TransferPath(Program.HomeInBase,8))return false;
    uint8 HasSeat=Program.SeatFile.IsEmpty()?0:1;Archive<<HasSeat;
    if(Archive.IsError() || HasSeat>1)return false;
    if(Archive.IsLoading() && HasSeat)Program.SeatFile=SeatSidecar;
    return true;
}
}

namespace
{
// Keep commissioned shape/kinematic references separate from locally qualified cycles.
FString StockCycleFilename(const FFactoryCycleProgram& P,uint32 Version)
{
    TArray<uint8> Bytes;
    FMemoryWriter Writer(Bytes);
    auto Identity=P.Key()+TEXT("|")+P.Shape+TEXT("|")+P.Hardware;
    Writer<<Identity<<Version;
    uint8 Mode=P.Automatic?1:0;Writer<<Mode;
    const auto& S=P.Settings;
    for(double V:{P.MassKg,S.Travel,S.Approach,S.Return,S.PositionMm,S.AngleDeg,S.GripN,S.Friction,S.VacuumPa})Writer<<V;
    return FMD5::HashBytes(Bytes.GetData(),Bytes.Num())+TEXT(".cycle");
}
}

FString FFactoryCycleProgram::CacheFile() const
{
    return FPaths::ProjectSavedDir()/TEXT("FactoryRoundTrips")/StockCycleFilename(*this,CacheVersion);
}

bool FFactoryCycleProgram::Save() const
{
    FFactoryCycleProgram Copy=*this;
    TArray<uint8> Bytes;
    FMemoryWriter Writer(Bytes);
    uint32 Version=CacheVersion;Writer<<Version;
    if(!TransferProgram(Writer,Copy))return false;
    uint32 Crc=FCrc::MemCrc32(Bytes.GetData(),Bytes.Num());Writer<<Crc;
    const FString File=CacheFile();
    auto& Files=IFileManager::Get();
    Files.MakeDirectory(*FPaths::GetPath(File),true);
    const FString Temp=File+FGuid::NewGuid().ToString(EGuidFormats::Digits)+TEXT(".tmp");
    if(FFileHelper::SaveArrayToFile(Bytes,*Temp) && Files.Move(*File,*Temp,true))return true;
    Files.Delete(*Temp);return false;
}

TSharedPtr<FFactoryCycleProgram> FFactoryCycleProgram::LoadCompatible() const
{
    auto Read=[this](const FString& File,uint32 ExpectedVersion)->TSharedPtr<FFactoryCycleProgram>
    {
        const int64 Size=IFileManager::Get().FileSize(*File);
        TArray<uint8> Bytes;
        if(Size<int64(2*sizeof(uint32)) || Size>MaxProgramBytes || !FFileHelper::LoadFileToArray(Bytes,*File) || Bytes.Num()!=Size)return nullptr;
        const int32 PayloadBytes=Bytes.Num()-sizeof(uint32);
        uint32 StoredCrc=0;FMemoryReader Reader(Bytes);
        Reader.Seek(PayloadBytes);Reader<<StoredCrc;Reader.Seek(0);
        if(StoredCrc!=FCrc::MemCrc32(Bytes.GetData(),PayloadBytes))return nullptr;
        uint32 Version=0;Reader<<Version;
        if(Version!=ExpectedVersion)return nullptr;
        auto Result=MakeShared<FFactoryCycleProgram>(*this);
        Result->Motions.Reset();Result->GlassInVehicle.Reset();Result->SeatFile.Reset();
        if(!TransferProgram(Reader,*Result,File+TEXT(".route")) || Reader.Tell()!=PayloadBytes || !Compatible(*Result))return nullptr;
        if(!Result->SeatFile.IsEmpty() && IFileManager::Get().FileSize(*Result->SeatFile)<=0)return nullptr;
        return Result;
    };
    if(auto Local=Read(CacheFile(),CacheVersion))return Local;
    const auto File=FPaths::ProjectContentDir()/TEXT("DigitalTwin/CommissionedCycles")/StockCycleFilename(*this,StockGeometryVersion);
    auto Stock=Read(File,StockGeometryVersion);
    if(Stock)UE_LOG(LogTemp,Display,TEXT("FACTORY_STOCK_ROUNDTRIP part=%s robot=%s"),*Part,*Robot);
    return Stock;
}

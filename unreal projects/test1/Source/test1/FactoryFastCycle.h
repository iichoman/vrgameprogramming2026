#pragma once

#include "FactoryRuntime.h"
#include "FactoryCabinArm.h"

// One enumeration for the UI and the single-vehicle and batch tests.
// A fast request is per assigned source. It never grants route clearance.
namespace FactoryFastCycle
{
    struct FSelection
    {
        int32 Enabled=0,Total=0;
        bool All() const {return Total>0 && Enabled==Total;}
    };

    inline FSelection Assigned(AFactoryRuntime& Line,TOptional<bool> Set={})
    {
        FSelection State;
        for(auto& Item:Line.Layout.Items)
        {
            if(Item.Kind!=EFactoryItemKind::ArticulatedRobot)continue;
            TArray<FString> Sources;
            if(AFactoryCabinArm::IsHandler(Item.TypeId))
                Sources=Item.Robot.CabinPorts.IsSet()?Item.Robot.CabinPorts.GetValue():Line.CabinPortsFor(Item.TypeId);
            else for(const auto& T:Line.Layout.Tasks)if(T.RobotId==Item.Id)
                Sources.AddUnique(T.PartId.IsEmpty()?TEXT("part_")+T.Id:T.PartId);
            for(const auto& Id:Sources)
            {
                if(Id.IsEmpty())continue;
                if(Set.IsSet())
                {
                    if(Set.GetValue())Item.Robot.FastParts.Add(Id);
                    else Item.Robot.FastParts.Remove(Id);
                }
                ++State.Total;
                if(Item.Robot.FastParts.Contains(Id))++State.Enabled;
            }
        }
        return State;
    }
}

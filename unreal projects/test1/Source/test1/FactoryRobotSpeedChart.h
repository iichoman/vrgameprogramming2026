#pragma once
#include "FactoryRuntime.h"
#include "Widgets/SLeafWidget.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
class SFactoryRobotSpeedChart : public SLeafWidget
{
public:
    SLATE_BEGIN_ARGS(SFactoryRobotSpeedChart){} SLATE_ARGUMENT(TWeakObjectPtr<AFactoryRuntime>,Runtime) SLATE_ARGUMENT(FString,RobotId) SLATE_END_ARGS()
    void Construct(const FArguments& A){Runtime=A._Runtime;RobotId=A._RobotId;}
    virtual FVector2D ComputeDesiredSize(float) const override{return FVector2D(300,120);}
    virtual int32 OnPaint(const FPaintArgs&,const FGeometry& G,const FSlateRect&,FSlateWindowElementList& Out,int32 Layer,const FWidgetStyle&,bool) const override
    {
        FSlateDrawElement::MakeBox(Out,Layer,G.ToPaintGeometry(),FCoreStyle::Get().GetBrush("WhiteBrush"),ESlateDrawEffect::None,FLinearColor(.012f,.021f,.035f));
        const auto* H=Runtime.IsValid()?Runtime->RobotSpeedHistory.Find(RobotId):nullptr;if(!H||H->Num()<2)return Layer;
        double Max=1;for(const auto& P:*H)Max=FMath::Max(Max,FMath::Max(P.Y,P.Z));
        const FVector2D Size(G.GetLocalSize());const double Start=(*H)[0].X,Span=FMath::Max(.01,H->Last().X-Start);
        for(int32 Channel=0;Channel<2;++Channel)
        {
            TArray<FVector2D> Points;
            auto Flush=[&](){if(Points.Num()>1)FSlateDrawElement::MakeLines(Out,Layer+1,G.ToPaintGeometry(),Points,ESlateDrawEffect::None,Channel?FLinearColor(1,.66f,.27f):FLinearColor(.22f,.72f,1),true,2);Points.Reset();};
            for(const auto& P:*H){const double V=Channel?P.Z:P.Y;if(V<0){Flush();continue;}Points.Add(FVector2D(6+(P.X-Start)/Span*(Size.X-12),Size.Y-6-V/Max*(Size.Y-12)));}Flush();
        }
        return Layer+1;
    }
private:
    TWeakObjectPtr<AFactoryRuntime> Runtime;FString RobotId;
};

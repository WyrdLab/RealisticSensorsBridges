#pragma once

#include "CoreMinimal.h"
#include "Containers/Ticker.h"
#include "Modules/ModuleInterface.h"

DECLARE_LOG_CATEGORY_EXTERN(LogRealisticSensorsROS, Log, All);

/** Registers the 'ros' sink with RealisticSensors' FSensorSinkRegistry (RosSensorSink.h) and spins
 *  the process-wide node every frame (RealisticSensorsROSNode.h). */
class FRealisticSensorsROSModule : public IModuleInterface
{
public:
    virtual void StartupModule() override;
    virtual void ShutdownModule() override;

private:
    FTSTicker::FDelegateHandle SpinTicker;
};

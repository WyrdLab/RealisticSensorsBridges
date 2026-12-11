#include "RealisticSensorsROSModule.h"

#include "Core/SensorSink.h"
#include "Modules/ModuleManager.h"
#include "RealisticSensorsROSSettings.h"
#include "RosSensorSink.h"
#include "RosTransport.h"
#include "TempoROSSettings.h"

DEFINE_LOG_CATEGORY(LogRealisticSensorsROS);

void FRealisticSensorsROSModule::StartupModule()
{
    // The sink instance is created on first use (the first list that names "ros"), which is when
    // the profile is read — fixed for the process from then on. Creating it touches no ROS:
    // the node comes with the first publish (RosTransport.h).
    FSensorSinkRegistry::Get().Register(FName(RSROS::RosSinkName), []() -> FSensorSinkRef
    {
        const URealisticSensorsROSSettings* Settings = GetDefault<URealisticSensorsROSSettings>();
        // /clock has ONE publisher, and which one is the project's choice (Settings->Clock, RS ADR-0037 §3).
        // NOTE: TempoROS's own clock server publishes from a node PER WORLD, and destroying such a node at world
        // cleanup hangs UE on world travel on this host — warned whatever the mode.
        const bool bTempoClock = GetDefault<UTempoROSSettings>()->GetPublishClock();
        if (bTempoClock)
        {
            UE_LOG(LogRealisticSensorsROS, Warning,
                TEXT("ros sink: TempoROS's clock server is ON (TempoROSSettings bPublishClock): it publishes /clock from "
                     "a per-world node, and destroying that node on world travel can hang UE."));
        }
        const RSROS::FClockDecision Clock = RSROS::DecideClock(Settings->Clock, bTempoClock);
        if (Clock.bPublish && bTempoClock)
        {
            UE_LOG(LogRealisticSensorsROS, Error, TEXT("ros sink: %s. Set Clock=Auto or Never, or turn TempoROS's off."),
                *Clock.Reason);
        }
        // The reason names TempoROS's clock server whenever it is on, so a "NOT published" line under Never cannot be
        // read as "this process publishes no /clock".
        UE_LOG(LogRealisticSensorsROS, Log, TEXT("ros sink: created, profile %s, /clock from the sink %s (%s)"),
            *UEnum::GetValueAsString(Settings->Profile), Clock.bPublish ? TEXT("published") : TEXT("NOT published"),
            *Clock.Reason);
        return MakeShared<RSROS::FRosSensorSink, ESPMode::ThreadSafe>(Settings->Profile,
            MakeUnique<RSROS::FTempoRosTransport>(), Settings->Clock, bTempoClock);
    });

    // The core ticker runs every frame on the game thread whatever the world is doing (paused, between
    // worlds), which is what a process-wide node needs; spinning is a no-op until the node exists.
    SpinTicker = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([](float)
    {
        RSROS::SpinProcessNode();
        return true;
    }));
}

void FRealisticSensorsROSModule::ShutdownModule()
{
    FTSTicker::GetCoreTicker().RemoveTicker(SpinTicker);
    // Drops the sink instance; the process-wide node it published through is deliberately left
    // alive (RosTransport.h).
    FSensorSinkRegistry::Get().Unregister(FName(RSROS::RosSinkName));
}

IMPLEMENT_MODULE(FRealisticSensorsROSModule, RealisticSensorsROS)

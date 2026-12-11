#include "TempoThermalTimeSource.h"

#include "RealisticSensorsTempoModule.h"
#include "Control/ThermalObjectComponent.h"
#include "SunPosition.h"
#include "TempoDateTimeSystem.h"
#include "TempoGeoReferencingSystem.h"
#include "UObject/UnrealType.h"

#include <limits>

namespace
{
    /** Tempo's hour of Date, [0, 24): the float cast of a time of day within ~3.4 ms of midnight rounds UP to 24.0f. */
    float HourOf(const FDateTime& Date)
    {
        const float H = static_cast<float>(Date.GetTimeOfDay().GetTotalHours());
        return H >= 24.0f ? H - 24.0f : H;
    }
}

FTempoThermalTimeSource::FTempoThermalTimeSource(ATempoDateTimeSystem* InDateTime, ATempoGeoReferencingSystem* InGeoRef,
    UThermalObjectComponent* InSun)
    : DateTime(InDateTime)
    , GeoRef(InGeoRef)
    , Sun(InSun)
{
}

double FTempoThermalTimeSource::ExpectedAdvance(double RatePerSecond, double WorldDeltaSeconds)
{
    return FMath::Max(RatePerSecond * WorldDeltaSeconds, 0.0);
}

FString FTempoThermalTimeSource::DescribeJump(double ObservedSeconds, double ExpectedSeconds, float Hour, double MarchedSeconds)
{
    return FString::Printf(
        TEXT("Tempo's clock moved %.3f s this tick where %.3f s was expected (day-cycle rate x world delta) - a jump: the "
             "thermal hour snaps to %.4f h; the thermal physics marches only %.3f s. Spin up again if the scene must be "
             "warm for the new hour."),
        ObservedSeconds, ExpectedSeconds, Hour, MarchedSeconds);
}

double FTempoThermalTimeSource::ContinuousPart(double ObservedSeconds, double RatePerSecond, double WorldDeltaSeconds,
    bool& bOutJumped)
{
    const double Expected = ExpectedAdvance(RatePerSecond, WorldDeltaSeconds);
    bOutJumped = FMath::Abs(ObservedSeconds - Expected) > JumpToleranceSeconds + 1e-4 * Expected;
    // On a jump, march at most what the clock should have run this tick AND at most what it did run forward:
    // a jump that landed with the tick's own advance marches that advance; a clock that did not move this tick (its
    // actor's tick skipped, throttled or disabled) or moved backwards marches nothing. Marching Expected there would
    // advance physics while the hour stood still — two clocks (found by Tempo.RateAdvances before its tick fix).
    return bOutJumped ? FMath::Min(Expected, FMath::Max(ObservedSeconds, 0.0)) : FMath::Max(ObservedSeconds, 0.0);
}

IThermalTimeSource::FSample FTempoThermalTimeSource::Sample()
{
    FSample Out;
    const ATempoDateTimeSystem* DT = DateTime.Get();
    if (!DT)
    {
        // Gone without the destroy UTempoThermalSubsystem listens for (e.g. unloaded with a streamed level). A NaN hour
        // makes RS keep its last good hour and say so once (SnapToOwnerHour); the default 12.0 would snap it to noon.
        Out.TimeOfDayHours = std::numeric_limits<float>::quiet_NaN();
        return Out;
    }
    // NOTE: tick order. RS samples in its thermal tick, which runs in FTickableGameObject::TickObjects AFTER TG_PostPhysics
    // (LevelTick.cpp, UE 5.8), and ATempoDateTimeSystem advances in its actor tick, TG_PrePhysics by default: so this
    // sample sees THIS frame's advance, and the world's delta this frame is what it should have advanced by. Were Tempo's
    // tick to run after RS's, every sample would compare last frame's advance with this frame's delta: under WallClock
    // (a varying delta) that reads as a jump each frame and marches the wrong span.
    ensureMsgf(DT->PrimaryActorTick.TickGroup <= TG_PostPhysics && DT->PrimaryActorTick.EndTickGroup <= TG_PostPhysics,
        TEXT("ATempoDateTimeSystem now ticks after TG_PostPhysics, after RS's thermal tick: the step/jump rule reads the wrong delta"));
    const FDateTime Now = DT->GetDateTime();
    Out.TimeOfDayHours = HourOf(Now);
    if (LastSampled.IsSet())
    {
        const double Observed = (Now - LastSampled.GetValue()).GetTotalSeconds();
        const UWorld* World = DT->GetWorld();
        bool bJumped = false;
        const double Rate = ReadRate();
        const double WorldDelta = World ? World->GetDeltaSeconds() : 0.0;
        Out.ContinuousSeconds = ContinuousPart(Observed, Rate, WorldDelta, bJumped);
        if (bJumped)
        {
            UE_LOG(LogRealisticSensorsTempo, Log, TEXT("%s"),
                *DescribeJump(Observed, ExpectedAdvance(Rate, WorldDelta), Out.TimeOfDayHours, Out.ContinuousSeconds));
        }
    }
    LastSampled = Now;
    return Out;
}

float FTempoThermalTimeSource::ReadRate() const
{
    static const FFloatProperty* RateProperty =
        FindFProperty<FFloatProperty>(ATempoDateTimeSystem::StaticClass(), TEXT("DayCycleRelativeRate"));
    const ATempoDateTimeSystem* DT = DateTime.Get();
    if (!RateProperty || !DT)
    {
        ensureMsgf(RateProperty, TEXT("ATempoDateTimeSystem has no float DayCycleRelativeRate: Tempo changed; update RealisticSensorsTempo"));
        return 1.0f;
    }
    return RateProperty->GetPropertyValue_InContainer(DT);
}

TOptional<float> FTempoThermalTimeSource::TempoHourNow() const
{
    const ATempoDateTimeSystem* DT = DateTime.Get();
    return DT ? TOptional<float>(HourOf(DT->GetDateTime())) : TOptional<float>();
}

TOptional<FDateTime> FTempoThermalTimeSource::TempoDateTimeNow() const
{
    const ATempoDateTimeSystem* DT = DateTime.Get();
    return DT ? TOptional<FDateTime>(DT->GetDateTime()) : TOptional<FDateTime>();
}

namespace
{
    bool SunAt(const ATempoDateTimeSystem* DT, const ATempoGeoReferencingSystem* Geo, float Hour, FSunPositionData& Out,
        double& OutNorthYawDeg)
    {
        if (!DT || !Geo)
        {
            return false;
        }
        double Latitude = 0.0, Longitude = 0.0, Altitude = 0.0, TimeZone = 0.0;
        Geo->GetGeographicReference(Latitude, Longitude, Altitude, OutNorthYawDeg, TimeZone);
        const FDateTime Date = DT->GetDateTime();
        const double H = FMath::Fmod(FMath::Fmod(static_cast<double>(Hour), 24.0) + 24.0, 24.0);
        const int32 Hours = FMath::FloorToInt32(H);
        const int32 Minutes = FMath::FloorToInt32((H - Hours) * 60.0);
        const int32 Seconds = FMath::FloorToInt32(((H - Hours) * 60.0 - Minutes) * 60.0);
        // Tempo's SimDateTime is local mean solar time at the origin (TimeZone = longitude / 15, no DST: Tempo's
        // CalculateNominalTimeZone), which is what TempoSunSky feeds the same function.
        USunPositionFunctionLibrary::GetSunPosition(Latitude, Longitude, TimeZone, /*bIsDaylightSavingTime*/ false,
            Date.GetYear(), Date.GetMonth(), Date.GetDay(), Hours, Minutes, Seconds, Out);
        return true;
    }
}

float FTempoThermalTimeSource::SunElevationDegAtHour(float Hour) const
{
    FSunPositionData Data;
    double NorthYaw = 0.0;
    // Ref: SunPosition.cpp (UE 5.8) stores elevation + 180 "to fit with UE coords system".
    return SunAt(DateTime.Get(), GeoRef.Get(), Hour, Data, NorthYaw) ? Data.CorrectedElevation - 180.0f : -90.0f;
}

TOptional<FRotator> FTempoThermalTimeSource::SunRotationAtHour(float Hour) const
{
    FSunPositionData Data;
    double NorthYaw = 0.0;
    if (!SunAt(DateTime.Get(), GeoRef.Get(), Hour, Data, NorthYaw))
    {
        return {};
    }
    return FRotator(Data.CorrectedElevation, Data.Azimuth + NorthYaw, 0.0);
}

UThermalObjectComponent* FTempoThermalTimeSource::GetSun() const
{
    return Sun.Get();
}

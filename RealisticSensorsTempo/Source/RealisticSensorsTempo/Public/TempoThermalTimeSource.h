// ==========================================================================
// RealisticSensorsTempo - Tempo's clock and sun, as RS's thermal time source
// ==========================================================================
//
// RS ADR-0037 "one clock, one sun": while a world holds Tempo's ATempoDateTimeSystem, RS's thermal time of day IS
// Tempo's, the thermal physics advances by exactly the time Tempo's clock advanced continuously (Tempo steps and
// pauses it), and the thermal sun is aimed from Tempo's date and place with the same solar model Tempo's sky uses
// (Epic's USunPositionFunctionLibrary::GetSunPosition, called by the SunSky Blueprint TempoSunSky derives from).
// RS's own clock writers and sun driver refuse, naming "Tempo" (UThermalWorldSubsystem::SetTimeSource).
//
// NOTE: the sun is COMPUTED, not copied from Tempo's directional light, because RS also needs it at hours Tempo is not
// at: a diurnal spin-up marches the hour to Tempo's, and the deep-ground seed samples 24 hours. At Tempo's own hour
// the computed sun is checked against Tempo's light once per world, and a disagreement over
// UTempoThermalSubsystem::MaxSunMismatchDeg is a Warning. RS follows Tempo's CLOCK (ATempoDateTimeSystem), not the
// SunSky's own copy of the date: where they disagree (TempoSunSky's stale Year, see MaxSunMismatchDeg), the clock is
// what Tempo's API reports and sets.
//
// Jumps: Tempo's SetTimeOfDay / SetDate move its clock discontinuously. Sample() tells a jump from a step by what the
// clock should have advanced this tick (DayCycleRelativeRate x the world delta); a jump snaps the hour and marches no
// physics, as RS's own setter does. A world whose time of day jumps needs a spin-up to be physically warm again.
// ==========================================================================
#pragma once

#include "CoreMinimal.h"
#include "Control/ThermalTimeSource.h"

class ATempoDateTimeSystem;
class ATempoGeoReferencingSystem;
class UThermalObjectComponent;
class UWorld;

class REALISTICSENSORSTEMPO_API FTempoThermalTimeSource : public IThermalTimeSource
{
public:
    FTempoThermalTimeSource(ATempoDateTimeSystem* InDateTime, ATempoGeoReferencingSystem* InGeoRef,
        UThermalObjectComponent* InSun);

    virtual FString GetSourceName() const override { return TEXT("Tempo"); }
    /** Tempo's hour, [0, 24), and its continuous advance. A NaN hour once Tempo's date/time actor is gone. */
    virtual FSample Sample() override;
    virtual float SunElevationDegAtHour(float Hour) const override;
    virtual UThermalObjectComponent* GetSun() const override;

    /** The world rotation of a directional light (and of RS's directional source) for the sun at Hour of Tempo's
     *  current date and place: pitch = elevation + 180 (GetSunPosition's UE convention), yaw = azimuth clockwise from
     *  north + the georeference's yaw. Unset when Tempo's actors are gone.
     *  FIXME: a NaN or infinite Hour is not refused. Its hour, minute and second convert to out-of-range integers,
     *  GetSunPosition logs "invalid date" and leaves its output zeroed, and a set rotation comes back (pitch 0, yaw
     *  the georeference's yaw) as if it were a sun.
     *  @param Hour  The hour of Tempo's current date, local mean solar time at the georeference's origin (time
     *               zone = longitude / 15); wrapped into [0, 24) and floored to whole seconds.
     *  @return The rotation, degrees, roll 0; unset when Tempo's date/time or georeference actor is gone. */
    TOptional<FRotator> SunRotationAtHour(float Hour) const;

    /** Tempo's hour now, [0, 24). Unset when its date/time actor is gone.
     *  @return Hours: the time of day of ATempoDateTimeSystem::GetDateTime as a float, a value that rounds up to
     *          24 (within ~3.4 ms of midnight) read as 0. */
    TOptional<float> TempoHourNow() const;

    /** Tempo's date and time now. Unset when its date/time actor is gone.
     *  @return ATempoDateTimeSystem::GetDateTime (Tempo's SimDateTime), which this plugin reads as local mean
     *          solar time at the georeference's origin. */
    TOptional<FDateTime> TempoDateTimeNow() const;

    /** A jump is an advance that differs from Rate x WorldDeltaSeconds by more than this (seconds, plus 1e-4 relative). */
    static constexpr double JumpToleranceSeconds = 1e-3;

    /** What Tempo's clock should advance in one tick: RatePerSecond x WorldDeltaSeconds, never negative.
     *  @param RatePerSecond      Tempo's DayCycleRelativeRate: clock seconds per world second.
     *  @param WorldDeltaSeconds  The world's delta this tick, s.
     *  @return Clock seconds, at least 0; 0 also when the product is NaN (FMath::Max(NaN, 0) is 0). */
    static double ExpectedAdvance(double RatePerSecond, double WorldDeltaSeconds);

    /** The Log line of a jump: what the clock moved, what was expected, the hour snapped to, what physics marches.
     *  @param ObservedSeconds  What the clock moved, s (printed to 3 decimals).
     *  @param ExpectedSeconds  What it should have moved, s (3 decimals).
     *  @param Hour             The thermal hour snapped to, hours (4 decimals).
     *  @param MarchedSeconds   What the thermal physics marches, s (3 decimals).
     *  @return The line, ending with the advice to spin up again if the scene must be warm for the new hour. */
    static FString DescribeJump(double ObservedSeconds, double ExpectedSeconds, float Hour, double MarchedSeconds);

    /** The pure step/jump rule: the part of ObservedSeconds that was a continuous advance.
     *  @param ObservedSeconds    What Tempo's clock moved since the last sample, s (negative when it went back).
     *  @param RatePerSecond      Tempo's DayCycleRelativeRate, clock seconds per world second.
     *  @param WorldDeltaSeconds  The world's delta this tick, s.
     *  @param bOutJumped         Set to whether it was a jump: ObservedSeconds differs from ExpectedAdvance by more
     *                            than JumpToleranceSeconds + 1e-4 x that advance. A NaN ObservedSeconds is not one.
     *  @return Seconds for the thermal physics to march: no jump, ObservedSeconds floored at 0; a jump, the smaller
     *          of the expected advance and ObservedSeconds floored at 0 (so 0 for a clock that stood still or went
     *          back). A NaN ObservedSeconds gives 0. */
    static double ContinuousPart(double ObservedSeconds, double RatePerSecond, double WorldDeltaSeconds, bool& bOutJumped);

private:
    TWeakObjectPtr<ATempoDateTimeSystem> DateTime;
    TWeakObjectPtr<ATempoGeoReferencingSystem> GeoRef;
    TWeakObjectPtr<UThermalObjectComponent> Sun;
    TOptional<FDateTime> LastSampled;

    /** DayCycleRelativeRate: a protected UPROPERTY of ATempoDateTimeSystem (its setter is Tempo-internal). */
    float ReadRate() const;
};

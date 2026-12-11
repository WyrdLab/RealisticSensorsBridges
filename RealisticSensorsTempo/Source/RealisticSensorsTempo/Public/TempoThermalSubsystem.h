// ==========================================================================
// RealisticSensorsTempo - installs Tempo as RS's thermal time source, per world
// ==========================================================================
//
// At a Game/PIE world's BeginPlay: when the world holds Tempo's ATempoDateTimeSystem and ATempoGeoReferencingSystem, spawn
// RS's directional thermal sun ("RS_TempoThermalSun"), install FTempoThermalTimeSource on the world's
// UThermalWorldSubsystem, and re-aim the sun on every thermal hour change. A date/time actor SPAWNED later (a setup
// script, Tempo's world control) installs then. A world without one keeps RS's own clock and sun, untouched. When the
// date/time actor is destroyed (a scene reset), the source is removed and the RS sun destroyed: RS owns its clock again
// until a date/time actor is spawned again, which installs again. At world teardown the source is removed.
// ==========================================================================
#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "TempoThermalSubsystem.generated.h"

class AActor;
class FTempoThermalTimeSource;
class UDirectionalLightComponent;
class UThermalObjectComponent;
class UThermalWorldSubsystem;

/** Makes Tempo's date and time drive RS's thermal clock and sun, in each Game or PIE world that holds Tempo's
 *  date/time and georeference actors; any other world keeps RS's own clock. It has no settings. */
UCLASS()
class REALISTICSENSORSTEMPO_API UTempoThermalSubsystem : public UWorldSubsystem
{
    GENERATED_BODY()

public:
    virtual bool ShouldCreateSubsystem(UObject* Outer) const override;
    virtual void OnWorldBeginPlay(UWorld& InWorld) override;
    virtual void Deinitialize() override;

    /** The installed source, or null (no Tempo date/time in this world). For tests and diagnostics.
     *  @return The source RS's thermal subsystem follows while installed. Null before an install, when an install
     *          failed (no date/time actor, no georeference, no UThermalWorldSubsystem, no sun actor), after the
     *          date/time actor was destroyed, and after Deinitialize. */
    FTempoThermalTimeSource* GetSource() const { return Source.Get(); }

    /** The actor holding RS's thermal sun while installed, or null. For tests and diagnostics.
     *  @return The transient actor the install spawned (labelled RS_TempoThermalSun in the editor); null when
     *          nothing is installed, after the date/time actor was destroyed (which destroys the sun actor too,
     *          unless the world is tearing down), after Deinitialize, or once anything else destroyed it. */
    AActor* GetSunActor() const { return SunActor.Get(); }

    /** Install on World now (OnWorldBeginPlay's body; public for the tests, which have no BeginPlay). False when
     *  Tempo's date/time actor or georeference is missing; a missing georeference is an Error.
     *  FIXME: it does not check for an install already made. A second call installs over the first: the first sun
     *  actor stays in the world, no longer aimed, its hour-change binding is never removed, and binding the
     *  date/time actor's OnDestroyed a second time trips an ensure.
     *  @param World  The world. Its first ATempoDateTimeSystem is followed (a second one is an Error and is
     *                ignored), with its first ATempoGeoReferencingSystem.
     *  @return true when installed: the sun actor spawned, the source set on World's UThermalWorldSubsystem and
     *          the sun aimed at Tempo's hour. false, with nothing installed, when there is no date/time actor
     *          (a Log), no georeference or no UThermalWorldSubsystem (an Error), or the sun actor did not spawn
     *          (an Error). */
    bool Install(UWorld& World) { return InstallFrom(World, /*bFromSpawn*/ false); }

    /** The directional thermal sun's properties: held (no dynamics), the solar disc temperature, fully visible.
     *  @param Sun  Set to Shape Directional, Mobility Movable, bSkipDynamics true, Temperature_C 5500 (deg C) and
     *              SourceVisibility 1; nothing else is changed. */
    static void ConfigureSun(UThermalObjectComponent& Sun);

    /** A difference over this between RS's computed sun and Tempo's directional light, at Tempo's hour, is a Warning.
     *  Both are the same function of the same inputs, so an agreeing pair differs only by the check's own slack: it runs
     *  within 3.6 s of Tempo's hour (0.015 deg of sun) and the two may floor seconds differently (0.004 deg).
     *  NOTE: measured 2026-09-30 in the spike (S06, Tempo e20f56f): 0.309 deg, all of it TempoSunSky's Year. The SunSky
     *  follows Tempo's hour but keeps Year=2019 while Tempo's clock says 2024; GetSunPosition at 2019-04-03 11:00
     *  reproduces its light to 1e-6 deg. That drift peaks near 0.32 deg (equinox noon) and never reached the old 1 deg
     *  limit, so this Warning now fires under that Tempo, once per world, naming the year: RS follows Tempo's CLOCK. */
    static constexpr double MaxSunMismatchDeg = 0.05;

    /** The largest mismatch a wrong Year on the SunSky can explain: the NOTE's ~0.32 deg peak, plus the check's own
     *  slack. Over this the Year is NOT the cause, whatever the two years are, and the Warning must not name it. */
    static constexpr double MaxYearSunMismatchDeg = 0.35;

    /** The directional light a SunSky actor (TempoSunSky) aims, or null when it has none that is registered: the
     *  component its Blueprint variable `DirectionalLight` holds — the engine SunSky's UpdateSun sets THAT component's
     *  world rotation — else (no such variable, or the light it holds is invalid or unregistered) the actor's first
     *  registered directional light.
     *  NOTE: "any directional light owned by the actor" is not that light. An unregistered component is not rendered
     *  and is not aimed by the graph (e.g. an instance a construction-script re-run replaced, alive until the next
     *  GC). Measured in a consumer: a light with no attach parent was compared and read 94.5 deg off while the SunSky's
     *  own sun angles agreed with RS's.
     *  @param SunSky  The SunSky actor; its `DirectionalLight` variable is looked up on its class by name.
     *  @return The light the variable holds when it is a valid, registered directional light; else the first
     *          valid, registered directional light in the actor's component list; else null. */
    static const UDirectionalLightComponent* FindDrivenSunLight(const AActor& SunSky);

    /** The cause clause of the mismatch Warning (leading space). Names the SunSky's Year only when the years
     *  differ AND Deg is small enough for a year to explain (MaxYearSunMismatchDeg); otherwise says the Year is not the
     *  cause and gives the two directions. Unset years = not readable. Pure, for the tests.
     *  @param Deg                The angle between the two directions, degrees; a NaN is not small enough, so
     *                            the Year is not named.
     *  @param SkyYear            The SunSky's Year variable; unset when it could not be read.
     *  @param ClockYear          The year of Tempo's clock; unset when it could not be read.
     *  @param SkyName            The SunSky actor's name, as printed.
     *  @param RsSunForward       RS's computed sun direction, printed with FVector::ToString.
     *  @param TempoLightForward  Tempo's light direction, printed likewise.
     *  @return " <SkyName>'s Year is <year> but Tempo's clock is in <year>: ..." when the years differ and Deg <=
     *          MaxYearSunMismatchDeg; otherwise " The cause is not the SunSky's Year (...)", saying whether the
     *          years differ, are equal or could not be read (either unset), followed by both directions. */
    static FString DescribeSunMismatchCause(double Deg, TOptional<int32> SkyYear, TOptional<int32> ClockYear,
        const FString& SkyName, const FVector& RsSunForward, const FVector& TempoLightForward);

    /** Aims at Tempo's hour that look for a TempoSunSky light to check against before the check gives up (one Log). */
    static constexpr int32 MaxTempoLightLookups = 300;

private:
    /** bFromSpawn: an actor spawn triggered it, and the setup may spawn the georeference next, so a missing one is Log. */
    bool InstallFrom(UWorld& World, bool bFromSpawn);
    /** Unbind everything and remove the source from RS; RS owns its clock again. The sun actor is the caller's. */
    void Uninstall();
    /** Idempotent: a date/time actor spawned while nothing is installed installs. */
    void ArmSpawnHandler(UWorld& World);

    void AimSun(float Hour);
    /** True once a Tempo light was found and compared (the result is logged either way). */
    bool CheckAgainstTempoLight(const FRotator& Computed);

    void OnActorSpawned(AActor* Actor);
    UFUNCTION()
    void OnDateTimeDestroyed(AActor* DestroyedActor);

    TSharedPtr<FTempoThermalTimeSource> Source;
    FDelegateHandle ActorSpawnedHandle;
    TWeakObjectPtr<UThermalWorldSubsystem> Thermal;
    TWeakObjectPtr<AActor> DateTimeActor;
    TWeakObjectPtr<AActor> SunActor;
    TWeakObjectPtr<UThermalObjectComponent> Sun;
    FDelegateHandle HourChangedHandle;
    bool bCheckedAgainstTempoLight = false;
    int32 TempoLightLookups = 0;
};

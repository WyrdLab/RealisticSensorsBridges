// Tests for RealisticSensorsTempo: Tempo's clock and sun as RS's thermal time source (RS ADR-0037).
//
//   Tempo.StepOrJump         the pure rule: an advance equal to rate x world delta is continuous; anything else is a
//                            jump that marches only the tick's own advance
//   Tempo.SunModel           Tempo's default place and date (40.4295 N, 79.9225 W, 2024-04-03): noon elevation near
//                            90 - lat + declination, the sun due south at noon, below the horizon at midnight
//   Tempo.InstallsOnTempoWorld  a world with Tempo's date/time + georeference gets the source, RS's hour follows Tempo's,
//                            the sun is aimed for Tempo's hour at install and RE-AIMED in the same thermal tick that
//                            carries a new Tempo hour (the contract's central rule), RS's own setter refuses naming
//                            Tempo, and world teardown uninstalls
//   Tempo.RateAdvances       day-cycle rate 60, real world ticks: Tempo's clock advances 60 x the world delta, Sample()
//                            reports it continuous (no jump), and RS's thermal clock and hour advance by exactly that
//   Tempo.DateTimeDestroyed  destroying Tempo's date/time actor removes the source and RS's sun (a gone actor samples a
//                            NaN hour, never noon); spawning one again installs again
//   Tempo.NoTempoNoSource    a world without Tempo's date/time keeps RS's own clock
//   Tempo.SunMismatchCause   the sun-check Warning's cause clause: the SunSky's Year is named only when the years differ
//                            AND the mismatch is small enough for a year to explain; a large one (94.5 deg measured)
//                            says the Year is not the cause and gives both directions
//   Tempo.DrivenSunLight     the light compared is the SunSky actor's REGISTERED directional light: an unregistered
//                            one it still owns (never aimed, never rendered) is skipped; none registered = no check yet.
//                            NOT covered here: the Blueprint-variable path (`DirectionalLight` on a real TempoSunSky),
//                            which needs the asset - check it live (the "matches Tempo's light within" Log line)
//
// HOW TO RUN (a project that builds with Tempo, e.g. the downstream renderer; Tempo needs its own patched engine)
//   UnrealEditor-Cmd.exe <Project.uproject> -unattended -nullrhi -ExecCmds="Automation RunTests RealisticSensorsTempo; Quit"

#include "Misc/AutomationTest.h"
#include "TempoThermalSubsystem.h"
#include "TempoThermalTimeSource.h"
#include "Components/DirectionalLightComponent.h"
#include "Control/ThermalObjectComponent.h"
#include "Control/ThermalWorldSubsystem.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "TempoDateTimeSystem.h"
#include "TempoGeoReferencingSystem.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
    constexpr EAutomationTestFlags TestFlags =
        EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter;

    /** A transient Game world with its subsystems, destroyed by Destroy() or on scope exit. */
    struct FGameWorld
    {
        UWorld* World = nullptr;
        FWorldContext* Context = nullptr;

        FGameWorld()
        {
            World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("RSTempoTestWorld"));
            Context = &GEngine->CreateNewWorldContext(EWorldType::Game);
            Context->SetCurrentWorld(World);
            World->InitializeActorsForPlay(FURL());
        }
        /** Tears the world down (its subsystems Deinitialize). The subsystem objects stay readable until the next GC. */
        void Destroy()
        {
            if (World)
            {
                GEngine->DestroyWorldContext(World);
                World->DestroyWorld(false);
                World = nullptr;
            }
        }
        ~FGameWorld() { Destroy(); }
    };

    void SetSimDateTime(ATempoDateTimeSystem& DT, const FDateTime& Value)
    {
        // SimDateTime is protected; its writers are Tempo's RPC handlers. Reflection keeps the test off them.
        FStructProperty* Prop = FindFProperty<FStructProperty>(ATempoDateTimeSystem::StaticClass(), TEXT("SimDateTime"));
        check(Prop);
        *Prop->ContainerPtrToValuePtr<FDateTime>(&DT) = Value;
    }

    void SetDayCycleRate(ATempoDateTimeSystem& DT, float Rate)
    {
        // Protected too; its setter is Tempo-internal.
        FFloatProperty* Prop = FindFProperty<FFloatProperty>(ATempoDateTimeSystem::StaticClass(), TEXT("DayCycleRelativeRate"));
        check(Prop);
        Prop->SetPropertyValue_InContainer(&DT, Rate);
    }

    /** Degrees between the RS sun's world forward and Rotation's forward (180 when either is missing). */
    double SunErrorDeg(const UThermalObjectComponent* Sun, const TOptional<FRotator>& Rotation)
    {
        if (!Sun || !Rotation.IsSet())
        {
            return 180.0;
        }
        return FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(
            FVector::DotProduct(Sun->GetForwardVector(), Rotation.GetValue().Vector()), -1.0, 1.0)));
    }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSTempoStepOrJumpTest, "RealisticSensorsTempo.Tempo.StepOrJump", TestFlags)

bool FRSTempoStepOrJumpTest::RunTest(const FString& Parameters)
{
    bool bJumped = true;
    TestEqual(TEXT("a FixedStep tick at rate 1: continuous"), FTempoThermalTimeSource::ContinuousPart(0.1, 1.0, 0.1, bJumped), 0.1, 1e-12);
    TestFalse(TEXT("...not a jump"), bJumped);
    TestEqual(TEXT("rate 60: sixty times the world delta, continuous"), FTempoThermalTimeSource::ContinuousPart(6.0, 60.0, 0.1, bJumped), 6.0, 1e-12);
    TestFalse(TEXT("...not a jump"), bJumped);
    TestEqual(TEXT("rate 0 (frozen day): nothing marches"), FTempoThermalTimeSource::ContinuousPart(0.0, 0.0, 0.1, bJumped), 0.0, 1e-12);
    TestFalse(TEXT("...not a jump"), bJumped);
    TestEqual(TEXT("SetTimeOfDay +3 h in a 0.1 s tick: only the tick's own 0.1 s marches"),
        FTempoThermalTimeSource::ContinuousPart(3.0 * 3600.0 + 0.1, 1.0, 0.1, bJumped), 0.1, 1e-12);
    TestTrue(TEXT("...a jump"), bJumped);
    TestEqual(TEXT("a jump backwards: nothing marches (never a negative span, never time the clock did not run)"),
        FTempoThermalTimeSource::ContinuousPart(-3600.0, 1.0, 0.1, bJumped), 0.0, 1e-12);
    TestTrue(TEXT("...a jump"), bJumped);
    TestEqual(TEXT("the clock did not move this tick (its actor's tick skipped): nothing marches, the hour holds with it"),
        FTempoThermalTimeSource::ContinuousPart(0.0, 60.0, 0.1, bJumped), 0.0, 1e-12);
    TestTrue(TEXT("...a jump (6 s expected, 0 observed)"), bJumped);
    TestEqual(TEXT("float rounding of a Tempo step (1e-7 s off): still continuous"),
        FTempoThermalTimeSource::ContinuousPart(0.1000001, 1.0, 0.1, bJumped), 0.1000001, 1e-12);
    TestFalse(TEXT("...not a jump"), bJumped);

    // What a jump's Log line says: the expected advance is rate x world delta, not the marched span (it printed the
    // marched span twice: "jumped by 0.000 s (expected 0.000 s)" for a clock that should have moved 6 s).
    TestEqual(TEXT("expected advance: rate x world delta"), FTempoThermalTimeSource::ExpectedAdvance(60.0, 0.1), 6.0, 1e-12);
    TestEqual(TEXT("expected advance: never negative"), FTempoThermalTimeSource::ExpectedAdvance(-1.0, 0.1), 0.0, 1e-12);
    const FString Line = FTempoThermalTimeSource::DescribeJump(0.0, 6.0, 11.0f, 0.0);
    TestTrue(FString::Printf(TEXT("the line gives the observed and the EXPECTED advance (got: %s)"), *Line),
        Line.Contains(TEXT("moved 0.000 s this tick where 6.000 s was expected")));
    TestTrue(TEXT("...the hour"), Line.Contains(TEXT("snaps to 11.0000 h")));
    TestTrue(TEXT("...and the marched span"), Line.Contains(TEXT("marches only 0.000 s")));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSTempoSunModelTest, "RealisticSensorsTempo.Tempo.SunModel", TestFlags)

bool FRSTempoSunModelTest::RunTest(const FString& Parameters)
{
    FGameWorld W;
    ATempoDateTimeSystem* DT = W.World->SpawnActor<ATempoDateTimeSystem>();
    ATempoGeoReferencingSystem* Geo = W.World->SpawnActor<ATempoGeoReferencingSystem>();
    if (!TestNotNull(TEXT("Tempo's date/time actor spawned"), DT) || !TestNotNull(TEXT("Tempo's georeference spawned"), Geo))
    {
        return false;
    }
    SetSimDateTime(*DT, FDateTime(2024, 4, 3, 11, 0, 0));
    double Lat = 0, Lon = 0, Alt = 0, Yaw = 0, Tz = 0;
    Geo->GetGeographicReference(Lat, Lon, Alt, Yaw, Tz);
    AddInfo(FString::Printf(TEXT("georeference: lat %.4f lon %.4f yaw %.2f tz %.3f"), Lat, Lon, Yaw, Tz));

    FTempoThermalTimeSource Source(DT, Geo, nullptr);
    // Ref: solar declination on 3 April ~ +5.0 deg (Cooper 1969: 23.45 sin(360 (284 + 94) / 365) = +5.2); local mean
    // solar noon is within the equation of time (~ -3.6 min on 3 April) of 12:00, a negligible elevation change.
    const float Noon = Source.SunElevationDegAtHour(12.0f);
    const double Expected = 90.0 - Lat + 5.1;
    TestTrue(FString::Printf(TEXT("noon elevation %.2f within 1.5 deg of 90 - lat + declination = %.2f"), Noon, Expected),
        FMath::Abs(Noon - Expected) < 1.5);
    TestTrue(TEXT("midnight: below the horizon"), Source.SunElevationDegAtHour(0.0f) < -20.0f);
    TestTrue(TEXT("09:00 below noon, above the horizon"), Source.SunElevationDegAtHour(9.0f) > 0.0f
        && Source.SunElevationDegAtHour(9.0f) < Noon);

    const TOptional<FRotator> NoonRot = Source.SunRotationAtHour(12.0f);
    if (TestTrue(TEXT("a rotation at noon"), NoonRot.IsSet()))
    {
        // The toward-sun vector is -forward (UThermalObjectComponent::GetEffectiveDirectionOrPosition); its elevation
        // must match SunElevationDegAtHour, and at noon it points to the azimuth 180 (south) + the georeference yaw.
        const FVector Toward = -NoonRot.GetValue().Vector();
        TestEqual(TEXT("toward-sun elevation == SunElevationDegAtHour"),
            FMath::RadiansToDegrees(FMath::Asin(Toward.Z)), static_cast<double>(Noon), 0.01);
        const double YawToward = FMath::RadiansToDegrees(FMath::Atan2(Toward.Y, Toward.X));
        TestTrue(FString::Printf(TEXT("noon azimuth: toward-sun yaw %.1f within 5 deg of 180 + %.1f"), YawToward, Yaw),
            FMath::Abs(FMath::FindDeltaAngleDegrees(YawToward, 180.0 + Yaw)) < 5.0);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSTempoInstallsTest, "RealisticSensorsTempo.Tempo.InstallsOnTempoWorld", TestFlags)

bool FRSTempoInstallsTest::RunTest(const FString& Parameters)
{
    FGameWorld W;
    ATempoDateTimeSystem* DT = W.World->SpawnActor<ATempoDateTimeSystem>();
    W.World->SpawnActor<ATempoGeoReferencingSystem>();
    UTempoThermalSubsystem* TT = W.World->GetSubsystem<UTempoThermalSubsystem>();
    UThermalWorldSubsystem* TWS = W.World->GetSubsystem<UThermalWorldSubsystem>();
    if (!TestNotNull(TEXT("the Tempo thermal subsystem exists on a Game world"), TT) || !TestNotNull(TEXT("the thermal subsystem exists"), TWS) || !DT)
    {
        return false;
    }
    SetSimDateTime(*DT, FDateTime(2024, 4, 3, 15, 30, 0));
    TestTrue(TEXT("installs"), TT->Install(*W.World));
    FTempoThermalTimeSource* Source = TT->GetSource();
    if (!TestNotNull(TEXT("the source"), Source))
    {
        return false;
    }
    TestTrue(TEXT("the thermal time source is Tempo's"), TWS->GetTimeSource() == Source);
    UThermalObjectComponent* Sun = Source->GetSun();
    TestTrue(TEXT("the owner's sun is THE sun"), TWS->FindDirectionalSource() == Sun);
    TestTrue(FString::Printf(TEXT("install aims the sun for Tempo's 15:30 (off by %.5f deg)"), SunErrorDeg(Sun, Source->SunRotationAtHour(15.5f))),
        SunErrorDeg(Sun, Source->SunRotationAtHour(15.5f)) < 1e-3);
    const IThermalTimeSource::FSample S = Source->Sample();
    TestEqual(TEXT("the sample carries Tempo's hour"), S.TimeOfDayHours, 15.5f, 1e-4f);
    // SetTimeSource consumed the FIRST sample (it snaps the hour); with no tick since, this one marches nothing either.
    TestEqual(TEXT("no tick since install: the sample marches nothing"), S.ContinuousSeconds, 0.0, 1e-12);

    // The contract's central rule: the owner re-aims its sun IN the broadcast that carries a new hour, not on its own
    // next tick. Tempo's clock moves to 09:00; ONE thermal tick carries it to RS (a jump: the hour snaps), and the sun
    // must stand at 09:00 when that tick returns.
    SetSimDateTime(*DT, FDateTime(2024, 4, 3, 9, 0, 0));
    TestTrue(TEXT("09:00 and 15:30 suns differ (the check below can fail)"),
        SunErrorDeg(Sun, Source->SunRotationAtHour(9.0f)) > 10.0);
    TWS->Tick(0.1f);
    TestEqual(TEXT("the thermal tick carried Tempo's 09:00"), TWS->GetTimeOfDayHours(), 9.0f, 1e-4f);
    TestTrue(FString::Printf(TEXT("the same tick re-aimed the sun for 09:00 (off by %.5f deg)"), SunErrorDeg(Sun, Source->SunRotationAtHour(9.0f))),
        SunErrorDeg(Sun, Source->SunRotationAtHour(9.0f)) < 1e-3);

    AddExpectedErrorPlain(TEXT("SetTimeOfDayHours refused: the time of day is owned by Tempo (ADR-0037)"),
        EAutomationExpectedErrorFlags::Contains, 1);
    TWS->SetTimeOfDayHours(3.0f);
    TestNotEqual(TEXT("RS's own setter is refused"), TWS->GetTimeOfDayHours(), 3.0f);

    // Teardown is the world's: destroying it Deinitializes the subsystem, once. The objects stay readable until GC.
    W.Destroy();
    TestNull(TEXT("world teardown drops the source"), TT->GetSource());
    TestFalse(TEXT("...and unbinds the sun from RS's hour"), TWS->OnTimeOfDayChanged.IsBoundToObject(TT));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSTempoRateAdvancesTest, "RealisticSensorsTempo.Tempo.RateAdvances", TestFlags)

bool FRSTempoRateAdvancesTest::RunTest(const FString& Parameters)
{
    FGameWorld W;
    ATempoDateTimeSystem* DT = W.World->SpawnActor<ATempoDateTimeSystem>();
    ATempoGeoReferencingSystem* Geo = W.World->SpawnActor<ATempoGeoReferencingSystem>();
    UTempoThermalSubsystem* TT = W.World->GetSubsystem<UTempoThermalSubsystem>();
    UThermalWorldSubsystem* TWS = W.World->GetSubsystem<UThermalWorldSubsystem>();
    if (!DT || !Geo || !TT || !TWS)
    {
        AddError(TEXT("Tempo actors or subsystems missing on a Game world"));
        return false;
    }
    // This test is about the default mode (the thermal clock advances by the owner's span). A consuming project may
    // start its worlds in another one (DefaultGame.ini OwnerPhysicsClock=WorldSeconds), so the test sets it; the
    // world is the test's own, so nothing is restored.
    TWS->SetOwnerPhysicsClock(EThermalOwnerPhysicsClock::FollowOwner);
    constexpr float Rate = 60.0f;   // one Tempo minute per world second
    SetSimDateTime(*DT, FDateTime(2024, 4, 3, 10, 0, 0));
    SetDayCycleRate(*DT, Rate);
    if (!TestTrue(TEXT("installs"), TT->Install(*W.World)))
    {
        return false;
    }
    // NOTE: an actor registers its tick function in its BeginPlay, which these tests avoid (a second Game world's
    // BeginPlay trips Tempo's TempoServer ensure in the spike). Registering the date/time actor's tick directly is the
    // one thing BeginPlay would have done for it here; it ticks in its own group (TG_PrePhysics), before RS's thermal
    // tick (TickObjects), as in a played world.
    DT->RegisterAllActorTickFunctions(true, false);
    // A second reader of the same clock: each of its samples sees exactly one world tick, and reading it takes nothing
    // from the installed source's samples (each source keeps its own last-sampled instant).
    FTempoThermalTimeSource Probe(DT, Geo, nullptr);
    Probe.Sample();

    for (int32 Tick = 0; Tick < 3; ++Tick)
    {
        const FDateTime TempoBefore = DT->GetDateTime();
        const double ThermalBefore = TWS->GetThermalSeconds();
        const float HourBefore = TWS->GetTimeOfDayHours();
        // NOTE: the tick manager queues a tick function at most once per GFrameCounter, and this whole test runs inside
        // one engine frame: without a new frame number only the first World->Tick ticks the actor (measured: ticks 1
        // and 2 advanced Tempo's clock by 0). The engine loop advances it once per frame; so does this one.
        ++GFrameCounter;
        W.World->Tick(LEVELTICK_All, 0.1f);

        // The world delta this tick is the WORLD's (Tempo's world settings may fix it up), not the 0.1 asked for.
        const double WorldDelta = W.World->GetDeltaSeconds();
        const double Expected = Rate * WorldDelta;
        const FString What = FString::Printf(TEXT("tick %d (world delta %.4f s, expected advance %.4f s)"), Tick, WorldDelta, Expected);
        if (!TestTrue(What + TEXT(": the world advanced (else every check below passes on zero)"), Expected > 1.0))
        {
            break;
        }
        const double Observed = (DT->GetDateTime() - TempoBefore).GetTotalSeconds();
        TestEqual(What + TEXT(": Tempo's clock advanced rate x world delta"), Observed, Expected, 1e-4);
        bool bJumped = true;
        FTempoThermalTimeSource::ContinuousPart(Observed, Rate, WorldDelta, bJumped);
        TestFalse(What + TEXT(": the step/jump rule reads it as a step"), bJumped);
        TestEqual(What + TEXT(": Sample() reports it continuous"), Probe.Sample().ContinuousSeconds, Expected, 1e-4);
        TestEqual(What + TEXT(": RS's thermal clock advanced by the same"), TWS->GetThermalSeconds() - ThermalBefore, Expected, 1e-3);
        TestEqual(What + TEXT(": RS's hour advanced by the same / 3600"),
            static_cast<double>(TWS->GetTimeOfDayHours() - HourBefore), Expected / 3600.0, 5e-6);
    }
    DT->RegisterAllActorTickFunctions(false, false);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSTempoDateTimeDestroyedTest, "RealisticSensorsTempo.Tempo.DateTimeDestroyed", TestFlags)

bool FRSTempoDateTimeDestroyedTest::RunTest(const FString& Parameters)
{
    FGameWorld W;
    ATempoDateTimeSystem* DT = W.World->SpawnActor<ATempoDateTimeSystem>();
    ATempoGeoReferencingSystem* Geo = W.World->SpawnActor<ATempoGeoReferencingSystem>();
    UTempoThermalSubsystem* TT = W.World->GetSubsystem<UTempoThermalSubsystem>();
    UThermalWorldSubsystem* TWS = W.World->GetSubsystem<UThermalWorldSubsystem>();
    if (!DT || !Geo || !TT || !TWS)
    {
        AddError(TEXT("Tempo actors or subsystems missing on a Game world"));
        return false;
    }
    if (!TestTrue(TEXT("installs"), TT->Install(*W.World)))
    {
        return false;
    }
    AActor* OldSunActor = TT->GetSunActor();
    TestNotNull(TEXT("RS's sun actor exists"), OldSunActor);
    FTempoThermalTimeSource Probe(DT, Geo, nullptr);

    // A scene reset destroys Tempo's date/time actor.
    W.World->DestroyActor(DT);
    TestNull(TEXT("the source is dropped"), TT->GetSource());
    TestTrue(TEXT("RS owns its clock again"), TWS->GetTimeSource() == nullptr);
    TestFalse(TEXT("RS's Tempo sun is destroyed"), IsValid(OldSunActor));
    TestTrue(TEXT("a source whose date/time actor is gone samples a NaN hour (RS keeps its last), never noon"),
        FMath::IsNaN(Probe.Sample().TimeOfDayHours));
    TWS->SetTimeOfDayHours(7.0f);
    TestEqual(TEXT("RS's own setter works again"), TWS->GetTimeOfDayHours(), 7.0f, 1e-4f);

    // Tempo's world control spawns a date/time actor again: it installs, with a new sun.
    ATempoDateTimeSystem* DT2 = W.World->SpawnActor<ATempoDateTimeSystem>();
    TestNotNull(TEXT("a date/time actor spawned again"), DT2);
    TestNotNull(TEXT("the re-spawned date/time actor installed"), TT->GetSource());
    TestTrue(TEXT("...as RS's time source"), TT->GetSource() && TWS->GetTimeSource() == TT->GetSource());
    TestTrue(TEXT("...with a new, live sun that is THE sun"), IsValid(TT->GetSunActor()) && TT->GetSunActor() != OldSunActor
        && TT->GetSource() && TWS->FindDirectionalSource() == TT->GetSource()->GetSun());
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSTempoNoTempoNoSourceTest, "RealisticSensorsTempo.Tempo.NoTempoNoSource", TestFlags)

bool FRSTempoNoTempoNoSourceTest::RunTest(const FString& Parameters)
{
    FGameWorld W;
    UTempoThermalSubsystem* TT = W.World->GetSubsystem<UTempoThermalSubsystem>();
    UThermalWorldSubsystem* TWS = W.World->GetSubsystem<UThermalWorldSubsystem>();
    if (!TT || !TWS)
    {
        AddError(TEXT("subsystems missing on a Game world"));
        return false;
    }
    TestFalse(TEXT("no Tempo date/time: nothing installed"), TT->Install(*W.World));
    TestTrue(TEXT("RS keeps its own clock"), TWS->GetTimeSource() == nullptr);
    TWS->SetTimeOfDayHours(7.0f);
    TestEqual(TEXT("RS's own setter works"), TWS->GetTimeOfDayHours(), 7.0f, 1e-4f);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSTempoSunMismatchCauseTest, "RealisticSensorsTempo.Tempo.SunMismatchCause", TestFlags)

bool FRSTempoSunMismatchCauseTest::RunTest(const FString& Parameters)
{
    using FYear = TOptional<int32>;
    const FVector Rs(0.6, 0.0, -0.8);
    const FVector Tempo(0.0, 0.6, -0.8);
    const FString Sky = TEXT("TempoSunSky_0");

    // The measured small case (0.309 deg, SunSky 2019, clock 2024): the Year IS the cause.
    FString Cause = UTempoThermalSubsystem::DescribeSunMismatchCause(0.309, FYear(2019), FYear(2024), Sky, Rs, Tempo);
    TestTrue(FString::Printf(TEXT("small mismatch, years differ: the Year is named (got:%s)"), *Cause),
        Cause.Contains(TEXT("TempoSunSky_0's Year is 2019 but Tempo's clock is in 2024")));
    Cause = UTempoThermalSubsystem::DescribeSunMismatchCause(UTempoThermalSubsystem::MaxYearSunMismatchDeg, FYear(2019), FYear(2024), Sky, Rs, Tempo);
    TestTrue(TEXT("at the bound: still the Year"), Cause.Contains(TEXT("a TempoSunSky defect")));

    // The measured large case (94.5 deg with the same two years): a year cannot explain it.
    Cause = UTempoThermalSubsystem::DescribeSunMismatchCause(94.5, FYear(2019), FYear(2024), Sky, Rs, Tempo);
    TestFalse(FString::Printf(TEXT("large mismatch: the Year is NOT blamed (got:%s)"), *Cause), Cause.Contains(TEXT("a TempoSunSky defect")));
    TestTrue(TEXT("...it says so"), Cause.Contains(TEXT("The cause is not the SunSky's Year")));
    TestTrue(TEXT("...still reports the two years"), Cause.Contains(TEXT("2019")) && Cause.Contains(TEXT("2024")));
    TestTrue(TEXT("...and gives both directions"), Cause.Contains(Rs.ToString()) && Cause.Contains(Tempo.ToString()));
    Cause = UTempoThermalSubsystem::DescribeSunMismatchCause(UTempoThermalSubsystem::MaxYearSunMismatchDeg + 0.01, FYear(2019), FYear(2024), Sky, Rs, Tempo);
    TestFalse(TEXT("just over the bound: not the Year"), Cause.Contains(TEXT("a TempoSunSky defect")));

    // Years agree, or cannot be read: never the Year, whatever the size.
    Cause = UTempoThermalSubsystem::DescribeSunMismatchCause(0.2, FYear(2024), FYear(2024), Sky, Rs, Tempo);
    TestTrue(FString::Printf(TEXT("years agree: not the Year (got:%s)"), *Cause),
        Cause.Contains(TEXT("The cause is not the SunSky's Year")) && Cause.Contains(TEXT("Year is the clock's, 2024")));
    Cause = UTempoThermalSubsystem::DescribeSunMismatchCause(0.2, FYear(), FYear(2024), Sky, Rs, Tempo);
    TestTrue(FString::Printf(TEXT("Year unreadable: said (got:%s)"), *Cause), Cause.Contains(TEXT("Year could not be read")));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSTempoDrivenSunLightTest, "RealisticSensorsTempo.Tempo.DrivenSunLight", TestFlags)

bool FRSTempoDrivenSunLightTest::RunTest(const FString& Parameters)
{
    FGameWorld W;
    AActor* Sky = W.World->SpawnActor<AActor>();
    if (!Sky) { AddError(TEXT("could not spawn the stand-in sky actor")); return false; }
    USceneComponent* Root = NewObject<USceneComponent>(Sky, TEXT("Root"));
    Sky->SetRootComponent(Root);
    Root->RegisterComponent();
    TestNull(TEXT("no directional light: nothing to check against"), UTempoThermalSubsystem::FindDrivenSunLight(*Sky));

    // What the 94.5 deg Warning compared: a light the actor owns, in its world, unregistered and with no attach parent.
    UDirectionalLightComponent* Stale = NewObject<UDirectionalLightComponent>(Sky, TEXT("StaleLight"));
    TestFalse(TEXT("precondition: the stale light is not registered"), Stale->IsRegistered());
    TestTrue(TEXT("precondition: ...and the actor owns it"), Stale->GetOwner() == Sky);
    TestNull(TEXT("only an unregistered light: not compared (the check is retried later)"),
        UTempoThermalSubsystem::FindDrivenSunLight(*Sky));

    UDirectionalLightComponent* Live = NewObject<UDirectionalLightComponent>(Sky, TEXT("LiveLight"));
    Live->SetupAttachment(Root);
    Live->RegisterComponent();
    TestTrue(TEXT("precondition: the live light is registered"), Live->IsRegistered());
    TestTrue(TEXT("the registered light is the one compared, not the stale one"),
        UTempoThermalSubsystem::FindDrivenSunLight(*Sky) == Live);

    Live->DestroyComponent();
    TestNull(TEXT("after the live light is destroyed: none again"), UTempoThermalSubsystem::FindDrivenSunLight(*Sky));
    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS

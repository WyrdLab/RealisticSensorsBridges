#include "TempoThermalSubsystem.h"

#include "RealisticSensorsTempoModule.h"
#include "TempoThermalTimeSource.h"
#include "Components/DirectionalLightComponent.h"
#include "Control/ThermalObjectComponent.h"
#include "Control/ThermalWorldSubsystem.h"
#include "EngineUtils.h"
#include "TempoDateTimeSystem.h"
#include "TempoGeoReferencingSystem.h"
#include "UObject/UObjectIterator.h"
#include "UObject/UnrealType.h"

bool UTempoThermalSubsystem::ShouldCreateSubsystem(UObject* Outer) const
{
    const UWorld* World = Cast<UWorld>(Outer);
    return World && (World->WorldType == EWorldType::Game || World->WorldType == EWorldType::PIE);
}

void UTempoThermalSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
    Super::OnWorldBeginPlay(InWorld);
    Install(InWorld);
    // Armed whether or not that installed: a date/time actor spawned later installs, and so does one re-spawned after
    // the installed one was destroyed (a scene reset).
    ArmSpawnHandler(InWorld);
}

void UTempoThermalSubsystem::ArmSpawnHandler(UWorld& World)
{
    if (!ActorSpawnedHandle.IsValid())
    {
        ActorSpawnedHandle = World.AddOnActorSpawnedHandler(
            FOnActorSpawned::FDelegate::CreateUObject(this, &UTempoThermalSubsystem::OnActorSpawned));
    }
}

void UTempoThermalSubsystem::OnActorSpawned(AActor* Actor)
{
    // A spawned date/time actor installs once its georeference exists too (Install says which is missing otherwise).
    if (!Source && (Actor->IsA<ATempoDateTimeSystem>() || Actor->IsA<ATempoGeoReferencingSystem>()))
    {
        if (UWorld* World = GetWorld())
        {
            InstallFrom(*World, /*bFromSpawn*/ true);
        }
    }
}

void UTempoThermalSubsystem::ConfigureSun(UThermalObjectComponent& InSun)
{
    InSun.Shape = EThermalSourceShape::Directional;
    InSun.Mobility = EComponentMobility::Movable;
    // Held at the solar disc's temperature; the solver uses the sun's DIRECTION (and SolarBulkGain_C), not this as a
    // source temperature (ThermalWorldSubsystem solar bulk-load NOTE). It reaches materials as Sun_Temperature_K.
    InSun.bSkipDynamics = true;
    InSun.Temperature_C = 5500.0f;
    InSun.SourceVisibility = 1.0f;
}

bool UTempoThermalSubsystem::InstallFrom(UWorld& World, bool bFromSpawn)
{
    // Quiet lookups: Tempo's own GetTempoDateTimeSystem logs an Error when there is none, and a world without Tempo's
    // clock is an ordinary RS world, not an error.
    ATempoDateTimeSystem* DateTime = nullptr;
    for (TActorIterator<ATempoDateTimeSystem> It(&World); It; ++It)
    {
        if (DateTime)
        {
            UE_LOG(LogRealisticSensorsTempo, Error,
                TEXT("two ATempoDateTimeSystem actors (%s, %s): Tempo supports one; RS follows %s"),
                *DateTime->GetName(), *It->GetName(), *DateTime->GetName());
            break;
        }
        DateTime = *It;
    }
    if (!DateTime)
    {
        UE_LOG(LogRealisticSensorsTempo, Log, TEXT("%s: no ATempoDateTimeSystem: RS keeps its own thermal clock and sun"),
            *World.GetName());
        return false;
    }
    TActorIterator<ATempoGeoReferencingSystem> GeoRefIt(&World);
    ATempoGeoReferencingSystem* GeoRef = GeoRefIt ? *GeoRefIt : nullptr;
    UThermalWorldSubsystem* TWS = World.GetSubsystem<UThermalWorldSubsystem>();
    if (!GeoRef || !TWS)
    {
        // From a spawn, a missing georeference is the ordinary middle of a setup that spawns the date/time actor first:
        // the georeference's own spawn installs. At BeginPlay nothing else is coming, so it is an Error.
        const bool bExpectedMidSetup = bFromSpawn && !GeoRef && TWS;
        const FString Message = FString::Printf(
            TEXT("%s has Tempo's date/time but %s: RS cannot follow Tempo and keeps its own thermal clock and sun%s"),
            *World.GetName(), !GeoRef ? TEXT("no ATempoGeoReferencingSystem (the sun needs the place)")
                                      : TEXT("no UThermalWorldSubsystem"),
            bExpectedMidSetup ? TEXT(" (until a georeference is spawned)") : TEXT(""));
        if (bExpectedMidSetup)
        {
            UE_LOG(LogRealisticSensorsTempo, Log, TEXT("%s"), *Message);
        }
        else
        {
            UE_LOG(LogRealisticSensorsTempo, Error, TEXT("%s"), *Message);
        }
        return false;
    }

    // Unnamed: a requested name can collide with an actor pending destruction (a re-install after a scene reset).
    FActorSpawnParameters Params;
    Params.ObjectFlags |= RF_Transient;
    AActor* NewSunActor = World.SpawnActor<AActor>(Params);
    if (!NewSunActor)
    {
        UE_LOG(LogRealisticSensorsTempo, Error,
            TEXT("%s: could not spawn RS's thermal sun actor: RS cannot follow Tempo and keeps its own thermal clock and sun"),
            *World.GetName());
        return false;
    }
    UThermalObjectComponent* NewSun = NewObject<UThermalObjectComponent>(NewSunActor, TEXT("TempoThermalSun"));
    ConfigureSun(*NewSun);
    NewSunActor->SetRootComponent(NewSun);
    NewSunActor->AddInstanceComponent(NewSun);
    NewSun->RegisterComponent();
#if WITH_EDITOR
    NewSunActor->SetActorLabel(TEXT("RS_TempoThermalSun"));
#endif

    Source = MakeShared<FTempoThermalTimeSource>(DateTime, GeoRef, NewSun);
    Thermal = TWS;
    DateTimeActor = DateTime;
    SunActor = NewSunActor;
    Sun = NewSun;
    DateTime->OnDestroyed.AddDynamic(this, &UTempoThermalSubsystem::OnDateTimeDestroyed);
    // Aim on every thermal hour change, in the same call (no tick in which the sun lags the hour): Tempo's steps, a
    // spin-up's march and the jumps all come through here.
    HourChangedHandle = TWS->OnTimeOfDayChanged.AddUObject(this, &UTempoThermalSubsystem::AimSun);
    TWS->SetTimeSource(Source);
    AimSun(Source->TempoHourNow().Get(12.0f));
    UE_LOG(LogRealisticSensorsTempo, Log, TEXT("%s: RS follows Tempo's clock (%s) and sun (%s)"), *World.GetName(),
        *DateTime->GetName(), *GeoRef->GetName());
    return true;
}

void UTempoThermalSubsystem::Uninstall()
{
    if (UThermalWorldSubsystem* TWS = Thermal.Get())
    {
        TWS->OnTimeOfDayChanged.Remove(HourChangedHandle);
        if (Source && TWS->GetTimeSource() == Source.Get())
        {
            TWS->SetTimeSource(nullptr);
        }
    }
    if (AActor* DT = DateTimeActor.Get(/*bEvenIfPendingKill*/ true))
    {
        DT->OnDestroyed.RemoveDynamic(this, &UTempoThermalSubsystem::OnDateTimeDestroyed);
    }
    HourChangedHandle.Reset();
    Source.Reset();
    Thermal.Reset();
    DateTimeActor.Reset();
    Sun.Reset();
    bCheckedAgainstTempoLight = false;
    TempoLightLookups = 0;
}

void UTempoThermalSubsystem::OnDateTimeDestroyed(AActor* DestroyedActor)
{
    AActor* OldSun = SunActor.Get();
    SunActor.Reset();
    Uninstall();
    UWorld* World = GetWorld();
    if (!World || World->bIsTearingDown)
    {
        return;   // the world is going; its sun goes with it
    }
    if (OldSun)
    {
        OldSun->Destroy();
    }
    UE_LOG(LogRealisticSensorsTempo, Log,
        TEXT("%s: Tempo's date/time actor %s was destroyed: RS owns its thermal clock and sun again, until a date/time actor "
             "is spawned again (which installs again)"),
        *World->GetName(), *GetNameSafe(DestroyedActor));
    ArmSpawnHandler(*World);
}

void UTempoThermalSubsystem::AimSun(float Hour)
{
    UThermalObjectComponent* S = Sun.Get();
    if (!S || !Source)
    {
        return;
    }
    const TOptional<FRotator> Rotation = Source->SunRotationAtHour(Hour);
    if (!Rotation.IsSet())
    {
        return;
    }
    S->SetWorldRotation(Rotation.GetValue());
    const TOptional<float> TempoHour = Source->TempoHourNow();
    const UWorld* World = GetWorld();
    // Checked once, at Tempo's own hour, after the first tick (TempoSunSky aims its light from Tempo's clock event).
    // Retried at every such aim until a TempoSunSky exists (a setup may spawn it after the date/time actor), up to
    // MaxTempoLightLookups.
    if (!bCheckedAgainstTempoLight && TempoLightLookups < MaxTempoLightLookups && TempoHour.IsSet()
        && FMath::Abs(TempoHour.GetValue() - Hour) < 1e-3f && World && World->GetTimeSeconds() > 0.0)
    {
        bCheckedAgainstTempoLight = CheckAgainstTempoLight(Rotation.GetValue());
    }
}

namespace
{
    /** The Blueprint-declared numeric, bool and enum variables of Object, "Name=Value ..." (SunSky's inputs are
     *  Blueprint variables, not C++ properties). Diagnostics only. */
    FString DescribeBlueprintVariables(const UObject& Object)
    {
        TArray<FString> Parts;
        for (TFieldIterator<FProperty> It(Object.GetClass()); It; ++It)
        {
            const FProperty* P = *It;
            const UClass* Declaring = P->GetOwnerClass();
            if (!Declaring || Declaring->HasAnyClassFlags(CLASS_Native)
                || !(P->IsA<FNumericProperty>() || P->IsA<FBoolProperty>() || P->IsA<FEnumProperty>()))
            {
                continue;
            }
            FString Value;
            P->ExportText_InContainer(0, Value, &Object, nullptr, nullptr, PPF_None);
            Parts.Add(FString::Printf(TEXT("%s=%s"), *P->GetName(), *Value));
        }
        return FString::Join(Parts, TEXT(" "));
    }
}

const UDirectionalLightComponent* UTempoThermalSubsystem::FindDrivenSunLight(const AActor& SunSky)
{
    if (const FObjectPropertyBase* Variable = FindFProperty<FObjectPropertyBase>(SunSky.GetClass(), TEXT("DirectionalLight")))
    {
        const UDirectionalLightComponent* Light =
            Cast<UDirectionalLightComponent>(Variable->GetObjectPropertyValue_InContainer(&SunSky));
        if (IsValid(Light) && Light->IsRegistered())
        {
            return Light;
        }
    }
    TInlineComponentArray<UDirectionalLightComponent*> Lights(&SunSky);
    for (const UDirectionalLightComponent* Light : Lights)
    {
        if (IsValid(Light) && Light->IsRegistered())
        {
            return Light;
        }
    }
    return nullptr;
}

FString UTempoThermalSubsystem::DescribeSunMismatchCause(double Deg, TOptional<int32> SkyYear, TOptional<int32> ClockYear,
    const FString& SkyName, const FVector& RsSunForward, const FVector& TempoLightForward)
{
    const bool bYearsKnown = SkyYear.IsSet() && ClockYear.IsSet();
    const bool bYearsDiffer = bYearsKnown && SkyYear.GetValue() != ClockYear.GetValue();
    if (bYearsDiffer && Deg <= MaxYearSunMismatchDeg)
    {
        // The one small cause measured so far (MaxSunMismatchDeg NOTE): the SunSky's own Year is not the clock's.
        return FString::Printf(TEXT(" %s's Year is %d but Tempo's clock is in %d: Tempo's rendered sun is that "
            "year's (a TempoSunSky defect); RS follows the clock."), *SkyName, SkyYear.GetValue(), ClockYear.GetValue());
    }
    const FString Years = bYearsDiffer
        ? FString::Printf(TEXT("%s's Year is %d against the clock's %d, but a year moves the sun by at most about %.2f deg"),
            *SkyName, SkyYear.GetValue(), ClockYear.GetValue(), MaxYearSunMismatchDeg)
        : bYearsKnown
            ? FString::Printf(TEXT("%s's Year is the clock's, %d"), *SkyName, ClockYear.GetValue())
            : FString::Printf(TEXT("%s's Year could not be read"), *SkyName);
    return FString::Printf(TEXT(" The cause is not the SunSky's Year (%s). RS's sun points along %s, Tempo's light along %s: "
        "compare the SunSky's place, date and time inputs below with Tempo's clock and georeference."),
        *Years, *RsSunForward.ToString(), *TempoLightForward.ToString());
}

bool UTempoThermalSubsystem::CheckAgainstTempoLight(const FRotator& Computed)
{
    ++TempoLightLookups;
    // Directional lights only (a handful per world), not every actor: this runs at every aim until one is found.
    const UWorld* World = GetWorld();
    const UDirectionalLightComponent* TempoLight = nullptr;
    for (TObjectIterator<UDirectionalLightComponent> It; It && !TempoLight; ++It)
    {
        const AActor* Owner = It->GetOwner();
        if (It->GetWorld() == World && Owner && Owner->GetClass()->GetName().Contains(TEXT("TempoSunSky")))
        {
            // This light only names the SunSky actor; the light compared is the one that actor's graph aims.
            TempoLight = FindDrivenSunLight(*Owner);
        }
    }
    if (!TempoLight)
    {
        if (TempoLightLookups == 1)
        {
            UE_LOG(LogRealisticSensorsTempo, Log, TEXT("no TempoSunSky directional light (yet) to check RS's thermal sun against"));
        }
        else if (TempoLightLookups == MaxTempoLightLookups)
        {
            UE_LOG(LogRealisticSensorsTempo, Log,
                TEXT("still no TempoSunSky directional light after %d looks: RS's thermal sun is not checked against Tempo's"),
                TempoLightLookups);
        }
        return false;
    }
    const double Deg = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(
        FVector::DotProduct(Computed.Vector(), TempoLight->GetForwardVector()), -1.0, 1.0)));
    // The light's own inputs, to explain a residual: its world and relative rotation, its parent's rotation, and the
    // SunSky Blueprint's variables (latitude, longitude, time zone, date, solar time, north offset, ...).
    const USceneComponent* Parent = TempoLight->GetAttachParent();
    const FString Inputs = FString::Printf(TEXT("Tempo's light %s (relative %s, parent %s); %s: %s"),
        *TempoLight->GetComponentRotation().ToString(), *TempoLight->GetRelativeRotation().ToString(),
        Parent ? *Parent->GetComponentRotation().ToString() : TEXT("none"), *TempoLight->GetOwner()->GetName(),
        *DescribeBlueprintVariables(*TempoLight->GetOwner()));
    if (Deg > MaxSunMismatchDeg)
    {
        const FIntProperty* YearProperty = FindFProperty<FIntProperty>(TempoLight->GetOwner()->GetClass(), TEXT("Year"));
        const TOptional<FDateTime> Clock = Source ? Source->TempoDateTimeNow() : TOptional<FDateTime>();
        const FString Cause = DescribeSunMismatchCause(Deg,
            YearProperty ? TOptional<int32>(YearProperty->GetPropertyValue_InContainer(TempoLight->GetOwner())) : TOptional<int32>(),
            Clock.IsSet() ? TOptional<int32>(Clock->GetYear()) : TOptional<int32>(),
            TempoLight->GetOwner()->GetName(), Computed.Vector(), TempoLight->GetForwardVector());
        UE_LOG(LogRealisticSensorsTempo, Warning,
            TEXT("RS's thermal sun (%s) and Tempo's light differ by %.3f deg: the thermal and the rendered sun disagree.%s %s"),
            *Computed.ToString(), Deg, *Cause, *Inputs);
    }
    else
    {
        UE_LOG(LogRealisticSensorsTempo, Log, TEXT("RS's thermal sun matches Tempo's light within %.3f deg (%s). %s"), Deg,
            *Computed.ToString(), *Inputs);
    }
    return true;
}

void UTempoThermalSubsystem::Deinitialize()
{
    if (UWorld* World = GetWorld())
    {
        World->RemoveOnActorSpawnedHandler(ActorSpawnedHandle);
    }
    ActorSpawnedHandle.Reset();
    Uninstall();
    SunActor.Reset();
    Super::Deinitialize();
}

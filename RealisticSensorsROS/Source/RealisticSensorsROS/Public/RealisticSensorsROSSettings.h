// ==========================================================================
// RealisticSensorsROS - Settings
// ==========================================================================
//
// Project settings for the 'ros' sink ([/Script/RealisticSensorsROS.RealisticSensorsROSSettings]
// in DefaultGame.ini, or -ini:Game:[/Script/RealisticSensorsROS.RealisticSensorsROSSettings]:Profile=Minimal).
//
// ==========================================================================
#pragma once

#include "CoreMinimal.h"
#include "Engine/DeveloperSettings.h"
#include "RealisticSensorsROSSettings.generated.h"

/**
 * Which topics the ros sink publishes. It selects the TOPIC SET, never
 * message content: a topic outside the profile is never advertised, and every message that is
 * published is complete — an absent topic is discoverable, a half-filled message is not.
 */
UENUM()
enum class ERosPublishProfile : uint8
{
    /** Every image channel that has a ROS message (raw depth and raw optical flow have none, and are never
     *  published), its camera_info (pinhole cameras only), the frame metadata, and, latched, sensor_config and
     *  every other text sidecar (instance_map). */
    Full,
    /** Temperature images (°C, 32FC1) and scene-colour images, their camera_info, and the frame
     *  metadata. No false-colour, grey, 16-bit, segmentation or other float images (emissivity, material
     *  id, the apparent-minus-surface difference); no sidecars. */
    Minimal
};

/**
 * Whether the ros sink publishes /clock (RS ADR-0037 §3). /clock must have ONE publisher; which one depends on who owns
 * simulation time, which only the project knows.
 */
UENUM()
enum class ERosClockMode : uint8
{
    /** The capture stamps on /clock, unless TempoROS's own clock server is on (then it owns /clock). */
    Auto,
    /** The capture stamps on /clock, whatever else publishes it (with TempoROS's clock server on: two publishers, an
     *  Error says so). */
    Always,
    /** No /clock from the sink: another simulator owns it (e.g. Gazebo, downstream of a Tempo-driven UE). */
    Never
};

/** Project Settings > Plugins > Realistic Sensors ROS: which topics the ros sink publishes, and whether it publishes
 *  /clock. Saved in DefaultGame.ini; both are read once, when the sink is first used. */
UCLASS(Config = Game, DefaultConfig, meta = (DisplayName = "Realistic Sensors ROS"))
class REALISTICSENSORSROS_API URealisticSensorsROSSettings : public UDeveloperSettings
{
    GENERATED_BODY()

public:
    /**
     * The topic set. Read ONCE, when the process-wide sink is created (its first use), and fixed
     * for the life of the process: the set is chosen at node creation, not per message.
     */
    UPROPERTY(Config, EditAnywhere, Category = "Topics")
    ERosPublishProfile Profile = ERosPublishProfile::Full;

    /**
     * /clock from the capture stamps: Auto, Always or Never. Read ONCE, with Profile, when the sink is created. The
     * sensor_config.json of each sensor the ros sink serves records the choice and whether /clock is published
     * (sinks.ros).
     */
    UPROPERTY(Config, EditAnywhere, Category = "Clock")
    ERosClockMode Clock = ERosClockMode::Auto;

    virtual FName GetCategoryName() const override { return TEXT("Plugins"); }
};

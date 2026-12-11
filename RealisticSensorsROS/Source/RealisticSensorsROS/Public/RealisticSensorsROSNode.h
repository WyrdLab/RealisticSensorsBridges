// ==========================================================================
// RealisticSensorsROS - names and QoS of the ros sink
// ==========================================================================
//
// Everything ROS in this process rides ONE UTempoROSNode ("realistic_sensors"), owned by this plugin
// (Private/RosTransport.h says why: destroying a TempoROS node/publisher/subscription during world
// cleanup hangs UE, so nothing may own a node per world). The node itself
// is private. What is public here is what a consumer needs to agree with the sink: its registry name,
// the rule that turns an RS name into a topic token, and the two QoS profiles its topics use.
// ==========================================================================
#pragma once

#include "CoreMinimal.h"

struct FROSQOSProfile;

namespace RSROS
{
    /** The registry name of the ros sink ("ros"): a world whose USensorWorldSubsystem::Sinks lists it
     *  publishes to ROS. */
    inline constexpr const TCHAR* RosSinkName = TEXT("ros");

    /** One ROS name token from an RS name: [A-Za-z0-9_] only, no "__", starting with a letter
     *  (a digit is illegal; a '_' would hide the topic — either gets an 'x' prefix), never empty.
     *  The ros sink's topic names are made with it; use it for any topic named after an RS_Name.
     *  @param Name  The RS name (an RS_Name, a host, sensor or channel name).
     *  @return Name with each character outside [A-Za-z0-9_] (non-ASCII letters included) made '_', each run
     *          of '_' cut to one, and an 'x' put before a leading digit or '_'; "unnamed" for an empty Name.
     *          Different names can give one token ("Cam-1" and "Cam 1" both give "Cam_1"). */
    REALISTICSENSORSROS_API FString SanitizeToken(const FString& Name);

    /** QoS for a stream topic or subscription: reliable, volatile, keep last 10. Every field is set, whatever
     *  FROSQOSProfile()'s defaults are in the TempoROS underneath (they differ by version) — use this,
     *  never a bare FROSQOSProfile().
     *  @return Depth 10 with bLimitedQueueSize (keep last), Reliable, Volatile, SystemDefault liveliness, and no
     *          custom deadline, lifespan or lease duration, nor shared memory. */
    REALISTICSENSORSROS_API FROSQOSProfile StreamQos();

    /** QoS for a latched topic: reliable, transient local, keep last 1 (a late joiner gets the last value).
     *  @return Depth 1 with bLimitedQueueSize (keep last), Reliable, TransientLocal, and every other field as
     *          StreamQos sets it. */
    REALISTICSENSORSROS_API FROSQOSProfile LatchedQos();
}

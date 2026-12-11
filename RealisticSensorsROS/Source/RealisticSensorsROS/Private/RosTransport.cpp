#include "RosTransport.h"

#include "RealisticSensorsROSNode.h"

#include "RealisticSensorsROSModule.h"

#include "TempoROS.h"
#include "TempoROSCommonConverters.h"
#include "TempoROSNode.h"

#include "rcl/context.h"
#include "rclcpp/contexts/default_context.hpp"

// Native ROS types published as themselves (TempoROS's identity converter); TempoROS needs a type
// descriptor for each (TempoROSConversion.h).
DEFINE_TEMPOROS_MESSAGE_TYPE_TRAITS(sensor_msgs::msg::Image)
DEFINE_TEMPOROS_MESSAGE_TYPE_TRAITS(sensor_msgs::msg::CameraInfo)
DEFINE_TEMPOROS_MESSAGE_TYPE_TRAITS(rosgraph_msgs::msg::Clock)

namespace RSROS
{
namespace
{
    constexpr const TCHAR* NodeName = TEXT("realistic_sensors");

    /**
     * The node of ONE rclcpp context. TempoROS re-initialises rclcpp (ShutdownROS -> InitROS) on a
     * hot reload or a TempoROS settings change: the global context object is re-used, but each init
     * is a new context instance with a new rcl instance id, and a node of the old instance can no
     * longer publish. So everything here is keyed by that id — the node, the failure to create one,
     * and the topics that failed to advertise.
     */
    struct FContextNode
    {
        uint64 ContextId = 0;              // rcl_context_get_instance_id; 0 = none yet
        UTempoROSNode* Node = nullptr;
        bool bCreateFailed = false;
        TSet<FString> FailedTopics;        // advertise failed: warned once, never retried in this context
    };

    // Game thread only, like the sink. See RosTransport.h for why no node is ever destroyed.
    FContextNode GCurrent;
    bool bNoContextReported = false;

    uint64 CurrentContextId()
    {
        const std::shared_ptr<rcl_context_t> Rcl = rclcpp::contexts::get_global_default_context()->get_rcl_context();
        return Rcl ? static_cast<uint64>(rcl_context_get_instance_id(Rcl.get())) : 0;
    }

    /** Caller names who asked in the log lines. */
    FContextNode* GetContextNode(const TCHAR* Caller)
    {
        check(IsInGameThread());
        if (!FTempoROSModule::IsROSInitialized())
        {
            if (!bNoContextReported)
            {
                bNoContextReported = true;
                UE_LOG(LogRealisticSensorsROS, Error,
                    TEXT("%s: ROS is not initialized (see LogTempoROS); nothing goes out while it is down (reported once)"), Caller);
            }
            return nullptr;
        }
        bNoContextReported = false;

        const uint64 ContextId = CurrentContextId();
        if (ContextId != GCurrent.ContextId)
        {
            if (GCurrent.Node)
            {
                // NOTE: the previous context's node stays ROOTED — dropping it would let GC destroy it,
                // and destroying a TempoROS node can hang UE. It is dead weight, one per
                // re-init, until process exit.
                UE_LOG(LogRealisticSensorsROS, Warning,
                    TEXT("%s: the rclcpp context was re-initialized (TempoROS hot reload / settings change); "
                         "creating a new '%s' node, the old one is left alive and unused"), Caller, NodeName);
            }
            GCurrent = FContextNode();
            GCurrent.ContextId = ContextId;
        }
        if (!GCurrent.Node && !GCurrent.bCreateFailed)
        {
            GCurrent.Node = UTempoROSNode::Create(NodeName, GetTransientPackage(), /*bAutoTick*/ false);
            if (!GCurrent.Node)
            {
                GCurrent.bCreateFailed = true;
                UE_LOG(LogRealisticSensorsROS, Error,
                    TEXT("%s: TempoROS node '%s' could not be created (see LogTempoROS); nothing is published "
                         "until rclcpp is re-initialized"), Caller, NodeName);
                return nullptr;
            }
            // DEBT: never RemoveFromRoot — see RosTransport.h.
            GCurrent.Node->AddToRoot();
            UE_LOG(LogRealisticSensorsROS, Log, TEXT("%s: process-wide node '%s' up (rcl context %llu)"), Caller,
                NodeName, GCurrent.ContextId);
        }
        return GCurrent.Node ? &GCurrent : nullptr;
    }

    /** Advertise Topic (absolute: no node-name prefix) on first use, then publish. A topic that
     *  failed to advertise is not retried per record: Error once, then refused. */
    template <typename MessageType>
    bool PublishOn(const FString& Topic, const MessageType& Message, const FROSQOSProfile& Qos)
    {
        FContextNode* Ctx = GetContextNode(TEXT("ros sink"));
        if (!Ctx)
        {
            return false;
        }
        if (!Ctx->Node->GetPublishers().Contains(Topic))
        {
            if (Ctx->FailedTopics.Contains(Topic))
            {
                return false;
            }
            if (!Ctx->Node->AddPublisher<MessageType>(Topic, Qos, /*bPrependNodeName*/ false))
            {
                Ctx->FailedTopics.Add(Topic);
                UE_LOG(LogRealisticSensorsROS, Error,
                    TEXT("ros sink: could not advertise %s (see LogTempoROS); its records are refused, not retried"), *Topic);
                return false;
            }
            UE_LOG(LogRealisticSensorsROS, Log, TEXT("ros sink: advertised %s (%s)"),
                *Topic, *TMessageTypeTraits<MessageType>::MessageTypeDescriptor.ToString());
        }
        return Ctx->Node->Publish<MessageType>(Topic, Message);
    }

    /** Every FROSQOSProfile field set explicitly; the Deadline/Lifespan/LeaseDuration VALUES are unused with their flags off. */
    FROSQOSProfile ExplicitQos(int32 Depth, EROSQOSDurability Durability)
    {
        FROSQOSProfile Qos(Depth);
        Qos.bLimitedQueueSize = true;
        Qos.Reliability = EROSQOSReliability::Reliable;
        Qos.Durability = Durability;
        Qos.bCustomDeadline = false;
        Qos.bCustomLifespan = false;
        Qos.Liveliness = EROSQOSLiveliness::SystemDefault;
        Qos.bCustomLeaseDuration = false;   // cebb6a8's ToROS writes LeaseDuration into LIFESPAN: keep this off
        Qos.bUseSharedMemory = false;
        return Qos;
    }
}

// NOTE: FROSQOSProfile()'s defaults are not stable across TempoROS versions. At cebb6a8 (the pin Tempo e20f56f carries)
// they are depth 0, SystemDefault reliability and durability, and custom deadline and lifespan on; from 8ecf925 (#79) they
// are the ROS 2 defaults. Under cebb6a8 the bare default made the stream camera_info and metadata topics latch at depth 1
// (Fast DDS's writer default), so a late-joining bag recorded the previous session's last metadata. Images go
// through image_transport, which takes only the depth and a latch flag from this profile. So set every field ourselves.
// Test: RealisticSensorsROS.Transport.ExplicitQos.
FROSQOSProfile StreamQos()
{
    return ExplicitQos(10, EROSQOSDurability::Volatile);
}

FROSQOSProfile LatchedQos()
{
    return ExplicitQos(1, EROSQOSDurability::TransientLocal);
}

void SpinProcessNode()
{
    check(IsInGameThread());
    // Spin only a node that exists and belongs to the LIVE context: spinning never creates one, and a
    // node of a re-initialized context is dead weight (its entities cannot talk).
    if (!GCurrent.Node || !FTempoROSModule::IsROSInitialized() || CurrentContextId() != GCurrent.ContextId)
    {
        return;
    }
    GCurrent.Node->Tick(0.0f);   // rclcpp::spin_some; TempoROS catches and logs an exception
}

bool FTempoRosTransport::PublishImage(const FString& Topic, const sensor_msgs::msg::Image& Message)
{
    return PublishOn(Topic, Message, StreamQos());
}

bool FTempoRosTransport::PublishCameraInfo(const FString& Topic, const sensor_msgs::msg::CameraInfo& Message)
{
    return PublishOn(Topic, Message, StreamQos());
}

bool FTempoRosTransport::PublishString(const FString& Topic, const FString& Text, bool bLatched)
{
    return PublishOn(Topic, Text, bLatched ? LatchedQos() : StreamQos());
}

bool FTempoRosTransport::PublishClock(const rosgraph_msgs::msg::Clock& Message)
{
    // The sink calls this when its Clock setting says so (RSROS::DecideClock, RS ADR-0037 §3): under Auto only while
    // TempoROS's own per-world clock server is OFF, so this node is the one /clock publisher; under Always
    // whatever that server does (two publishers; the module logs an Error at sink creation).
    return PublishOn(TEXT("/clock"), Message, LatchedQos());
}

}

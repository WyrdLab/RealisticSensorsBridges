// ==========================================================================
// RealisticSensorsROS - the TempoROS transport
// ==========================================================================
//
// ONE process-wide UTempoROSNode ("realistic_sensors") per rclcpp context, created on first use (the
// sink's first publish), rooted, and never destroyed: not per world, not
// when the sink is unregistered, not at module shutdown, and not when TempoROS re-initializes rclcpp
// (hot reload / settings change) —
// then a new node is made for the new context and the old one is left rooted and unused.
// WHY: destroying a TempoROS publisher during world cleanup never returns on this host — the
// StageRunner map re-open hung every stage (bisected to
// UTempoROSNode::BeginDestroy -> Publishers.Empty()). A node that outlives every world is never
// torn down by world travel.
//
// NOTE: exit teardown CRASHES — an intentional leak that a clean exit does not survive. At process
// exit UE purges every UObject, rooted ones included (StaticExit -> PurgeAllUObjectsOnExit), so the
// node's BeginDestroy does run then; measured on Windows with the node alive: heap corruption at
// exit. The workaround, and the rule: a run that used ROS ends by KILLING the process (the harnesses
// taskkill UE), never by a clean quit. Data already flushed (stop_recording) is not affected.
//
// NOTE: the node is created with bAutoTick false (auto-tick would bind it to ONE world) and is spun
// instead by the module's core ticker, every frame, on the game thread (SpinProcessNode): the node's
// parameter services are only served by a spin. The node is PRIVATE to this plugin — there is no
// accessor, so no other module can publish or subscribe on it (the one that existed was deleted with
// its only caller); a subscription would need one added here, and would be served by the same spin.
//
// ==========================================================================
#pragma once

#include "RosSensorSink.h"

namespace RSROS
{
    /** Spin the process-wide node once (rclcpp::spin_some) when it exists in the live context; never
     *  creates it. Game thread; the module's core ticker calls it every frame. */
    void SpinProcessNode();

    class FTempoRosTransport : public IRosTransport
    {
    public:
        virtual bool PublishImage(const FString& Topic, const sensor_msgs::msg::Image& Message) override;
        virtual bool PublishCameraInfo(const FString& Topic, const sensor_msgs::msg::CameraInfo& Message) override;
        virtual bool PublishString(const FString& Topic, const FString& Text, bool bLatched) override;
        virtual bool PublishClock(const rosgraph_msgs::msg::Clock& Message) override;
    };
}

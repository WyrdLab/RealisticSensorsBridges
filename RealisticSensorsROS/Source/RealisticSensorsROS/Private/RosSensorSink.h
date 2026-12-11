// ==========================================================================
// RealisticSensorsROS - the 'ros' sink
// ==========================================================================
//
// PURPOSE:
//   An ISensorSink (RS Core/SensorSink.h) that publishes every record it is handed as standard
//   ROS 2 messages. Registered as "ros" with FSensorSinkRegistry at module startup; a sink LIST
//   that names it (USensorWorldSubsystem::Sinks — Config, so DefaultGame.ini or a -ini: launch
//   override can set files+ros) routes output here.
//
// TOPICS (<base> = /rs/<host>/<sensor>, each name through RSROS::SanitizeToken; <host> is the actor's
// export name — its RS_Name tag value, else its full FName — the same in editor and cooked builds
// (RS ADR-0024 amendment 2026-09-25). Two sources that sanitize onto one topic: a Warning once per topic — what
// is left for records emitted outside a session; inside one RS refuses the second sensor (GetExportNameAddress).
// camera_info comes from the image record's own typed intrinsics (FSensorOutputRecord::CameraIntrinsics),
// never from sensor_config text: it is published with a perspective camera's image whether or not a
// sensor_config reached the sink. An orthographic camera publishes no camera_info — its scale is in its
// sensor_config — owner decision; an image record that carries no camera publishes none either.):
//
//   Topic                          Type                     Profile  QoS
//   <base>/<channel>/image_raw     sensor_msgs/Image        per tag  reliable, volatile, depth 10
//   <base>/<channel>/camera_info   sensor_msgs/CameraInfo   w/ image reliable, volatile, depth 10
//   <base>/<metadata channel>      std_msgs/String (JSON)   both     reliable, volatile, depth 10
//   <base>/sensor_config           std_msgs/String (JSON)   Full     reliable, TRANSIENT_LOCAL, depth 1
//   <base>/<other text sidecar>    std_msgs/String          Full     reliable, TRANSIENT_LOCAL, depth 1
//   /clock                         rosgraph_msgs/Clock      both     reliable, TRANSIENT_LOCAL, depth 1
//
//   Images publish through TempoROS's image_transport, so each image_raw also gets the transport
//   plugins' sub-topics (image_raw/compressed, ...). The image encoding follows the record's
//   ESensorPixelEncoding tag (table in RosMessageMapping.h), never the channel name. Session-level
//   records (FrameCosts, TrackedActors) and binary records are not published (refused): TrackedActors
//   would need a custom message type, which this plugin does not define (no module does today).
//   An image whose tag has no ROS message decided — raw depth, raw optical flow — is refused the same
//   way (RosMessageMapping.h ENCODINGS), and so is a per-frame DATA record (FSensorOutputRecord::
//   DataEncoding set: LiDAR points and labels, a .flo, DVS events), before its payload is read; and
//   a Rows record (a table that grows: IMU samples, the DVS diagnostic), with or without a frame.
//
// STAMPS AND /clock:
//   Every image of a frame carries that frame's Record.CaptureEndNs as header.stamp — capture_end_ns,
//   the join key: the frame's render instant, one stamp across every channel and sensor
//   (RS ADR-0034) — and the metadata JSON carries the same capture_start_ns / capture_end_ns the
//   files do. UE is the clock authority: the sink publishes /clock itself, that same instant
//   (Record.CaptureEndNs, so a DVS or IMU window that starts earlier cannot pull it back), when the
//   first record of a NEWER frame arrives — when the Clock setting says so (DecideClock: Auto publishes unless
//   TempoROS's own clock server is on, Always does, Never does not; RS ADR-0037 §3).
//   NOTE: /clock therefore advances per CAPTURED frame, not per engine tick: between captures (a
//   frozen Manual session) it stands still. It never goes backwards within a world — a record
//   older than the last published stamp (another sensor's late readback) does not move it — and a
//   new Game/PIE world re-arms it, because a new world (a re-opened map) restarts world time.
//
// THREADING: game thread only (ISensorSink::Consume contract).
//   DEBT: every image is copied TWICE on the game thread — the payload into the message
//   (RSROS::ToImage re-packs the pixels) and the message again inside TempoROS's Publish (its
//   identity converter returns the message by value) — before the rclcpp publish. An off-thread
//   publish holding the shared payload, packing straight into the message it hands to rclcpp,
//   would take both copies and the publish off the game thread; no measured run has needed it yet.
//
// ==========================================================================
#pragma once

#include "CoreMinimal.h"
#include "Core/SensorSink.h"
#include "RealisticSensorsROSSettings.h"
#include "RealisticSensorsROSNode.h"
#include "RosMessageMapping.h"

#include "rosgraph_msgs/msg/clock.hpp"

namespace RSROS
{
    // RosSinkName (the registry name) is public: RealisticSensorsROSNode.h.

    /**
     * Where the sink's messages go. The real one is a process-wide TempoROS node (RosTransport.h);
     * the tests pass a recorder, so the sink's routing, profile and clock logic run without ROS.
     * Each Publish* advertises the topic on first use with the QoS in the sink's topic table and
     * returns whether the message was handed to the middleware.
     */
    class IRosTransport
    {
    public:
        virtual ~IRosTransport() = default;
        virtual bool PublishImage(const FString& Topic, const sensor_msgs::msg::Image& Message) = 0;
        virtual bool PublishCameraInfo(const FString& Topic, const sensor_msgs::msg::CameraInfo& Message) = 0;
        virtual bool PublishString(const FString& Topic, const FString& Text, bool bLatched) = 0;
        virtual bool PublishClock(const rosgraph_msgs::msg::Clock& Message) = 0;
    };

    /** Whether the sink publishes /clock, and why (recorded per session). */
    struct FClockDecision
    {
        bool bPublish = true;
        FString Reason;
    };

    /** The /clock rule, pure: Mode is the Clock setting, bTempoClockServerOn TempoROSSettings' bPublishClock. */
    FClockDecision DecideClock(ERosClockMode Mode, bool bTempoClockServerOn);

    class FRosSensorSink : public ISensorSink
    {
    public:
        FRosSensorSink(ERosPublishProfile InProfile, TUniquePtr<IRosTransport> InTransport, ERosClockMode InClockMode,
            bool bTempoClockServerOn);
        virtual ~FRosSensorSink() override;

        virtual FName GetSinkName() const override { return FName(RosSinkName); }
        virtual bool Consume(const FSensorOutputRecord& Record) override;
        /** sinks.ros in every sensor_config.json: profile, clock_mode, clock_published, clock_reason, tempo_clock_server. */
        virtual void DescribeSession(FJsonObject& Out) const override;
        /** This sink addresses a sensor's records by its export name, whatever folder they are
         *  written to: the topic base "/rs/<host>/<sensor>", each name through SanitizeToken. RS
         *  refuses a second sensor with the same address while a running session holds it — two
         *  actors with one RS_Name, or two names the sanitiser spells alike ("Cam-1", "Cam_1") —
         *  so two sensors never interleave on one topic (RS FSensorExportClaims).
         *  Test: RealisticSensorsROS.Sink.ExportNameAddress. */
        virtual FString GetExportNameAddress(const FString& HostName, const FString& SensorName) const override;

        ERosPublishProfile GetProfile() const { return Profile; }

        /** Why the record this sink last refused was not published (null before the first
         *  refusal): RS counts a sink's refusals but not their reasons, and the tests hold each
         *  refusal to its own reason — a record refused for the wrong one is a path that would
         *  publish it once that other reason goes away. */
        const TCHAR* GetLastRefusal() const { return LastRefusal; }

        /** A new world's time starts over: let /clock follow it down. Called for every Game/PIE world
         *  initialization (FWorldDelegates::OnPostWorldInitialization); public for the tests. */
        void OnWorldChanged();

        /** The host's topic token: the record's HostName (the actor's export name), sanitized. */
        static FString HostToken(const FSensorOutputRecord& Record);
        /** "/rs/<host>/<sensor>" for a record's identity. */
        static FString TopicBase(const FSensorOutputRecord& Record);
        /** The same from the two names (each sanitized): THE one spelling of a sensor's topic base. */
        static FString TopicBase(const FString& HostName, const FString& SensorName);
        /** header.frame_id of a sensor's messages: "<host>/<sensor>", same host token as the topics.
         *  TODO(scope): no TF is published for it yet — the pose rides in the metadata JSON. */
        static std::string FrameId(const FSensorOutputRecord& Record);

    private:
        bool ConsumeImage(const FSensorOutputRecord& Record, const FString& Base);
        bool ConsumeFrameText(const FSensorOutputRecord& Record, const FString& Base);
        bool ConsumeSidecar(const FSensorOutputRecord& Record, const FString& Base);
        void AdvanceClock(int64 StampNs);
        /** false, and a Verbose line naming the record and why it was not published (Why: a literal). */
        bool Refuse(const FSensorOutputRecord& Record, const TCHAR* Why);
        /** Warning once per Key for the life of the sink (capture-rate problems must not flood). */
        void WarnOnce(const FString& Key, const FString& Message);
        /** Topic is published by Source (the unsanitized names it came from); a Warning once when a
         *  different source already sanitized onto the same topic. */
        void ClaimTopic(const FString& Topic, const FString& Source);

        const ERosPublishProfile Profile;
        TUniquePtr<IRosTransport> Transport;
        const ERosClockMode ClockMode;
        const bool bTempoClockServer;
        const FClockDecision ClockDecision;
        FDelegateHandle WorldInitHandle;
        TMap<FString, FString> TopicSources;

        bool bClockArmed = true;       // no stamp published since the last world change
        int64 LastClockNs = 0;
        TSet<FString> Warned;
        const TCHAR* LastRefusal = nullptr;
    };
}

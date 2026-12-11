#include "RosSensorSink.h"

#include "Dom/JsonObject.h"

#include "RealisticSensorsROSModule.h"

#include "Engine/World.h"

namespace RSROS
{

namespace
{
    /** The unsanitized names a topic came from, for collision reports. */
    FString SourceOf(const FSensorOutputRecord& Record, const FString& Leaf)
    {
        return FString::Printf(TEXT("%s|%s|%s"), *Record.HostName, *Record.SensorName, *Leaf);
    }
}

FClockDecision DecideClock(ERosClockMode Mode, bool bTempoClockServerOn)
{
    switch (Mode)
    {
        case ERosClockMode::Never:
            // Never silences only THIS sink: with TempoROS's clock server on, this process still publishes /clock.
            return { false, bTempoClockServerOn
                ? TEXT("Clock=Never: another simulator owns /clock, but TempoROS's clock server still publishes /clock from this process")
                : TEXT("Clock=Never: another simulator owns /clock") };
        case ERosClockMode::Always:
            return { true, bTempoClockServerOn
                ? TEXT("Clock=Always, and TempoROS's clock server is ALSO on: two /clock publishers")
                : TEXT("Clock=Always: the capture stamps") };
        case ERosClockMode::Auto:
        default:
            return bTempoClockServerOn
                ? FClockDecision{ false, TEXT("Clock=Auto: TempoROS's clock server is on and owns /clock") }
                : FClockDecision{ true, TEXT("Clock=Auto: the capture stamps") };
    }
}

FRosSensorSink::FRosSensorSink(ERosPublishProfile InProfile, TUniquePtr<IRosTransport> InTransport, ERosClockMode InClockMode,
    bool bTempoClockServerOn)
    : Profile(InProfile)
    , Transport(MoveTemp(InTransport))
    , ClockMode(InClockMode)
    , bTempoClockServer(bTempoClockServerOn)
    , ClockDecision(DecideClock(InClockMode, bTempoClockServerOn))
{
    check(Transport.IsValid());
    WorldInitHandle = FWorldDelegates::OnPostWorldInitialization.AddLambda(
        [this](UWorld* World, const UWorld::InitializationValues)
        {
            if (World && (World->WorldType == EWorldType::Game || World->WorldType == EWorldType::PIE))
            {
                OnWorldChanged();
            }
        });
}

FRosSensorSink::~FRosSensorSink()
{
    FWorldDelegates::OnPostWorldInitialization.Remove(WorldInitHandle);
}

FString FRosSensorSink::HostToken(const FSensorOutputRecord& Record)
{
    // HostName is the actor's export name — its RS_Name tag, else its full FName — the same in
    // editor and cooked builds (RS ADR-0024 amendment 2026-09-25).
    return SanitizeToken(Record.HostName);
}

FString FRosSensorSink::TopicBase(const FSensorOutputRecord& Record)
{
    return TopicBase(Record.HostName, Record.SensorName);
}

FString FRosSensorSink::TopicBase(const FString& HostName, const FString& SensorName)
{
    return FString::Printf(TEXT("/rs/%s/%s"), *SanitizeToken(HostName), *SanitizeToken(SensorName));
}

FString FRosSensorSink::GetExportNameAddress(const FString& HostName, const FString& SensorName) const
{
    return TopicBase(HostName, SensorName);
}

std::string FRosSensorSink::FrameId(const FSensorOutputRecord& Record)
{
    return TCHAR_TO_UTF8(*FString::Printf(TEXT("%s/%s"), *HostToken(Record), *SanitizeToken(Record.SensorName)));
}

void FRosSensorSink::ClaimTopic(const FString& Topic, const FString& Source)
{
    const FString* Owner = TopicSources.Find(Topic);
    if (!Owner)
    {
        TopicSources.Add(Topic, Source);
    }
    else if (*Owner != Source)
    {
        WarnOnce(Topic + TEXT("#collision"), FString::Printf(
            TEXT("%s is published by two sources that sanitize to the same name ('%s' and '%s'); their messages interleave"),
            *Topic, **Owner, *Source));
    }
}

void FRosSensorSink::WarnOnce(const FString& Key, const FString& Message)
{
    if (!Warned.Contains(Key))
    {
        Warned.Add(Key);
        UE_LOG(LogRealisticSensorsROS, Warning, TEXT("ros sink: %s (reported once)"), *Message);
    }
}

bool FRosSensorSink::Refuse(const FSensorOutputRecord& Record, const TCHAR* Why)
{
    // Verbose: RS counts a sink's refusals and reports the total per session; this names each one
    // (-LogCmds="LogRealisticSensorsROS Verbose").
    UE_LOG(LogRealisticSensorsROS, Verbose, TEXT("ros sink: not published: %s/%s %s (%s)"),
        *Record.HostName, *Record.SensorName, *Record.GetRelativeFilePath(), Why);
    LastRefusal = Why;
    return false;
}

void FRosSensorSink::OnWorldChanged()
{
    bClockArmed = true;
}

void FRosSensorSink::DescribeSession(FJsonObject& Out) const
{
    Out.SetStringField(TEXT("profile"), UEnum::GetValueAsString(Profile).RightChop(FString(TEXT("ERosPublishProfile::")).Len()));
    Out.SetStringField(TEXT("clock_mode"), UEnum::GetValueAsString(ClockMode).RightChop(FString(TEXT("ERosClockMode::")).Len()));
    Out.SetBoolField(TEXT("clock_published"), ClockDecision.bPublish);
    Out.SetStringField(TEXT("clock_reason"), ClockDecision.Reason);
    // Whether TempoROS's own clock server publishes /clock from this process too, whatever the sink does.
    Out.SetBoolField(TEXT("tempo_clock_server"), bTempoClockServer);
}

void FRosSensorSink::AdvanceClock(int64 StampNs)
{
    if (!ClockDecision.bPublish || (!bClockArmed && StampNs <= LastClockNs))
    {
        return;
    }
    rosgraph_msgs::msg::Clock Clock;
    Clock.clock = ToRosTime(StampNs);
    if (Transport->PublishClock(Clock))
    {
        bClockArmed = false;
        LastClockNs = StampNs;
    }
}

bool FRosSensorSink::Consume(const FSensorOutputRecord& Record)
{
    if (!Record.Payload.IsValid())
    {
        return Refuse(Record, TEXT("no payload"));
    }
    if (Record.HasFrame())
    {
        // capture_end_ns: the frame's render instant on every record (a DVS / IMU window starts earlier).
        AdvanceClock(Record.CaptureEndNs);
    }
    if (Record.SensorName.IsEmpty())
    {
        // Session-level (FrameCosts, TrackedActors): not this plugin's topics (see the header).
        return Refuse(Record, TEXT("session-level record"));
    }

    if (Record.GetKind() == ESensorRecordKind::Rows)
    {
        // TODO(scope): rows of a table that grows — the IMU's samples, the DVS's per-frame
        // diagnostic (RS ADR-0040 step 5) — have no ROS message yet: an IMU sample is naturally a
        // sensor_msgs/Imu, but which message, in which frame and units, is the message-set
        // decision ADR-0040 decision 6 leaves to the consuming project's record. Until it is made
        // a Rows record is refused — with or without a frame (the record that closes a table has
        // none), before the sidecar path below can take it for one.
        // Test: RealisticSensorsROS.Sink.RowRecordsAreRefused.
        return Refuse(Record, TEXT("no ROS message is decided for this table's rows"));
    }

    if (Record.DataEncoding != ESensorDataEncoding::None)
    {
        // TODO(scope): a sensor's DATA file — a LiDAR point cloud or label file, a Middlebury flow
        // field, a DVS event file — has no ROS message yet: which message carries a point cloud or
        // an event batch is a choice about the message set, and RS ADR-0040 decision 6 leaves it
        // to the consuming project's record. Until it is made such a record is refused, whatever
        // its kind, and BEFORE its payload is read: a tagged Text record is not frame metadata (it
        // must not go out on a metadata topic), and a deferred payload — the DVS's event files —
        // would be encoded on this, the game thread, by the read.
        // NOTE: above the frameless branch below, like the Rows refusal. Every tagged record RS
        // emits today has a frame; one without would otherwise be a "sidecar", which the Full
        // profile publishes latched after reading its payload as text.
        // Test: RealisticSensorsROS.Sink.DataRecordsAreRefusedUnread.
        return Refuse(Record, TEXT("no ROS message is decided for this data encoding"));
    }

    const FString Base = TopicBase(Record);
    if (!Record.HasFrame())
    {
        return ConsumeSidecar(Record, Base);
    }
    switch (Record.GetKind())
    {
        case ESensorRecordKind::LdrImage:
        case ESensorRecordKind::HdrImage:
            return ConsumeImage(Record, Base);
        case ESensorRecordKind::Text:
            return ConsumeFrameText(Record, Base);
        case ESensorRecordKind::Binary:
            return Refuse(Record, TEXT("binary per-frame record"));
        case ESensorRecordKind::Rows:
            break;   // refused above
    }
    return false;
}

bool FRosSensorSink::ConsumeImage(const FSensorOutputRecord& Record, const FString& Base)
{
    const FString ChannelBase = Base / SanitizeToken(Record.Channel);
    if (Record.Encoding == ESensorPixelEncoding::None)
    {
        WarnOnce(ChannelBase + TEXT("#untagged"), FString::Printf(
            TEXT("%s carries no pixel-encoding tag; it is not published (an emitter must say what its pixels mean)"),
            *ChannelBase));
        return Refuse(Record, TEXT("no pixel-encoding tag"));
    }
    if (RosImageEncoding(Record.Encoding) == nullptr)
    {
        // A tag no ROS message is decided for (raw depth, raw optical flow: the TODO(scope) in
        // RosMessageMapping.h). Refused in every profile, quietly, like a binary record: the emitter
        // did nothing wrong, and RS counts and reports a sink's refusals per session.
        // Test: RealisticSensorsROS.Sink.UnmappedEncodingIsRefused.
        return Refuse(Record, TEXT("no ROS message is decided for this pixel encoding"));
    }
    if (!IsImageInProfile(Record.Encoding, Profile))
    {
        return Refuse(Record, TEXT("outside the profile's topic set"));   // never advertised
    }

    ClaimTopic(ChannelBase, SourceOf(Record, Record.Channel));
    const std::string Frame = FrameId(Record);
    sensor_msgs::msg::Image Image;
    FString Error;
    if (!ToImage(Record, Frame, Image, Error))
    {
        WarnOnce(ChannelBase + TEXT("#bad"), FString::Printf(TEXT("%s frame %lld not published: %s"),
            *ChannelBase, Record.FrameNumber, *Error));
        return Refuse(Record, TEXT("not a well-formed image"));
    }
    const bool bImage = Transport->PublishImage(ChannelBase / TEXT("image_raw"), Image)
        || Refuse(Record, TEXT("transport refused the image"));

    // camera_info beside the image, same stamp — from the record's own typed intrinsics (RS states
    // the camera on every camera image record), so it needs no sensor_config to have reached this
    // sink. Tests: RealisticSensorsROS.Sink.CameraInfoFromRecord, .OrthoNoCameraInfo.
    if (!Record.CameraIntrinsics.IsSet())
    {
        // The emitter described no camera (not one camera's view): nothing to publish or to warn about.
    }
    else if (!Record.CameraIntrinsics->IsPinhole())
    {
        // An orthographic camera: CameraInfo cannot describe it, and its scale is in the latched
        // sensor_config ("ortho"). No camera_info, by design — nothing to warn about.
    }
    else
    {
        // NOTE: no check of the intrinsics' raster against the image's: RS stamps both from one
        // capture-time snapshot (the record's Width x Height IS the camera's raster).
        Transport->PublishCameraInfo(ChannelBase / TEXT("camera_info"),
            ToCameraInfo(*Record.CameraIntrinsics, Record.CaptureEndNs, Frame));
    }
    return bImage;
}

bool FRosSensorSink::ConsumeFrameText(const FSensorOutputRecord& Record, const FString& Base)
{
    const FString Topic = Base / SanitizeToken(Record.Channel);
    ClaimTopic(Topic, SourceOf(Record, Record.Channel));
    FString Json;
    if (!ToFrameMetadataJson(Record.Payload->GetText(), Record.FrameNumber, Json))
    {
        WarnOnce(Topic + TEXT("#json"), FString::Printf(
            TEXT("%s frame %lld is not a JSON object; per-frame text is not published"), *Topic, Record.FrameNumber));
        return Refuse(Record, TEXT("per-frame text that is not a JSON object"));
    }
    return Transport->PublishString(Topic, Json, /*bLatched*/ false)
        || Refuse(Record, TEXT("transport refused the metadata"));
}

bool FRosSensorSink::ConsumeSidecar(const FSensorOutputRecord& Record, const FString& Base)
{
    if (Record.GetKind() != ESensorRecordKind::Text)
    {
        return Refuse(Record, TEXT("binary sidecar"));
    }
    // NOTE: sensor_config is published, never parsed: camera_info comes from the image records.
    if (Profile != ERosPublishProfile::Full)
    {
        return Refuse(Record, TEXT("sidecar outside the Minimal profile"));
    }
    const FString Topic = Base / SanitizeToken(Record.FileStem);
    ClaimTopic(Topic, SourceOf(Record, Record.FileStem));
    return Transport->PublishString(Topic, Record.Payload->GetText(), /*bLatched*/ true)
        || Refuse(Record, TEXT("transport refused the sidecar"));
}

}

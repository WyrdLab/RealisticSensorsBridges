// ==========================================================================
// RealisticSensorsROS - Record -> ROS message mapping
// ==========================================================================
//
// PURPOSE:
//   Pure functions from an RS FSensorOutputRecord to the ROS 2 messages the ros sink publishes.
//   No node, no context, no world: the automation tests run every mapping without ROS up
//   (creating and destroying TempoROS nodes hangs UE on this host).
//
// ENCODINGS (the record's ESensorPixelEncoding tag -> sensor_msgs/Image.encoding):
//
//   Tag               Payload         ROS encoding  Bytes per pixel, from the RS pixel
//   Bgra8Color        FColor BGRA     bgra8         B,G,R,255   (A forced opaque, as the file sink does)
//   Bgra8FalseColor   FColor BGRA     bgra8         B,G,R,255
//   Gray8             FColor R=G=B    mono8         R
//   SegClassId        FColor R=G=B    mono8         R           (the resolved class id)
//   Norm16RG          FColor R hi,G lo mono16       (R<<8)|G, little-endian (is_bigendian 0)
//   SegInstanceId     FColor R,G,B    rgb8          R,G,B = class id, instance hi, instance lo —
//                                                   the same bytes a reader of the raw_instance
//                                                   PNG decodes (RGB, R=class, GB=instance)
//   FloatCelsius      FLinearColor    32FC1         R (°C; NaN = no data)
//   FloatScalar       FLinearColor    32FC1         R (the channel's own unit, see sensor_config)
//   FloatRgba         FLinearColor    32FC4         R,G,B,A floats, in that order
//   FloatDepthCm      FLinearColor    (none)        not published: no message is decided (below)
//   FloatFlowPx       FLinearColor    (none)        not published: no message is decided (below)
//
//   TODO(scope): raw depth (one float, centimetres) and raw optical flow (two floats, pixels) have
//   no ROS message yet. Which message carries them — a 32FC1 depth image in RS's centimetres or in
//   REP 118's metres, a 32FC2 flow image or a message of its own — is a choice about the message
//   set, and RS ADR-0040 decision 6 leaves it to the consuming project's record. Until it is made
//   the sink refuses an image with either tag, as it refuses every record it cannot map (RS counts
//   a sink's refusals per session). Test: RealisticSensorsROS.Sink.UnmappedEncodingIsRefused.
//
// STAMPS (RS ADR-0034):
//   header.stamp = Record.CaptureEndNs — capture_end_ns, THE join key: this frame's render
//   instant, identical on every record of a frame across every channel and sensor.
//   (An instant has start == end; a DVS / IMU window starts at the previous render and ENDS at
//   this one, so its start would stamp it a frame early.) The metadata message passes the
//   sidecar's own capture_start_ns / capture_end_ns through verbatim (numbers kept as their text,
//   so exact past 2^53) — the SAME values the file tree carries — plus frame_number.
//
// ==========================================================================
#pragma once

#include "CoreMinimal.h"
#include "Core/SensorSink.h"
#include "RealisticSensorsROSNode.h"
#include "RealisticSensorsROSSettings.h"

#include "builtin_interfaces/msg/time.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

#include <string>

namespace RSROS
{
    /** sensor_msgs/Image encoding for a tag, or nullptr when the tag is not an image or is one no
     *  ROS message is decided for (ENCODINGS above). */
    const char* RosImageEncoding(ESensorPixelEncoding Encoding);

    /** The profile publishes images with this tag (the topic set). */
    bool IsImageInProfile(ESensorPixelEncoding Encoding, ERosPublishProfile Profile);

    builtin_interfaces::msg::Time ToRosTime(int64 StampNs);
    int64 FromRosTime(const builtin_interfaces::msg::Time& Time);

    /**
     * The Image for an image record: header (stamp = Record.CaptureEndNs, frame_id), dimensions,
     * encoding by tag, step, data. False with OutError when the record cannot be one — not an
     * image, no tag, a tag no message is decided for, a tag of the other payload kind, or a pixel
     * count that is not Width*Height.
     */
    bool ToImage(const FSensorOutputRecord& Record, const std::string& FrameId,
                 sensor_msgs::msg::Image& Out, FString& OutError);

    /** A plumb_bob, zero-distortion CameraInfo at StampNs for a PERSPECTIVE camera, from the typed
     *  intrinsics an image record carries (FSensorOutputRecord::CameraIntrinsics). The caller
     *  checks Camera.IsPinhole(): CameraInfo cannot describe an orthographic camera. */
    sensor_msgs::msg::CameraInfo ToCameraInfo(const FSensorCameraIntrinsics& Camera, int64 StampNs, const std::string& FrameId);

    /**
     * A frame-metadata record's JSON as published: the sidecar's object minus output_files (a
     * FILE-mode manifest with no ROS analogue), plus frame_number (an exact
     * integer). Every number passes through as the text the sidecar wrote — capture_start_ns /
     * capture_end_ns (ADR-0034) stay exact past 2^53, and capture_end_ns equals the header stamp
     * of every image of the frame. False when the text is not a JSON object.
     */
    bool ToFrameMetadataJson(const FString& RecordJson, int64 FrameNumber, FString& OutJson);

    // SanitizeToken is public: RealisticSensorsROSNode.h.
}

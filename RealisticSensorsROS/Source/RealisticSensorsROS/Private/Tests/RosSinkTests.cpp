// Tests for the 'ros' sink: record -> message mapping and the sink's topic / stamp / clock logic.
//
// PURPOSE
// No TempoROS node is created here: creating and destroying nodes hangs UE on this host,
// and the claims do not need one. The mapping is pure
// (RosMessageMapping.h); the sink runs against a recording IRosTransport. The live half — the
// same streams through a real node to a WSL subscriber — is a live rclpy subscriber check, kept with the consuming project's tools.
//
//   Mapping.EveryEncoding        each ESensorPixelEncoding -> encoding string, dims, step, data size,
//                                stamp (= the record's END, capture_end_ns), frame_id and the bytes
//                                of a known pixel
//   Mapping.Rejects              untagged, wrong-kind tag, pixel count != W*H -> no message
//   Mapping.FrameMetadataJson    output_files dropped; frame_number exact; the sidecar's
//                                capture_start_ns / capture_end_ns pass through exact past 2^53;
//                                no stamp_ns (RS ADR-0034)
//   Mapping.CameraInfo           a record's typed intrinsics -> K / P / R / D, width / height, stamp, frame_id
//   Mapping.SanitizeToken        RS names -> legal ROS name tokens
//   Sink.FrameSharesOneStamp     every message of a frame carries the record's CaptureEndNs
//                                (header.stamp; capture_end_ns in the metadata JSON) — the join key
//   Sink.ClockOncePerNewFrame    /clock once per newer frame, at the capture instant (the
//                                record's END: a window record never pulls it back); never
//                                backwards within a world;
//                                a new world re-arms it
//   Sink.HostToken               the record's HostName (RS_Name, else the full FName) names the host
//                                in topics and frame_id (ADR-0024 amendment 2026-09-25)
//   Sink.OrthoNoCameraInfo       an orthographic camera: images, no camera_info, no Warning
//   Sink.TopicCollision          two sources sanitizing onto one topic: one Warning
//   Sink.ProfileTopicSets        Minimal publishes exactly its set; Full a strict superset
//   Sink.UnmappedEncodingIsRefused  an image whose tag no ROS message is decided for (raw depth, raw
//                                optical flow) is refused in both profiles — nothing published, no
//                                topic, no crash — and the sink goes on publishing what it can map
//   Sink.DataRecordsAreRefusedUnread  a per-frame data record (a tagged Text or Binary record: LiDAR
//                                points, DVS events, a .flo) is refused in both profiles and its payload
//                                is never read — a deferred one is not produced, and tagged text that
//                                happens to be a JSON object is not published as frame metadata; the
//                                same for a tagged record with NO frame (never a latched sidecar)
//   Sink.RowRecordsAreRefused    a Rows record (IMU samples, the DVS diagnostic) is refused in both
//                                profiles — with rows, and the frameless one that closes a table — and
//                                nothing is published for it, not even as a sidecar
//   Sink.CameraInfoFromRecord    camera_info comes from the image record's own intrinsics: published with
//                                NO sensor_config record seen (either profile); none, quietly, for a
//                                record that carries no camera
//   Sink.MinimalRefusesSidecars  the Minimal profile refuses every sidecar, a camera's sensor_config
//                                included (the sink reads nothing out of it); Full publishes it latched
//   Sink.ExportNameAddress       the address RS claims for a sensor in this sink is its topic base, in
//                                the sink's own token spelling ("Cam-1" and "Cam_1" are one address)
//   Sink.ClockModes              Auto / Always / Never x TempoROS's clock server off / on: /clock published or not,
//                                and the per-session description says which and why, whether TempoROS's server
//                                is on, and (Never + on) that this process still publishes /clock (RS ADR-0037 §3)
//   Transport.ExplicitQos        stream and latched QoS, as the rclcpp QoS a publisher gets: a value
//                                pin. It goes red only built against a TempoROS whose FROSQOSProfile()
//                                defaults differ (cebb6a8) with the helpers reverted to them
//   Transport.RosIsInitialized   TempoROS's rclcpp context is up in this process. Every other test here
//                                runs on the recording fake, so this is the one that goes red when rclcpp
//                                failed at startup and the ros sink would publish nothing
//
// HOW TO RUN
//   UnrealEditor-Cmd.exe <Project.uproject> -unattended -nullrhi \
//     -ExecCmds="Automation RunTests RealisticSensorsROS; Quit"

#include "Misc/AutomationTest.h"
#include "RosMessageMapping.h"
#include "RosSensorSink.h"
#include "RealisticSensorsROSNode.h"
#include "TempoROS.h"
#include "TempoROSTypes.h"

#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

#include <cstring>
#include <limits>

// NOTE: editor builds only (WITH_EDITOR), so a packaged build of this Runtime module carries no tests
// (testbed review 1.6 F10). Not a separate Editor test module: these tests use the module's private
// internals (RosMessageMapping.h, FRosSensorSink), which the module does not export, so one would not link.
#if WITH_DEV_AUTOMATION_TESTS && WITH_EDITOR

namespace
{
    using namespace RSROS;

    constexpr EAutomationTestFlags TestFlags =
        EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter;

    /** One published message, as the transport saw it. */
    struct FPublished
    {
        FString Topic;
        FString Type;          // "image" | "camera_info" | "string" | "clock"
        int64 StampNs = 0;     // header / clock stamp; JSON capture_end_ns for metadata; 0 for a sidecar
        bool bLatched = false;
        FString Text;
        sensor_msgs::msg::Image Image;
        sensor_msgs::msg::CameraInfo Info;
    };

    struct FPublishLog
    {
        TArray<FPublished> Messages;

        TSet<FString> Topics() const
        {
            TSet<FString> Out;
            for (const FPublished& M : Messages) { Out.Add(M.Topic); }
            return Out;
        }
        int32 Count(const FString& Topic) const
        {
            int32 N = 0;
            for (const FPublished& M : Messages) { N += M.Topic == Topic ? 1 : 0; }
            return N;
        }
    };

    class FRecordingTransport : public IRosTransport
    {
    public:
        explicit FRecordingTransport(FPublishLog& InLog) : Log(InLog) {}

        virtual bool PublishImage(const FString& Topic, const sensor_msgs::msg::Image& Message) override
        {
            FPublished& M = Log.Messages.AddDefaulted_GetRef();
            M.Topic = Topic; M.Type = TEXT("image"); M.StampNs = FromRosTime(Message.header.stamp); M.Image = Message;
            return true;
        }
        virtual bool PublishCameraInfo(const FString& Topic, const sensor_msgs::msg::CameraInfo& Message) override
        {
            FPublished& M = Log.Messages.AddDefaulted_GetRef();
            M.Topic = Topic; M.Type = TEXT("camera_info"); M.StampNs = FromRosTime(Message.header.stamp); M.Info = Message;
            return true;
        }
        virtual bool PublishString(const FString& Topic, const FString& Text, bool bLatched) override
        {
            FPublished& M = Log.Messages.AddDefaulted_GetRef();
            M.Topic = Topic; M.Type = TEXT("string"); M.Text = Text; M.bLatched = bLatched;
            // Read as TEXT: a JSON reader would round the integer through a double.
            const TCHAR* Key = TEXT("\"capture_end_ns\":");
            const int32 At = Text.Find(Key);
            if (At != INDEX_NONE)
            {
                M.StampNs = FCString::Atoi64(*Text + At + FCString::Strlen(Key));
            }
            return true;
        }
        virtual bool PublishClock(const rosgraph_msgs::msg::Clock& Message) override
        {
            FPublished& M = Log.Messages.AddDefaulted_GetRef();
            M.Topic = TEXT("/clock"); M.Type = TEXT("clock"); M.StampNs = FromRosTime(Message.clock);
            return true;
        }

    private:
        FPublishLog& Log;
    };

    TSharedRef<FRosSensorSink> MakeSink(ERosPublishProfile Profile, FPublishLog& Log,
        ERosClockMode Clock = ERosClockMode::Auto, bool bTempoClockServerOn = false)
    {
        return MakeShared<FRosSensorSink>(Profile, MakeUnique<FRecordingTransport>(Log), Clock, bTempoClockServerOn);
    }

    // ---- records --------------------------------------------------------------------------

    constexpr const TCHAR* Host = TEXT("S12_Spectator");

    /** Pixel 0 of every test image; the rest are all-zero (alpha included). R, G and B always differ,
     *  so reading the wrong channel changes the published bytes. */
    FColor LdrPixel0(ESensorPixelEncoding E)
    {
        switch (E)
        {
            case ESensorPixelEncoding::Bgra8Color:      return FColor(10, 20, 30, 0);     // alpha 0: must publish as 255
            case ESensorPixelEncoding::Bgra8FalseColor: return FColor(40, 50, 60, 255);
            case ESensorPixelEncoding::Gray8:           return FColor(77, 11, 22, 255);   // the value is R
            case ESensorPixelEncoding::SegClassId:      return FColor(6, 60, 61, 255);    // the class is R
            case ESensorPixelEncoding::Norm16RG:        return FColor(0x12, 0x34, 0x56, 255); // 0x1234; B ignored
            case ESensorPixelEncoding::SegInstanceId:   return FColor(3, 1, 2, 255);      // class 3, instance 0x0102
            default:                                    return FColor(0, 0, 0, 255);
        }
    }

    bool IsHdr(ESensorPixelEncoding E)
    {
        return IsPixelEncodingOfKind(E, ESensorRecordKind::HdrImage);
    }

    /** A perspective camera's intrinsics, as RS puts them on its image records. */
    FSensorCameraIntrinsics PinholeCamera(int32 W, int32 H)
    {
        FSensorCameraIntrinsics C;
        C.Projection = ESensorCameraProjection::Perspective;
        C.ImageWidth = W;
        C.ImageHeight = H;
        C.Fx = 256.5;   // fx != fy on purpose: a swap shows
        C.Fy = 257.25;
        C.Cx = W / 2.0;
        C.Cy = H / 2.0;
        return C;
    }

    /** An orthographic camera's (S12's top-down thermal and seg): the projection, no pinhole. */
    FSensorCameraIntrinsics OrthoCamera(int32 W, int32 H)
    {
        FSensorCameraIntrinsics C;
        C.Projection = ESensorCameraProjection::Orthographic;
        C.ImageWidth = W;
        C.ImageHeight = H;
        return C;
    }

    /** An image record of a PERSPECTIVE camera (override CameraIntrinsics for anything else). */
    FSensorOutputRecord ImageRecord(const TCHAR* Sensor, const TCHAR* Channel, int64 Frame, int64 StampNs,
        ESensorPixelEncoding E, int32 W, int32 H)
    {
        FSensorOutputRecord R;
        R.HostName = Host;
        R.SensorName = Sensor;
        R.ExportBasePath = TEXT("unused");
        R.FrameNumber = Frame;
        R.CaptureStartNs = StampNs - 7;   // start != end on purpose: every stamp must be the END
        R.CaptureEndNs = StampNs;
        R.Channel = Channel;
        R.Width = W;
        R.Height = H;
        R.Encoding = E;
        R.CameraIntrinsics = PinholeCamera(W, H);
        if (IsHdr(E))
        {
            TArray<FLinearColor> Px;
            Px.Init(FLinearColor(0.f, 0.f, 0.f, 0.f), W * H);
            // Scalar: the value is R; G/B differ so a wrong-channel read shows.
            Px[0] = E == ESensorPixelEncoding::FloatRgba ? FLinearColor(1.f, 2.f, 3.f, 4.f) : FLinearColor(21.5f, 7.f, 9.f, 1.f);
            R.Extension = TEXT("exr");
            R.ImageFormat = EImageExportFormat::EXR;
            R.Payload = FSensorPayload::MakeHdr(MoveTemp(Px));
        }
        else
        {
            TArray<FColor> Px;
            Px.Init(FColor(0, 0, 0, 0), W * H);   // alpha 0: a bgra8 image must still publish opaque
            Px[0] = LdrPixel0(E);
            R.Extension = TEXT("png");
            R.Payload = FSensorPayload::MakeLdr(MoveTemp(Px));
        }
        return R;
    }

    FSensorOutputRecord TextRecord(const TCHAR* Sensor, int64 Frame, int64 StampNs, const FString& Json)
    {
        FSensorOutputRecord R;
        R.HostName = Host;
        R.SensorName = Sensor;
        R.FrameNumber = Frame;
        R.CaptureStartNs = StampNs - 7;   // as ImageRecord: the END is the stamp
        R.CaptureEndNs = StampNs;
        R.Channel = TEXT("metadata");
        R.Extension = TEXT("json");
        R.Payload = FSensorPayload::MakeText(FString(Json));
        return R;
    }

    /** A sidecar as RS writes it (ADR-0034): the record's own capture time, compact. */
    FString FrameJson(int64 Frame, int64 StartNs, int64 EndNs)
    {
        return FString::Printf(TEXT("{\"frame\": %lld, \"capture_start_ns\": %lld, \"capture_end_ns\": %lld, ")
            TEXT("\"sensor_name\": \"x\", \"output_files\": [\"raw/%06lld.exr\"]}"), Frame, StartNs, EndNs, Frame);
    }

    /** A perspective camera's sensor_config, as RS writes it. */
    FString ConfigJson(int32 W, int32 H)
    {
        return FString::Printf(TEXT("{\"sensor_name\": \"x\", \"resolution\": {\"width\": %d, \"height\": %d}, "
            "\"projection\": \"perspective\", \"ortho\": null, "
            "\"intrinsics\": {\"fx\": 256.5, \"fy\": 257.25, \"cx\": %g, \"cy\": %g, \"fov_degrees\": 90}}"),
            W, H, W / 2.0, H / 2.0);
    }

    /** An orthographic camera's (S12's top-down thermal and seg): no pinhole, an ortho block. */
    FString OrthoConfigJson(int32 W, int32 H)
    {
        return FString::Printf(TEXT("{\"sensor_name\": \"x\", \"resolution\": {\"width\": %d, \"height\": %d}, "
            "\"projection\": \"orthographic\", \"intrinsics\": null, "
            "\"ortho\": {\"ortho_width\": 450, \"ortho_height\": %g, \"cm_per_pixel\": %g, \"cx\": %g, \"cy\": %g}}"),
            W, H, 450.0 * H / W, 450.0 / W, W / 2.0, H / 2.0);
    }

    FSensorOutputRecord SidecarRecord(const TCHAR* Sensor, const TCHAR* Stem, const FString& Text)
    {
        FSensorOutputRecord R;
        R.HostName = Host;
        R.SensorName = Sensor;
        R.FileStem = Stem;
        R.Extension = TEXT("json");
        R.Payload = FSensorPayload::MakeText(FString(Text));
        return R;
    }

    constexpr int32 W = 5, H = 3;   // odd, non-square: a width/height swap or a padded step shows

    /** An image record of an ORTHOGRAPHIC camera. */
    FSensorOutputRecord OrthoImageRecord(const TCHAR* Sensor, const TCHAR* Channel, int64 Frame, int64 StampNs,
        ESensorPixelEncoding E, int32 InW, int32 InH)
    {
        FSensorOutputRecord R = ImageRecord(Sensor, Channel, Frame, StampNs, E, InW, InH);
        R.CameraIntrinsics = OrthoCamera(InW, InH);
        return R;
    }

    /** The S12-shaped frame: thermal (raw °C, colorized, a unitless debug field), RGB, segmentation
     *  (class, colorized, instance), each sensor's metadata. As on S12, the thermal and seg cameras
     *  are top-down ORTHOGRAPHIC and the RGB is perspective — each image record says so itself. */
    TArray<FSensorOutputRecord> S12Frame(int64 Frame, int64 StampNs)
    {
        return {
            OrthoImageRecord(TEXT("ThermalSensor"), TEXT("raw"),           Frame, StampNs, ESensorPixelEncoding::FloatCelsius, W, H),
            OrthoImageRecord(TEXT("ThermalSensor"), TEXT("raw_colorized"), Frame, StampNs, ESensorPixelEncoding::Bgra8FalseColor, W, H),
            OrthoImageRecord(TEXT("ThermalSensor"), TEXT("debug_emissivity"), Frame, StampNs, ESensorPixelEncoding::FloatScalar, W, H),
            TextRecord(TEXT("ThermalSensor"), Frame, StampNs, FrameJson(Frame, StampNs - 7, StampNs)),
            ImageRecord(TEXT("GoldenRGB"), TEXT("rgb"),               Frame, StampNs, ESensorPixelEncoding::Bgra8Color, W, H),
            TextRecord(TEXT("GoldenRGB"), Frame, StampNs, FrameJson(Frame, StampNs - 7, StampNs)),
            OrthoImageRecord(TEXT("S12_VerifySeg"), TEXT("raw"),           Frame, StampNs, ESensorPixelEncoding::SegClassId, W, H),
            OrthoImageRecord(TEXT("S12_VerifySeg"), TEXT("raw_colorized"), Frame, StampNs, ESensorPixelEncoding::Bgra8FalseColor, W, H),
            OrthoImageRecord(TEXT("S12_VerifySeg"), TEXT("raw_instance"),  Frame, StampNs, ESensorPixelEncoding::SegInstanceId, W, H),
            TextRecord(TEXT("S12_VerifySeg"), Frame, StampNs, FrameJson(Frame, StampNs - 7, StampNs)),
        };
    }

    /** Each sensor's sensor_config sidecar, as a session sends it first. Published latched in the
     *  Full profile; the sink reads nothing out of it. */
    void FeedConfigs(FRosSensorSink& Sink)
    {
        Sink.Consume(SidecarRecord(TEXT("ThermalSensor"), TEXT("sensor_config"), OrthoConfigJson(W, H)));
        Sink.Consume(SidecarRecord(TEXT("GoldenRGB"), TEXT("sensor_config"), ConfigJson(W, H)));
        Sink.Consume(SidecarRecord(TEXT("S12_VerifySeg"), TEXT("sensor_config"), OrthoConfigJson(W, H)));
    }

    const ESensorPixelEncoding AllImageEncodings[] = {
        ESensorPixelEncoding::Bgra8Color, ESensorPixelEncoding::Bgra8FalseColor, ESensorPixelEncoding::Gray8,
        ESensorPixelEncoding::Norm16RG, ESensorPixelEncoding::SegClassId, ESensorPixelEncoding::SegInstanceId,
        ESensorPixelEncoding::FloatCelsius, ESensorPixelEncoding::FloatScalar, ESensorPixelEncoding::FloatRgba,
    };
}

// NOTE: AllImageEncodings above is every tag a ROS message is DECIDED for. The two below are
// image tags too, and are deliberately not in it (RosMessageMapping.h ENCODINGS, TODO(scope)).
namespace
{
    const ESensorPixelEncoding UnmappedImageEncodings[] = {
        ESensorPixelEncoding::FloatDepthCm, ESensorPixelEncoding::FloatFlowPx,
    };
}

// ----------------------------------------------------------------------------
// Mapping
// ----------------------------------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSMappingEveryEncodingTest, "RealisticSensorsROS.Mapping.EveryEncoding", TestFlags)

bool FRSROSMappingEveryEncodingTest::RunTest(const FString& Parameters)
{
    struct FWant { const char* Encoding; uint32 Bpp; TArray<uint8> Pixel0; };
    auto FloatBytes = [](std::initializer_list<float> Values)
    {
        TArray<uint8> Bytes;
        for (float V : Values) { Bytes.Append(reinterpret_cast<const uint8*>(&V), sizeof(float)); }
        return Bytes;
    };
    const TMap<ESensorPixelEncoding, FWant> Want = {
        { ESensorPixelEncoding::Bgra8Color,      { "bgra8",  4,  { 30, 20, 10, 255 } } },
        { ESensorPixelEncoding::Bgra8FalseColor, { "bgra8",  4,  { 60, 50, 40, 255 } } },
        { ESensorPixelEncoding::Gray8,           { "mono8",  1,  { 77 } } },
        { ESensorPixelEncoding::SegClassId,      { "mono8",  1,  { 6 } } },
        { ESensorPixelEncoding::Norm16RG,        { "mono16", 2,  { 0x34, 0x12 } } },
        { ESensorPixelEncoding::SegInstanceId,   { "rgb8",   3,  { 3, 1, 2 } } },
        { ESensorPixelEncoding::FloatCelsius,    { "32FC1",  4,  FloatBytes({ 21.5f }) } },
        { ESensorPixelEncoding::FloatScalar,     { "32FC1",  4,  FloatBytes({ 21.5f }) } },
        { ESensorPixelEncoding::FloatRgba,       { "32FC4",  16, FloatBytes({ 1.f, 2.f, 3.f, 4.f }) } },
    };

    const int64 Stamp = 12345678901234LL;   // 12345 s + 678901234 ns
    for (ESensorPixelEncoding E : AllImageEncodings)
    {
        const FWant& Wn = Want[E];
        const FString Tag = FString::Printf(TEXT("tag %d (%s)"), static_cast<int32>(E), UTF8_TO_TCHAR(Wn.Encoding));
        sensor_msgs::msg::Image Image;
        FString Error;
        FSensorOutputRecord Rec = ImageRecord(TEXT("S"), TEXT("c"), 7, Stamp, E, W, H);
        Rec.CaptureStartNs = Stamp - 5;   // start != end: the stamp must be the END (capture_end_ns, the join key)
        if (!TestTrue(Tag + TEXT(": maps"), ToImage(Rec, "h/s", Image, Error)))
        {
            AddInfo(Error);
            continue;
        }
        TestEqual(Tag + TEXT(": encoding"), FString(UTF8_TO_TCHAR(Image.encoding.c_str())), FString(Wn.Encoding));
        TestEqual(Tag + TEXT(": width"), static_cast<int32>(Image.width), W);
        TestEqual(Tag + TEXT(": height"), static_cast<int32>(Image.height), H);
        TestEqual(Tag + TEXT(": step"), static_cast<int32>(Image.step), static_cast<int32>(W * Wn.Bpp));
        TestEqual(Tag + TEXT(": data size = step * height"), static_cast<int64>(Image.data.size()), static_cast<int64>(W * Wn.Bpp * H));
        TestEqual(Tag + TEXT(": little-endian"), static_cast<int32>(Image.is_bigendian), 0);
        TestEqual(Tag + TEXT(": stamp sec"), static_cast<int64>(Image.header.stamp.sec), 12345LL);
        TestEqual(Tag + TEXT(": stamp nanosec"), static_cast<int64>(Image.header.stamp.nanosec), 678901234LL);
        TestEqual(Tag + TEXT(": frame_id"), FString(UTF8_TO_TCHAR(Image.header.frame_id.c_str())), FString(TEXT("h/s")));
        TestTrue(Tag + TEXT(": pixel 0 bytes"), Image.data.size() >= static_cast<size_t>(Wn.Pixel0.Num())
            && std::memcmp(Image.data.data(), Wn.Pixel0.GetData(), Wn.Pixel0.Num()) == 0);
        // Pixel 1 is the zero pixel: for bgra8 its alpha must be opaque too.
        if (Wn.Bpp == 4 && Image.encoding == "bgra8")
        {
            TestEqual(Tag + TEXT(": pixel 1 alpha forced opaque"), static_cast<int32>(Image.data[7]), 255);
        }
    }

    // NaN (°C "no data") passes through untouched.
    FSensorOutputRecord Nan = ImageRecord(TEXT("S"), TEXT("raw"), 0, 1, ESensorPixelEncoding::FloatCelsius, W, H);
    {
        TArray<FLinearColor> Px;
        const float NaN = std::numeric_limits<float>::quiet_NaN();
        Px.Init(FLinearColor(NaN, NaN, NaN, 1.f), W * H);
        Nan.Payload = FSensorPayload::MakeHdr(MoveTemp(Px));
    }
    sensor_msgs::msg::Image NanImage;
    FString Error;
    TestTrue(TEXT("NaN field maps"), ToImage(Nan, "h/s", NanImage, Error));
    float First = 0.f;
    std::memcpy(&First, NanImage.data.data(), sizeof(float));
    TestTrue(TEXT("NaN stays NaN"), FMath::IsNaN(First));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSMappingRejectsTest, "RealisticSensorsROS.Mapping.Rejects", TestFlags)

bool FRSROSMappingRejectsTest::RunTest(const FString& Parameters)
{
    sensor_msgs::msg::Image Image;
    FString Error;

    FSensorOutputRecord Untagged = ImageRecord(TEXT("S"), TEXT("c"), 0, 1, ESensorPixelEncoding::Gray8, W, H);
    Untagged.Encoding = ESensorPixelEncoding::None;
    TestFalse(TEXT("an untagged image is not mapped"), ToImage(Untagged, "f", Image, Error));

    FSensorOutputRecord WrongKind = ImageRecord(TEXT("S"), TEXT("c"), 0, 1, ESensorPixelEncoding::FloatCelsius, W, H);
    WrongKind.Encoding = ESensorPixelEncoding::Gray8;   // an LDR tag on an HDR payload
    TestFalse(TEXT("a tag of the other payload kind is not mapped"), ToImage(WrongKind, "f", Image, Error));

    FSensorOutputRecord Short = ImageRecord(TEXT("S"), TEXT("c"), 0, 1, ESensorPixelEncoding::Gray8, W, H);
    Short.Height = H + 1;
    TestFalse(TEXT("a pixel count that is not W*H is not mapped"), ToImage(Short, "f", Image, Error));

    FSensorOutputRecord Text = TextRecord(TEXT("S"), 0, 1, TEXT("{}"));
    TestFalse(TEXT("text is not an image"), ToImage(Text, "f", Image, Error));

    TestTrue(TEXT("None has no ROS encoding"), RosImageEncoding(ESensorPixelEncoding::None) == nullptr);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSMappingMetadataTest, "RealisticSensorsROS.Mapping.FrameMetadataJson", TestFlags)

bool FRSROSMappingMetadataTest::RunTest(const FString& Parameters)
{
    const int64 BigStart = 9007199254740993LL;   // 2^53 + 1: a double would round it
    const int64 BigEnd = 9007199254740995LL;     // 2^53 + 3: a window, end != start
    FString Json;
    if (!TestTrue(TEXT("a metadata object maps"), ToFrameMetadataJson(FrameJson(42, BigStart, BigEnd), 42, Json)))
    {
        return false;
    }
    TSharedPtr<FJsonObject> Root;
    if (!TestTrue(TEXT("the result parses"), FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Root) && Root.IsValid()))
    {
        return false;
    }
    TestFalse(TEXT("output_files is dropped (file-mode only)"), Root->HasField(TEXT("output_files")));
    TestTrue(TEXT("the sidecar's own fields are kept"), Root->HasField(TEXT("frame")) && Root->HasField(TEXT("sensor_name")));
    TestTrue(TEXT("frame_number is the exact integer"), Json.Contains(TEXT("\"frame_number\":42")));
    TestTrue(TEXT("capture_start_ns passes through exact past 2^53"), Json.Contains(TEXT("\"capture_start_ns\":9007199254740993")));
    TestTrue(TEXT("capture_end_ns passes through exact past 2^53"), Json.Contains(TEXT("\"capture_end_ns\":9007199254740995")));
    TestFalse(TEXT("no stamp_ns: the sidecar's capture time is the one convention (ADR-0034)"), Root->HasField(TEXT("stamp_ns")));
    TestFalse(TEXT("non-JSON text is refused"), ToFrameMetadataJson(TEXT("not json"), 0, Json));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSMappingCameraInfoTest, "RealisticSensorsROS.Mapping.CameraInfo", TestFlags)

bool FRSROSMappingCameraInfoTest::RunTest(const FString& Parameters)
{
    const sensor_msgs::msg::CameraInfo Info = ToCameraInfo(PinholeCamera(640, 512), 3000000007LL, "h/s");
    TestEqual(TEXT("stamp"), FromRosTime(Info.header.stamp), 3000000007LL);
    TestEqual(TEXT("frame_id"), FString(UTF8_TO_TCHAR(Info.header.frame_id.c_str())), FString(TEXT("h/s")));
    TestEqual(TEXT("width"), static_cast<int32>(Info.width), 640);
    TestEqual(TEXT("height"), static_cast<int32>(Info.height), 512);
    TestEqual(TEXT("K fx"), Info.k[0], 256.5);
    TestEqual(TEXT("K fy"), Info.k[4], 257.25);
    TestEqual(TEXT("K cx"), Info.k[2], 320.0);
    TestEqual(TEXT("K cy"), Info.k[5], 256.0);
    TestEqual(TEXT("K[8]"), Info.k[8], 1.0);
    TestEqual(TEXT("K off-diagonal zeros"), Info.k[1] + Info.k[3] + Info.k[6] + Info.k[7], 0.0);
    TestEqual(TEXT("P fx"), Info.p[0], 256.5);
    TestEqual(TEXT("P fy"), Info.p[5], 257.25);
    TestEqual(TEXT("P cx"), Info.p[2], 320.0);
    TestEqual(TEXT("P cy"), Info.p[6], 256.0);
    TestEqual(TEXT("P[10]"), Info.p[10], 1.0);
    TestEqual(TEXT("P translation column is zero"), Info.p[3] + Info.p[7] + Info.p[11], 0.0);
    TestEqual(TEXT("R identity"), Info.r[0] + Info.r[4] + Info.r[8], 3.0);
    TestEqual(TEXT("distortion model"), FString(UTF8_TO_TCHAR(Info.distortion_model.c_str())), FString(TEXT("plumb_bob")));
    TestEqual(TEXT("plumb_bob, 5 zero coefficients"), static_cast<int32>(Info.d.size()), 5);
    TestEqual(TEXT("...all zero"), Info.d[0] + Info.d[1] + Info.d[2] + Info.d[3] + Info.d[4], 0.0);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSMappingSanitizeTest, "RealisticSensorsROS.Mapping.SanitizeToken", TestFlags)

bool FRSROSMappingSanitizeTest::RunTest(const FString& Parameters)
{
    TestEqual(TEXT("legal name unchanged"), SanitizeToken(TEXT("S12_Spectator")), FString(TEXT("S12_Spectator")));
    TestEqual(TEXT("illegal chars -> _"), SanitizeToken(TEXT("Cam-1 (left)")), FString(TEXT("Cam_1_left_")));
    TestEqual(TEXT("no repeated underscores"), SanitizeToken(TEXT("a__b")), FString(TEXT("a_b")));
    TestEqual(TEXT("leading digit -> letter prefix"), SanitizeToken(TEXT("2cam")), FString(TEXT("x2cam")));
    TestEqual(TEXT("leading '_' (a hidden topic) -> letter prefix"), SanitizeToken(TEXT("_cam")), FString(TEXT("x_cam")));
    TestEqual(TEXT("leading illegal char -> letter prefix"), SanitizeToken(TEXT("(left)")), FString(TEXT("x_left_")));
    TestEqual(TEXT("empty"), SanitizeToken(TEXT("")), FString(TEXT("unnamed")));
    return true;
}

// ----------------------------------------------------------------------------
// Sink
// ----------------------------------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkOneStampTest, "RealisticSensorsROS.Sink.FrameSharesOneStamp", TestFlags)

bool FRSROSSinkOneStampTest::RunTest(const FString& Parameters)
{
    FPublishLog Log;
    TSharedRef<FRosSensorSink> Sink = MakeSink(ERosPublishProfile::Full, Log);
    FeedConfigs(*Sink);
    const int32 Sidecars = Log.Messages.Num();

    const int64 Stamp = 5125000000LL;
    for (const FSensorOutputRecord& R : S12Frame(5, Stamp))
    {
        TestTrue(FString::Printf(TEXT("%s/%s accepted"), *R.SensorName, *R.Channel), Sink->Consume(R));
    }

    int32 Images = 0, Infos = 0, Metas = 0, Clocks = 0;
    for (int32 i = Sidecars; i < Log.Messages.Num(); ++i)
    {
        const FPublished& M = Log.Messages[i];
        TestEqual(FString::Printf(TEXT("%s carries THE frame stamp"), *M.Topic), M.StampNs, Stamp);
        Images += M.Type == TEXT("image");
        Infos += M.Type == TEXT("camera_info");
        Clocks += M.Type == TEXT("clock");
        if (M.Type == TEXT("string"))
        {
            ++Metas;
            TestFalse(FString::Printf(TEXT("%s is not latched"), *M.Topic), M.bLatched);
            TestTrue(FString::Printf(TEXT("%s carries frame_number 5"), *M.Topic), M.Text.Contains(TEXT("\"frame_number\":5")));
        }
    }
    TestEqual(TEXT("seven images"), Images, 7);
    TestEqual(TEXT("a camera_info beside the perspective RGB image only (thermal and seg are ortho)"), Infos, 1);
    TestEqual(TEXT("three metadata messages"), Metas, 3);
    TestEqual(TEXT("one /clock for the frame"), Clocks, 1);

    // The sidecars that came first: latched, verbatim.
    for (int32 i = 0; i < Sidecars; ++i)
    {
        TestTrue(FString::Printf(TEXT("%s latched"), *Log.Messages[i].Topic), Log.Messages[i].bLatched);
        TestTrue(FString::Printf(TEXT("%s is a sensor_config"), *Log.Messages[i].Topic),
            Log.Messages[i].Topic.EndsWith(TEXT("/sensor_config")));
    }

    TestTrue(TEXT("thermal raw topic"), Log.Topics().Contains(TEXT("/rs/S12_Spectator/ThermalSensor/raw/image_raw")));
    TestFalse(TEXT("no thermal camera_info: an orthographic camera has none"),
        Log.Topics().Contains(TEXT("/rs/S12_Spectator/ThermalSensor/raw/camera_info")));
    TestTrue(TEXT("the perspective RGB's camera_info topic"), Log.Topics().Contains(TEXT("/rs/S12_Spectator/GoldenRGB/rgb/camera_info")));
    TestTrue(TEXT("thermal metadata topic"), Log.Topics().Contains(TEXT("/rs/S12_Spectator/ThermalSensor/metadata")));

    // Session-level records are not this sink's to publish.
    FSensorOutputRecord Costs = TextRecord(TEXT(""), 5, Stamp, TEXT("{}"));
    Costs.HostName.Reset();
    Costs.Channel = TEXT("FrameCosts");
    TestFalse(TEXT("a session-level record is refused"), Sink->Consume(Costs));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkClockTest, "RealisticSensorsROS.Sink.ClockOncePerNewFrame", TestFlags)

bool FRSROSSinkClockTest::RunTest(const FString& Parameters)
{
    FPublishLog Log;
    TSharedRef<FRosSensorSink> Sink = MakeSink(ERosPublishProfile::Full, Log);
    FeedConfigs(*Sink);

    auto Clocks = [&Log]()
    {
        TArray<int64> Out;
        for (const FPublished& M : Log.Messages) { if (M.Type == TEXT("clock")) { Out.Add(M.StampNs); } }
        return Out;
    };

    for (const FSensorOutputRecord& R : S12Frame(1, 100)) { Sink->Consume(R); }
    for (const FSensorOutputRecord& R : S12Frame(2, 200)) { Sink->Consume(R); }
    // A late record of frame 1 (another sensor's slower readback): /clock does not go back.
    Sink->Consume(ImageRecord(TEXT("GoldenRGB"), TEXT("rgb"), 1, 100, ESensorPixelEncoding::Bgra8Color, W, H));
    TestEqual(TEXT("one /clock per newer frame, in order"), Clocks(), TArray<int64>({ 100, 200 }));

    // A session start is NOT a world change: time goes on, /clock does not go back.
    Sink->OnSessionStarted(FSensorSinkSession{ TEXT("root"), TEXT("id") });
    Sink->Consume(ImageRecord(TEXT("GoldenRGB"), TEXT("rgb"), 0, 150, ESensorPixelEncoding::Bgra8Color, W, H));
    TestEqual(TEXT("a session start does not re-arm /clock"), Clocks(), TArray<int64>({ 100, 200 }));

    // A new world (a re-opened map restarts world time) re-arms it: the next frame's stamp goes out
    // even though it is older.
    Sink->OnWorldChanged();
    for (const FSensorOutputRecord& R : S12Frame(0, 50)) { Sink->Consume(R); }
    for (const FSensorOutputRecord& R : S12Frame(1, 60)) { Sink->Consume(R); }
    TestEqual(TEXT("after a world change /clock follows the new world's time"), Clocks(), TArray<int64>({ 100, 200, 50, 60 }));

    // Sidecars carry no stamp and never move the clock.
    Sink->Consume(SidecarRecord(TEXT("GoldenRGB"), TEXT("sensor_config"), ConfigJson(W, H)));
    TestEqual(TEXT("a sidecar does not publish /clock"), Clocks().Num(), 4);

    // A window record (a DVS / IMU frame: start = its previous sample, end = the capture instant)
    // moves /clock to its END — the capture instant — never back to its start.
    FSensorOutputRecord Window = TextRecord(TEXT("DVS"), 2, 60, FrameJson(2, 60, 70));
    Window.CaptureEndNs = 70;
    Sink->Consume(Window);
    TestEqual(TEXT("/clock takes a window record's end"), Clocks(), TArray<int64>({ 100, 200, 50, 60, 70 }));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkProfileTest, "RealisticSensorsROS.Sink.ProfileTopicSets", TestFlags)

bool FRSROSSinkProfileTest::RunTest(const FString& Parameters)
{
    auto Run = [](ERosPublishProfile Profile)
    {
        FPublishLog Log;
        TSharedRef<FRosSensorSink> Sink = MakeSink(Profile, Log);
        FeedConfigs(*Sink);
        Sink->Consume(SidecarRecord(TEXT("S12_VerifySeg"), TEXT("instance_map"), TEXT("{\"instances\": []}")));
        for (const FSensorOutputRecord& R : S12Frame(3, 300)) { Sink->Consume(R); }
        return Log.Topics();
    };

    const FString B = TEXT("/rs/S12_Spectator/");
    const TSet<FString> MinimalWant = {
        B + TEXT("ThermalSensor/raw/image_raw"), B + TEXT("ThermalSensor/metadata"),
        B + TEXT("GoldenRGB/rgb/image_raw"),     B + TEXT("GoldenRGB/rgb/camera_info"),     B + TEXT("GoldenRGB/metadata"),
        B + TEXT("S12_VerifySeg/metadata"),
        TEXT("/clock"),
    };
    const TSet<FString> Minimal = Run(ERosPublishProfile::Minimal);
    TestTrue(FString::Printf(TEXT("Minimal publishes exactly its set (got: %s)"), *FString::Join(Minimal.Array(), TEXT(", "))),
        Minimal.Num() == MinimalWant.Num() && Minimal.Difference(MinimalWant).Num() == 0);

    const TSet<FString> Full = Run(ERosPublishProfile::Full);
    TestTrue(TEXT("Full is a strict superset of Minimal"), Minimal.Difference(Full).Num() == 0 && Full.Num() > Minimal.Num());
    for (const TCHAR* Extra : { TEXT("ThermalSensor/raw_colorized/image_raw"), TEXT("ThermalSensor/debug_emissivity/image_raw"),
                                TEXT("S12_VerifySeg/raw/image_raw"),
                                TEXT("S12_VerifySeg/raw_instance/image_raw"),
                                TEXT("ThermalSensor/sensor_config"), TEXT("S12_VerifySeg/instance_map") })
    {
        TestTrue(FString::Printf(TEXT("Full has %s"), Extra), Full.Contains(B + Extra));
    }
    for (const FString& Topic : Full)
    {
        TestFalse(FString::Printf(TEXT("no camera_info for an orthographic camera (%s)"), *Topic),
            Topic.EndsWith(TEXT("/camera_info")) && !Topic.StartsWith(B + TEXT("GoldenRGB/")));
    }
    return true;
}

// ----------------------------------------------------------------------------
// An image whose tag has no ROS message decided is refused, not published as something else
// ----------------------------------------------------------------------------
//
// RS's depth and optical-flow sensors emit their raw images with tags of their own (centimetres;
// two floats of pixels). Which ROS message carries them is not decided, so the sink must not
// publish them under a neighbouring encoding (a depth in centimetres as 32FC1 reads as metres to
// every ROS depth consumer), must not advertise a topic for them, and must keep working.

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkUnmappedEncodingTest, "RealisticSensorsROS.Sink.UnmappedEncodingIsRefused", TestFlags)

bool FRSROSSinkUnmappedEncodingTest::RunTest(const FString& Parameters)
{
    for (const ESensorPixelEncoding E : UnmappedImageEncodings)
    {
        const FString Tag = FString::Printf(TEXT("tag %d"), static_cast<int32>(E));
        TestTrue(Tag + TEXT(": it IS an image tag (of the float payload)"), IsHdr(E));
        TestTrue(Tag + TEXT(": no ROS encoding"), RosImageEncoding(E) == nullptr);
        TestFalse(Tag + TEXT(": not in the Minimal topic set"), IsImageInProfile(E, ERosPublishProfile::Minimal));
        TestFalse(Tag + TEXT(": not in the Full topic set"), IsImageInProfile(E, ERosPublishProfile::Full));

        sensor_msgs::msg::Image Image;
        FString Error;
        TestFalse(Tag + TEXT(": a well-formed record is not mapped"),
            ToImage(ImageRecord(TEXT("S"), TEXT("raw"), 0, 1, E, W, H), "h/s", Image, Error));
        TestTrue(Tag + TEXT(": the reason names the tag, not a missing one (got: ") + Error + TEXT(")"),
            Error.Contains(TEXT("no ROS message is decided")) && Error.Contains(FString::FromInt(static_cast<int32>(E))));
    }

    for (const ERosPublishProfile Profile : { ERosPublishProfile::Minimal, ERosPublishProfile::Full })
    {
        const TCHAR* Label = Profile == ERosPublishProfile::Full ? TEXT("Full") : TEXT("Minimal");
        FPublishLog Log;
        const TSharedRef<FRosSensorSink> Sink = MakeSink(Profile, Log, ERosClockMode::Never);

        // A depth and a flow sensor's frame as RS emits it: the raw image (refused), then an image
        // of the same sensor the sink maps.
        const int64 Stamp = 5000000000LL;
        TestFalse(FString::Printf(TEXT("[%s] raw depth is refused"), Label),
            Sink->Consume(ImageRecord(TEXT("Depth"), TEXT("raw"), 3, Stamp, ESensorPixelEncoding::FloatDepthCm, W, H)));
        TestFalse(FString::Printf(TEXT("[%s] raw optical flow is refused"), Label),
            Sink->Consume(ImageRecord(TEXT("Flow"), TEXT("raw"), 3, Stamp, ESensorPixelEncoding::FloatFlowPx, W, H)));
        TestEqual(FString::Printf(TEXT("[%s] nothing was published for them: no image, no camera_info"), Label),
            Log.Messages.Num(), 0);
        // For THIS reason, in either profile: not because the profile happens to leave the tag out.
        TestEqual(FString::Printf(TEXT("[%s] ...refused because no message is decided for the tag"), Label),
            FString(Sink->GetLastRefusal()), FString(TEXT("no ROS message is decided for this pixel encoding")));

        // Scene colour is in both profiles: the depth sensor's RGB goes out as any camera's does.
        TestTrue(FString::Printf(TEXT("[%s] the depth sensor's rgb image is published"), Label),
            Sink->Consume(ImageRecord(TEXT("Depth"), TEXT("rgb"), 3, Stamp, ESensorPixelEncoding::Bgra8Color, W, H)));
        const FString Rgb = FString::Printf(TEXT("/rs/%s/Depth/rgb"), Host);
        TestEqual(FString::Printf(TEXT("[%s] ...one image"), Label), Log.Count(Rgb / TEXT("image_raw")), 1);
        TestEqual(FString::Printf(TEXT("[%s] ...with its camera_info"), Label), Log.Count(Rgb / TEXT("camera_info")), 1);
        // A 16-bit depth and a false-colour flow image are mapped tags: Full publishes them.
        const bool bFull = Profile == ERosPublishProfile::Full;
        TestEqual(FString::Printf(TEXT("[%s] the 16-bit depth image follows the profile"), Label),
            Sink->Consume(ImageRecord(TEXT("Depth"), TEXT("raw_norm16"), 3, Stamp, ESensorPixelEncoding::Norm16RG, W, H)), bFull);
        TestEqual(FString::Printf(TEXT("[%s] the colorized flow image follows the profile"), Label),
            Sink->Consume(ImageRecord(TEXT("Flow"), TEXT("raw_colorized"), 3, Stamp, ESensorPixelEncoding::Bgra8FalseColor, W, H)), bFull);

        for (const FString& Topic : Log.Topics())
        {
            TestFalse(FString::Printf(TEXT("[%s] no topic of a refused channel exists (%s)"), Label, *Topic),
                Topic.StartsWith(FString::Printf(TEXT("/rs/%s/Depth/raw/"), Host))
                || Topic.StartsWith(FString::Printf(TEXT("/rs/%s/Flow/raw/"), Host)));
        }
    }
    return true;
}

// ----------------------------------------------------------------------------
// A per-frame data record is refused, and its payload is never read
// ----------------------------------------------------------------------------
//
// RS emits a sensor's data files as records tagged with what their bytes are (ESensorDataEncoding).
// No ROS message is decided for any of them. Two things the sink must not do with one: publish a
// tagged TEXT record on the sensor's metadata topic (per-frame text is otherwise frame metadata),
// and READ its payload — the DVS's event files are deferred payloads, encoded by their first
// reader, and that must not be this sink on the game thread. The text below is a JSON object on
// purpose: without the refusal it would be published.

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkDataRecordsTest, "RealisticSensorsROS.Sink.DataRecordsAreRefusedUnread", TestFlags)

bool FRSROSSinkDataRecordsTest::RunTest(const FString& Parameters)
{
    auto DataRecord = [](const TCHAR* Sensor, const TCHAR* Channel, const TCHAR* Extension, ESensorDataEncoding E,
                         FSensorPayloadRef Payload)
    {
        FSensorOutputRecord R;
        R.HostName = Host;
        R.SensorName = Sensor;
        R.ExportBasePath = TEXT("unused");
        R.FrameNumber = 4;
        R.CaptureStartNs = 6999999993LL;
        R.CaptureEndNs = 7000000000LL;
        R.Channel = Channel;
        R.Extension = Extension;
        R.DataEncoding = E;
        R.Payload = Payload;
        return R;
    };

    for (const ERosPublishProfile Profile : { ERosPublishProfile::Minimal, ERosPublishProfile::Full })
    {
        const TCHAR* Label = Profile == ERosPublishProfile::Full ? TEXT("Full") : TEXT("Minimal");
        FPublishLog Log;
        const TSharedRef<FRosSensorSink> Sink = MakeSink(Profile, Log, ERosClockMode::Never);

        // A deferred text payload that counts its reads, as RS emits a DVS event CSV.
        const TSharedRef<int32, ESPMode::ThreadSafe> Produced = MakeShared<int32, ESPMode::ThreadSafe>(0);
        const FSensorPayloadRef Deferred = FSensorPayload::MakeDeferredText([Produced]()
        {
            ++*Produced;
            return FString(TEXT("{\"frame\": 4, \"capture_start_ns\": 6999999993, \"capture_end_ns\": 7000000000}"));
        });
        TestFalse(FString::Printf(TEXT("[%s] a tagged per-frame text record (DVS events) is refused"), Label),
            Sink->Consume(DataRecord(TEXT("DVS"), TEXT("raw"), TEXT("csv"), ESensorDataEncoding::DvsEventsCsv, Deferred)));
        TestEqual(FString::Printf(TEXT("[%s] ...and its deferred payload was not produced by this sink"), Label), *Produced, 0);

        TArray<uint8> Points;
        Points.SetNumZeroed(32);
        TestFalse(FString::Printf(TEXT("[%s] a tagged binary record (LiDAR points) is refused"), Label),
            Sink->Consume(DataRecord(TEXT("LiDAR"), TEXT("points_bin"), TEXT("bin"), ESensorDataEncoding::LidarPointsKittiBin,
                FSensorPayload::MakeBinary(MoveTemp(Points)))));
        TestFalse(FString::Printf(TEXT("[%s] an EMPTY tagged binary record (a frame with no point) is refused"), Label),
            Sink->Consume(DataRecord(TEXT("LiDAR"), TEXT("raw_labeled"), TEXT("label"), ESensorDataEncoding::LidarLabelsSemanticKitti,
                FSensorPayload::MakeBinary(TArray<uint8>()))));
        TestFalse(FString::Printf(TEXT("[%s] a .flo is refused"), Label),
            Sink->Consume(DataRecord(TEXT("Flow"), TEXT("flo"), TEXT("flo"), ESensorDataEncoding::FlowMiddleburyFlo,
                FSensorPayload::MakeBinary(TArray<uint8>({ 'P', 'I', 'E', 'H' })))));
        // ...for its tag, not merely for being binary (an untagged binary record is refused too).
        TestEqual(FString::Printf(TEXT("[%s] ...refused because no message is decided for its data encoding"), Label),
            FString(Sink->GetLastRefusal()), FString(TEXT("no ROS message is decided for this data encoding")));
        TestEqual(FString::Printf(TEXT("[%s] nothing was published for any of them"), Label), Log.Messages.Num(), 0);

        // The same with NO frame. A frameless record is otherwise a sidecar — published latched in
        // the Full profile, after its payload is read as text. A tagged one is refused first, for
        // its tag, and a deferred one is never produced.
        auto Frameless = [&DataRecord](const TCHAR* Stem, ESensorDataEncoding E, FSensorPayloadRef Payload)
        {
            FSensorOutputRecord R = DataRecord(TEXT("DVS"), TEXT(""), TEXT("csv"), E, Payload);
            R.FrameNumber = INDEX_NONE;
            R.CaptureStartNs = 0;
            R.CaptureEndNs = 0;
            R.FileStem = Stem;
            return R;
        };
        const FSensorOutputRecord FramelessText = Frameless(TEXT("events"), ESensorDataEncoding::DvsEventsCsv,
            FSensorPayload::MakeText(TEXT("{\"x\": 1}")));
        TestFalse(TEXT("precondition: the record has no frame"), FramelessText.HasFrame());
        TestFalse(FString::Printf(TEXT("[%s] a FRAMELESS tagged text record is refused, not published as a sidecar"), Label),
            Sink->Consume(FramelessText));
        TestEqual(FString::Printf(TEXT("[%s] ...for its data encoding (not as a sidecar outside the profile)"), Label),
            FString(Sink->GetLastRefusal()), FString(TEXT("no ROS message is decided for this data encoding")));
        const TSharedRef<int32, ESPMode::ThreadSafe> ProducedFrameless = MakeShared<int32, ESPMode::ThreadSafe>(0);
        TestFalse(FString::Printf(TEXT("[%s] a FRAMELESS deferred data record is refused"), Label),
            Sink->Consume(Frameless(TEXT("events"), ESensorDataEncoding::DvsEventsCsv, FSensorPayload::MakeDeferredText([ProducedFrameless]()
            {
                ++*ProducedFrameless;
                return FString(TEXT("{\"x\": 1}"));
            }))));
        TestEqual(FString::Printf(TEXT("[%s] ...and its producer never ran"), Label), *ProducedFrameless, 0);
        TestEqual(FString::Printf(TEXT("[%s] still nothing published"), Label), Log.Messages.Num(), 0);

        // The same sensor's frame metadata (untagged per-frame text) still goes out.
        TestTrue(FString::Printf(TEXT("[%s] the sensor's untagged frame metadata is published"), Label),
            Sink->Consume(TextRecord(TEXT("DVS"), 4, 7000000000LL, FrameJson(4, 6999999993LL, 7000000000LL))));
        TestEqual(FString::Printf(TEXT("[%s] ...one message, on the metadata topic"), Label),
            Log.Count(FString::Printf(TEXT("/rs/%s/DVS/metadata"), Host)), 1);
        TestEqual(FString::Printf(TEXT("[%s] ...and nothing else"), Label), Log.Messages.Num(), 1);
    }
    return true;
}

// ----------------------------------------------------------------------------
// A Rows record is refused: no topic, no message, in either profile
// ----------------------------------------------------------------------------
//
// RS emits an IMU's samples and the DVS's diagnostic as rows of typed values (kind Rows). No ROS
// message is decided for them. The record that CLOSES a table carries no frame — a frameless
// record is otherwise a sidecar, which the Full profile publishes latched: without the refusal it
// would reach that path, whose first act is to read the payload as text.

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkRowRecordsTest, "RealisticSensorsROS.Sink.RowRecordsAreRefused", TestFlags)

bool FRSROSSinkRowRecordsTest::RunTest(const FString& Parameters)
{
    auto RowsRecord = [](int32 NumRows, bool bCloses)
    {
        FSensorRows Rows;
        Rows.Columns = { FSensorRowColumn::Integer(TEXT("capture_end_ns")), FSensorRowColumn::Float(TEXT("accel_z"), 6) };
        for (int32 i = 0; i < NumRows; ++i) { Rows.AddRow({ 7000000000LL + i, 9.80665 }); }
        FSensorOutputRecord R;
        R.HostName = Host;
        R.SensorName = TEXT("IMU");
        R.ExportBasePath = TEXT("unused");
        R.FileStem = TEXT("imu_data");
        R.Extension = TEXT("csv");
        R.Table = ESensorRowTable::ImuSamples;
        R.bClosesTable = bCloses;
        if (NumRows > 0)
        {
            R.FrameNumber = 4;
            R.CaptureStartNs = 6999999993LL;
            R.CaptureEndNs = 7000000000LL;
        }
        R.Payload = FSensorPayload::MakeRows(MoveTemp(Rows));
        return R;
    };

    for (const ERosPublishProfile Profile : { ERosPublishProfile::Minimal, ERosPublishProfile::Full })
    {
        const TCHAR* Label = Profile == ERosPublishProfile::Full ? TEXT("Full") : TEXT("Minimal");
        FPublishLog Log;
        const TSharedRef<FRosSensorSink> Sink = MakeSink(Profile, Log, ERosClockMode::Never);

        TestFalse(FString::Printf(TEXT("[%s] a row of IMU samples is refused"), Label), Sink->Consume(RowsRecord(1, false)));
        TestFalse(FString::Printf(TEXT("[%s] a record of several rows is refused"), Label), Sink->Consume(RowsRecord(3, false)));
        TestEqual(FString::Printf(TEXT("[%s] ...refused as rows of a table with no message decided"), Label),
            FString(Sink->GetLastRefusal()), FString(TEXT("no ROS message is decided for this table's rows")));
        TestFalse(FString::Printf(TEXT("[%s] the frameless record that closes the table is refused (it is not a sidecar)"), Label),
            Sink->Consume(RowsRecord(0, true)));
        TestEqual(FString::Printf(TEXT("[%s] ...for the same reason, not as a sidecar that is not text"), Label),
            FString(Sink->GetLastRefusal()), FString(TEXT("no ROS message is decided for this table's rows")));
        TestEqual(FString::Printf(TEXT("[%s] nothing was published for any of them"), Label), Log.Messages.Num(), 0);

        // The same sensor's frame metadata and (Full) sensor_config still go out.
        TestTrue(FString::Printf(TEXT("[%s] the IMU's frame metadata is published"), Label),
            Sink->Consume(TextRecord(TEXT("IMU"), 4, 7000000000LL, FrameJson(4, 6999999993LL, 7000000000LL))));
        TestEqual(FString::Printf(TEXT("[%s] its sensor_config follows the profile"), Label),
            Sink->Consume(SidecarRecord(TEXT("IMU"), TEXT("sensor_config"), TEXT("{\"sensor_name\": \"IMU\"}"))),
            Profile == ERosPublishProfile::Full);
        for (const FString& Topic : Log.Topics())
        {
            TestFalse(FString::Printf(TEXT("[%s] no imu_data topic exists (%s)"), Label, *Topic), Topic.Contains(TEXT("imu_data")));
        }
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkCameraInfoFromRecordTest, "RealisticSensorsROS.Sink.CameraInfoFromRecord", TestFlags)

bool FRSROSSinkCameraInfoFromRecordTest::RunTest(const FString& Parameters)
{
    // Every "(reported once)" line of the sink — its Warnings (FRosSensorSink::WarnOnce) — while it
    // runs: the two quiet cases must stay quiet.
    // NOTE: by TEXT, not by verbosity: the automation framework hands a message a test declared
    // as expected on to the log demoted to Verbose (FAutomationTestMessageFilter), so a capture
    // that keeps Warning lines keeps none of the expected ones. The untagged record at the end
    // is what shows this capture sees a Warning when there is one. CanBeUsedOnMultipleThreads:
    // GLog serializes to such a device inside the logging call.
    struct FWarnings : public FOutputDevice
    {
        FCriticalSection Lock;
        TArray<FString> Lines;
        virtual bool CanBeUsedOnMultipleThreads() const override { return true; }
        virtual void Serialize(const TCHAR* V, ELogVerbosity::Type Verbosity, const FName& Category) override
        {
            if (Category == TEXT("LogRealisticSensorsROS") && FCString::Strstr(V, TEXT("(reported once)")))
            {
                FScopeLock Guard(&Lock);
                Lines.Add(V);
            }
        }
    } Warnings;

    const FString Info = TEXT("/rs/S12_Spectator/GoldenRGB/rgb/camera_info");
    for (const ERosPublishProfile Profile : { ERosPublishProfile::Full, ERosPublishProfile::Minimal })
    {
        // NO sensor_config record reaches this sink — a profile that does not publish it, a sink
        // listed after the sensor initialised, bExportConfigMetadata off: the image record carries
        // its camera itself, so camera_info is beside every image, from the first.
        FPublishLog Log;
        TSharedRef<FRosSensorSink> Sink = MakeSink(Profile, Log);
        GLog->AddOutputDevice(&Warnings);
        for (int64 F = 0; F < 3; ++F)
        {
            TestTrue(TEXT("the image goes out"),
                Sink->Consume(ImageRecord(TEXT("GoldenRGB"), TEXT("rgb"), F, 10 + F, ESensorPixelEncoding::Bgra8Color, W, H)));
        }
        GLog->RemoveOutputDevice(&Warnings);
        TestEqual(TEXT("a camera_info beside every image, with no sensor_config seen"), Log.Count(Info), 3);
        TestEqual(FString::Printf(TEXT("no Warning (got: %s)"), *FString::Join(Warnings.Lines, TEXT(" | "))), Warnings.Lines.Num(), 0);

        const FPublished* First = Log.Messages.FindByPredicate([](const FPublished& M) { return M.Type == TEXT("camera_info"); });
        if (TestNotNull(TEXT("the camera_info message"), First))
        {
            // The record's numbers, the image's stamp and frame_id.
            TestEqual(TEXT("stamp = the record's capture end"), First->StampNs, 10LL);
            TestEqual(TEXT("frame_id"), FString(UTF8_TO_TCHAR(First->Info.header.frame_id.c_str())), FString(TEXT("S12_Spectator/GoldenRGB")));
            TestEqual(TEXT("width"), static_cast<int32>(First->Info.width), W);
            TestEqual(TEXT("height"), static_cast<int32>(First->Info.height), H);
            TestEqual(TEXT("K fx"), First->Info.k[0], 256.5);
            TestEqual(TEXT("K fy"), First->Info.k[4], 257.25);
            TestEqual(TEXT("K cx"), First->Info.k[2], W / 2.0);
            TestEqual(TEXT("K cy"), First->Info.k[5], H / 2.0);
            TestEqual(TEXT("P fx"), First->Info.p[0], 256.5);
            TestEqual(TEXT("P cy"), First->Info.p[6], H / 2.0);
        }
    }

    FPublishLog Log;
    TSharedRef<FRosSensorSink> Sink = MakeSink(ERosPublishProfile::Full, Log);

    // A record that carries no camera (its emitter described none): the image, no camera_info, quietly.
    GLog->AddOutputDevice(&Warnings);
    FSensorOutputRecord NoCamera = ImageRecord(TEXT("Cube"), TEXT("rgb"), 0, 10, ESensorPixelEncoding::Bgra8Color, W, H);
    NoCamera.CameraIntrinsics.Reset();
    TestTrue(TEXT("an image with no camera still goes out"), Sink->Consume(NoCamera));
    GLog->RemoveOutputDevice(&Warnings);
    TestEqual(TEXT("...its image_raw"), Log.Count(TEXT("/rs/S12_Spectator/Cube/rgb/image_raw")), 1);
    TestEqual(TEXT("...and no camera_info"), Log.Count(TEXT("/rs/S12_Spectator/Cube/rgb/camera_info")), 0);
    TestEqual(FString::Printf(TEXT("...with no Warning (got: %s)"), *FString::Join(Warnings.Lines, TEXT(" | "))), Warnings.Lines.Num(), 0);

    // The capture's own positive control: a Warning the sink does give (an image with no
    // pixel-encoding tag) is seen by it.
    AddExpectedMessagePlain(TEXT("carries no pixel-encoding tag"), ELogVerbosity::Warning, EAutomationExpectedMessageFlags::Contains, 1);
    GLog->AddOutputDevice(&Warnings);
    FSensorOutputRecord Untagged = ImageRecord(TEXT("Cube"), TEXT("mystery"), 1, 11, ESensorPixelEncoding::Bgra8Color, W, H);
    Untagged.Encoding = ESensorPixelEncoding::None;
    TestFalse(TEXT("an untagged image is refused"), Sink->Consume(Untagged));
    GLog->RemoveOutputDevice(&Warnings);
    TestEqual(TEXT("...and the capture sees the sink's Warning for it"), Warnings.Lines.Num(), 1);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkMinimalRefusesSidecarsTest, "RealisticSensorsROS.Sink.MinimalRefusesSidecars", TestFlags)

bool FRSROSSinkMinimalRefusesSidecarsTest::RunTest(const FString& Parameters)
{
    // The sink reads nothing out of a sensor_config (camera_info comes from the image records), so
    // in the Minimal profile — whose topic set has no sidecar — a camera's sensor_config is
    // refused like every other sidecar: Consume answers false (RS counts it among the sink's
    // refused records) and nothing is published. It used to be accepted, as the source of the
    // pinhole. Full publishes it, latched, verbatim.
    for (const FString& Config : { ConfigJson(W, H), OrthoConfigJson(W, H) })
    {
        FPublishLog MinimalLog;
        TSharedRef<FRosSensorSink> Minimal = MakeSink(ERosPublishProfile::Minimal, MinimalLog);
        TestFalse(TEXT("Minimal refuses a camera's sensor_config"),
            Minimal->Consume(SidecarRecord(TEXT("GoldenRGB"), TEXT("sensor_config"), Config)));
        TestFalse(TEXT("Minimal refuses any other sidecar"),
            Minimal->Consume(SidecarRecord(TEXT("S12_VerifySeg"), TEXT("instance_map"), TEXT("{\"instances\": []}"))));
        TestEqual(TEXT("Minimal publishes nothing for a sidecar"), MinimalLog.Messages.Num(), 0);

        FPublishLog FullLog;
        TSharedRef<FRosSensorSink> Full = MakeSink(ERosPublishProfile::Full, FullLog);
        TestTrue(TEXT("Full accepts a camera's sensor_config"),
            Full->Consume(SidecarRecord(TEXT("GoldenRGB"), TEXT("sensor_config"), Config)));
        if (TestEqual(TEXT("Full publishes it"), FullLog.Messages.Num(), 1))
        {
            TestEqual(TEXT("...on the sensor's sensor_config topic"), FullLog.Messages[0].Topic,
                FString(TEXT("/rs/S12_Spectator/GoldenRGB/sensor_config")));
            TestTrue(TEXT("...latched"), FullLog.Messages[0].bLatched);
            TestEqual(TEXT("...verbatim"), FullLog.Messages[0].Text, Config);
        }
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkExportNameAddressTest, "RealisticSensorsROS.Sink.ExportNameAddress", TestFlags)

bool FRSROSSinkExportNameAddressTest::RunTest(const FString& Parameters)
{
    // What RS claims for a sensor while a session holds it (ISensorSink::GetExportNameAddress): this
    // sink's topic base, so two sensors RS would let through are never one topic.
    FPublishLog Log;
    TSharedRef<FRosSensorSink> Sink = MakeSink(ERosPublishProfile::Full, Log);
    const ISensorSink& AsSink = *Sink;

    TestEqual(TEXT("the address is the topic base"), AsSink.GetExportNameAddress(TEXT("Drone_1"), TEXT("Cam")), FString(TEXT("/rs/Drone_1/Cam")));
    FSensorOutputRecord Record = ImageRecord(TEXT("Cam"), TEXT("rgb"), 0, 10, ESensorPixelEncoding::Bgra8Color, W, H);
    Record.HostName = TEXT("Drone-1");
    TestEqual(TEXT("...the one a record of that sensor is published under"),
        AsSink.GetExportNameAddress(Record.HostName, Record.SensorName), FRosSensorSink::TopicBase(Record));
    TestFalse(TEXT("it is not empty: this sink addresses by export name"), AsSink.GetExportNameAddress(TEXT("A"), TEXT("B")).IsEmpty());

    // Names the token sanitiser spells alike are ONE address (two folders on disk, one topic).
    TestEqual(TEXT("host 'Drone-1' and 'Drone_1'"), AsSink.GetExportNameAddress(TEXT("Drone-1"), TEXT("Cam")),
        AsSink.GetExportNameAddress(TEXT("Drone_1"), TEXT("Cam")));
    TestEqual(TEXT("sensor 'Cam-1' and 'Cam_1'"), AsSink.GetExportNameAddress(TEXT("Drone"), TEXT("Cam-1")),
        AsSink.GetExportNameAddress(TEXT("Drone"), TEXT("Cam_1")));
    // ...and with case, as topics are.
    TestFalse(TEXT("'Drone' and 'drone' are two topics"), AsSink.GetExportNameAddress(TEXT("Drone"), TEXT("Cam"))
        .Equals(AsSink.GetExportNameAddress(TEXT("drone"), TEXT("Cam")), ESearchCase::CaseSensitive));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkHostTokenTest, "RealisticSensorsROS.Sink.HostToken", TestFlags)

bool FRSROSSinkHostTokenTest::RunTest(const FString& Parameters)
{
    FPublishLog Log;
    TSharedRef<FRosSensorSink> Sink = MakeSink(ERosPublishProfile::Full, Log);

    // The record's HostName IS the actor's export name (RS_Name tag, else the full FName — RS
    // ADR-0024 amendment 2026-09-25): it names the host in topics and frame_id, sanitized, and
    // nothing is label-dependent any more, so nothing warns.
    FSensorOutputRecord Config = SidecarRecord(TEXT("Cam"), TEXT("sensor_config"), ConfigJson(W, H));
    Config.HostName = TEXT("Drone_1");
    Sink->Consume(Config);
    FSensorOutputRecord Tagged = ImageRecord(TEXT("Cam"), TEXT("rgb"), 0, 10, ESensorPixelEncoding::Bgra8Color, W, H);
    Tagged.HostName = TEXT("Drone_1");
    Sink->Consume(Tagged);
    TestTrue(TEXT("HostName is the topic's host token"), Log.Topics().Contains(TEXT("/rs/Drone_1/Cam/rgb/image_raw")));
    TestTrue(TEXT("...and the camera_info's"), Log.Topics().Contains(TEXT("/rs/Drone_1/Cam/rgb/camera_info")));
    const FPublished* Image = Log.Messages.FindByPredicate([](const FPublished& M) { return M.Type == TEXT("image"); });
    TestTrue(TEXT("...and the frame_id's"), Image && FString(UTF8_TO_TCHAR(Image->Image.header.frame_id.c_str())) == TEXT("Drone_1/Cam"));

    FSensorOutputRecord Untagged = ImageRecord(TEXT("Cam"), TEXT("rgb"), 1, 20, ESensorPixelEncoding::Bgra8Color, W, H);
    Untagged.HostName = TEXT("BP_Drone_C_1");
    Sink->Consume(Untagged);
    TestTrue(TEXT("an untagged host: its full FName, sanitized"), Log.Topics().Contains(TEXT("/rs/BP_Drone_C_1/Cam/rgb/image_raw")));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkOrthoNoCameraInfoTest, "RealisticSensorsROS.Sink.OrthoNoCameraInfo", TestFlags)

bool FRSROSSinkOrthoNoCameraInfoTest::RunTest(const FString& Parameters)
{
    // Owner decision: an orthographic camera publishes its images and NO
    // camera_info — quietly: it is by design, so no per-channel Warning.
    struct FWarnings : public FOutputDevice
    {
        TArray<FString> Lines;
        virtual void Serialize(const TCHAR* V, ELogVerbosity::Type Verbosity, const FName& Category) override
        {
            if (Verbosity <= ELogVerbosity::Warning && Category == TEXT("LogRealisticSensorsROS")) { Lines.Add(V); }
        }
    } Warnings;
    GLog->AddOutputDevice(&Warnings);

    FPublishLog Log;
    TSharedRef<FRosSensorSink> Sink = MakeSink(ERosPublishProfile::Full, Log);
    Sink->Consume(SidecarRecord(TEXT("ThermalSensor"), TEXT("sensor_config"), OrthoConfigJson(W, H)));
    for (int64 F = 0; F < 3; ++F)
    {
        Sink->Consume(OrthoImageRecord(TEXT("ThermalSensor"), TEXT("raw"), F, 10 + F, ESensorPixelEncoding::FloatCelsius, W, H));
        Sink->Consume(OrthoImageRecord(TEXT("ThermalSensor"), TEXT("raw_colorized"), F, 10 + F, ESensorPixelEncoding::Bgra8FalseColor, W, H));
    }
    GLog->RemoveOutputDevice(&Warnings);

    TestEqual(TEXT("every image goes out"), Log.Count(TEXT("/rs/S12_Spectator/ThermalSensor/raw/image_raw")), 3);
    TestEqual(TEXT("no camera_info for any channel"),
        Log.Count(TEXT("/rs/S12_Spectator/ThermalSensor/raw/camera_info"))
        + Log.Count(TEXT("/rs/S12_Spectator/ThermalSensor/raw_colorized/camera_info")), 0);
    TestEqual(FString::Printf(TEXT("no Warning (got: %s)"), *FString::Join(Warnings.Lines, TEXT(" | "))), Warnings.Lines.Num(), 0);
    TestTrue(TEXT("the scale is in the latched sensor_config"),
        Log.Topics().Contains(TEXT("/rs/S12_Spectator/ThermalSensor/sensor_config")));

    // A camera that turns perspective gets camera_info from its very next image: the record says
    // so, and the orthographic sensor_config still latched does not stand in the way.
    Sink->Consume(ImageRecord(TEXT("ThermalSensor"), TEXT("raw"), 3, 13, ESensorPixelEncoding::FloatCelsius, W, H));
    TestEqual(TEXT("perspective again: camera_info again"), Log.Count(TEXT("/rs/S12_Spectator/ThermalSensor/raw/camera_info")), 1);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkTopicCollisionTest, "RealisticSensorsROS.Sink.TopicCollision", TestFlags)

bool FRSROSSinkTopicCollisionTest::RunTest(const FString& Parameters)
{
    FPublishLog Log;
    TSharedRef<FRosSensorSink> Sink = MakeSink(ERosPublishProfile::Full, Log);
    // Once per colliding TOPIC: sensor_config and rgb/image_raw (camera_info rides with the image).
    AddExpectedMessagePlain(TEXT("is published by two sources that sanitize to the same name"), ELogVerbosity::Warning,
        EAutomationExpectedMessageFlags::Contains, 2);
    Sink->Consume(SidecarRecord(TEXT("Cam-1"), TEXT("sensor_config"), ConfigJson(W, H)));
    Sink->Consume(SidecarRecord(TEXT("Cam_1"), TEXT("sensor_config"), ConfigJson(W, H)));
    for (int64 F = 0; F < 2; ++F)
    {
        Sink->Consume(ImageRecord(TEXT("Cam-1"), TEXT("rgb"), F, 10 + F, ESensorPixelEncoding::Bgra8Color, W, H));
        Sink->Consume(ImageRecord(TEXT("Cam_1"), TEXT("rgb"), F, 10 + F, ESensorPixelEncoding::Bgra8Color, W, H));
    }
    TestEqual(TEXT("both still publish, on the one topic"), Log.Count(TEXT("/rs/S12_Spectator/Cam_1/rgb/image_raw")), 4);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSSinkClockModesTest, "RealisticSensorsROS.Sink.ClockModes", TestFlags)

bool FRSROSSinkClockModesTest::RunTest(const FString& Parameters)
{
    struct FCase { ERosClockMode Mode; bool bTempoOn; bool bExpectPublish; const TCHAR* ModeName; };
    for (const FCase& C : { FCase{ERosClockMode::Auto, false, true, TEXT("Auto")}, FCase{ERosClockMode::Auto, true, false, TEXT("Auto")},
                            FCase{ERosClockMode::Always, false, true, TEXT("Always")}, FCase{ERosClockMode::Always, true, true, TEXT("Always")},
                            FCase{ERosClockMode::Never, false, false, TEXT("Never")}, FCase{ERosClockMode::Never, true, false, TEXT("Never")} })
    {
        const FString What = FString::Printf(TEXT("%s, TempoROS clock %s"), C.ModeName, C.bTempoOn ? TEXT("on") : TEXT("off"));
        FPublishLog Log;
        TSharedRef<FRosSensorSink> Sink = MakeSink(ERosPublishProfile::Full, Log, C.Mode, C.bTempoOn);
        FeedConfigs(*Sink);
        for (const FSensorOutputRecord& R : S12Frame(1, 100)) { Sink->Consume(R); }
        TestEqual(What + TEXT(": /clock messages"), Log.Count(TEXT("/clock")), C.bExpectPublish ? 1 : 0);
        TestTrue(What + TEXT(": the frame's images still go out"), Log.Count(TEXT("/rs/S12_Spectator/ThermalSensor/raw/image_raw")) == 1);

        FJsonObject Desc;
        Sink->DescribeSession(Desc);
        TestEqual(What + TEXT(": described clock_mode"), Desc.GetStringField(TEXT("clock_mode")), FString(C.ModeName));
        TestEqual(What + TEXT(": described clock_published"), Desc.GetBoolField(TEXT("clock_published")), C.bExpectPublish);
        TestEqual(What + TEXT(": described profile"), Desc.GetStringField(TEXT("profile")), FString(TEXT("Full")));
        TestFalse(What + TEXT(": a reason is given"), Desc.GetStringField(TEXT("clock_reason")).IsEmpty());
        TestEqual(What + TEXT(": described tempo_clock_server"), Desc.GetBoolField(TEXT("tempo_clock_server")), C.bTempoOn);
        // Never with TempoROS's server on: the sink is silent, the process is not — the reason must say so.
        TestEqual(What + TEXT(": the reason says whether this process still publishes /clock"),
            Desc.GetStringField(TEXT("clock_reason")).Contains(TEXT("still publishes /clock from this process")),
            C.Mode == ERosClockMode::Never && C.bTempoOn);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSTransportExplicitQosTest, "RealisticSensorsROS.Transport.ExplicitQos", TestFlags)

bool FRSROSTransportExplicitQosTest::RunTest(const FString& Parameters)
{
    struct FCase { const TCHAR* Name; FROSQOSProfile Qos; size_t Depth; rmw_qos_durability_policy_t Durability; };
    for (const FCase& C : { FCase{TEXT("stream"), StreamQos(), 10, RMW_QOS_POLICY_DURABILITY_VOLATILE},
                            FCase{TEXT("latched"), LatchedQos(), 1, RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL} })
    {
        const rmw_qos_profile_t P = C.Qos.ToROS().get_rmw_qos_profile();
        const auto What = [&C](const TCHAR* Field) { return FString::Printf(TEXT("%s: %s"), C.Name, Field); };
        TestEqual(What(TEXT("history keep last")), (int32)P.history, (int32)RMW_QOS_POLICY_HISTORY_KEEP_LAST);
        TestEqual(What(TEXT("depth")), (int64)P.depth, (int64)C.Depth);
        TestEqual(What(TEXT("reliable")), (int32)P.reliability, (int32)RMW_QOS_POLICY_RELIABILITY_RELIABLE);
        TestEqual(What(TEXT("durability")), (int32)P.durability, (int32)C.Durability);
        TestEqual(What(TEXT("liveliness")), (int32)P.liveliness, (int32)RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT);
        struct FDuration { const TCHAR* Field; rmw_time_t Value; };
        for (const FDuration& D : { FDuration{TEXT("deadline"), P.deadline}, FDuration{TEXT("lifespan"), P.lifespan},
                                    FDuration{TEXT("lease"), P.liveliness_lease_duration} })
        {
            TestTrue(What(D.Field) + TEXT(" unspecified"), D.Value.sec == 0 && D.Value.nsec == 0);
        }
        TestFalse(What(TEXT("no shared memory")), C.Qos.bUseSharedMemory);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRSROSTransportRosIsInitializedTest, "RealisticSensorsROS.Transport.RosIsInitialized", TestFlags)

bool FRSROSTransportRosIsInitializedTest::RunTest(const FString& Parameters)
{
    // NOTE: FTempoROSModule::StartupModule runs rclcpp::init (TempoROS.cpp InitROS), and this module
    // depends on TempoROS, so the context is up before any test can run. rclcpp's init failure is
    // logged once at startup, outside every test, so the suite cannot see it any other way. Creates no
    // node (node teardown hangs UE on this host, see PURPOSE).
    const TCHAR* const Fix = TEXT("The startup log has 'Failed to initialize rclcpp': the usual cause is the two OpenSSL "
                                  "1.1 DLLs missing beside the rclcpp binaries; run tools/temporos/post_setup_windows.sh "
                                  "from the testbed root (README)");
    return TestTrue(FString::Printf(TEXT("rclcpp is initialized (FTempoROSModule::IsROSInitialized). %s"), Fix),
        FTempoROSModule::IsROSInitialized());
}

#endif // WITH_DEV_AUTOMATION_TESTS && WITH_EDITOR

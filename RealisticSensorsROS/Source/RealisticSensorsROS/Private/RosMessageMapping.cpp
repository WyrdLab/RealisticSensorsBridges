#include "RosMessageMapping.h"

#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Policies/CondensedJsonPrintPolicy.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

namespace RSROS
{

const char* RosImageEncoding(ESensorPixelEncoding Encoding)
{
    switch (Encoding)
    {
        case ESensorPixelEncoding::Bgra8Color:
        case ESensorPixelEncoding::Bgra8FalseColor: return "bgra8";
        case ESensorPixelEncoding::Gray8:
        case ESensorPixelEncoding::SegClassId:      return "mono8";
        case ESensorPixelEncoding::Norm16RG:        return "mono16";
        case ESensorPixelEncoding::SegInstanceId:   return "rgb8";
        case ESensorPixelEncoding::FloatCelsius:
        case ESensorPixelEncoding::FloatScalar:     return "32FC1";
        case ESensorPixelEncoding::FloatRgba:       return "32FC4";
        // TODO(scope): no message decided for raw depth and raw optical flow (RosMessageMapping.h
        // ENCODINGS; RS ADR-0040 decision 6). Test: RealisticSensorsROS.Sink.UnmappedEncodingIsRefused.
        case ESensorPixelEncoding::FloatDepthCm:
        case ESensorPixelEncoding::FloatFlowPx:     return nullptr;
        case ESensorPixelEncoding::None:            return nullptr;
    }
    return nullptr;
}

bool IsImageInProfile(ESensorPixelEncoding Encoding, ERosPublishProfile Profile)
{
    if (RosImageEncoding(Encoding) == nullptr)
    {
        return false;
    }
    if (Profile == ERosPublishProfile::Full)
    {
        return true;
    }
    // Minimal: temperature and scene colour only.
    return Encoding == ESensorPixelEncoding::FloatCelsius
        || Encoding == ESensorPixelEncoding::Bgra8Color
        || Encoding == ESensorPixelEncoding::FloatRgba;
}

builtin_interfaces::msg::Time ToRosTime(int64 StampNs)
{
    builtin_interfaces::msg::Time Time;
    // Floor division, so a (never expected) negative stamp still has 0 <= nanosec < 1e9.
    int64 Sec = StampNs / 1000000000LL;
    int64 NSec = StampNs % 1000000000LL;
    if (NSec < 0)
    {
        NSec += 1000000000LL;
        Sec -= 1;
    }
    Time.sec = static_cast<int32_t>(Sec);
    Time.nanosec = static_cast<uint32_t>(NSec);
    return Time;
}

int64 FromRosTime(const builtin_interfaces::msg::Time& Time)
{
    return static_cast<int64>(Time.sec) * 1000000000LL + static_cast<int64>(Time.nanosec);
}

bool ToImage(const FSensorOutputRecord& Record, const std::string& FrameId,
             sensor_msgs::msg::Image& Out, FString& OutError)
{
    if (!Record.Payload.IsValid())
    {
        OutError = TEXT("no payload");
        return false;
    }
    const char* Encoding = RosImageEncoding(Record.Encoding);
    if (!Encoding)
    {
        OutError = Record.Encoding == ESensorPixelEncoding::None
            ? FString(TEXT("no pixel-encoding tag (ESensorPixelEncoding::None)"))
            : FString::Printf(TEXT("no ROS message is decided for pixel-encoding tag %d"), static_cast<int32>(Record.Encoding));
        return false;
    }
    const ESensorRecordKind Kind = Record.Payload->GetKind();
    if (!IsPixelEncodingOfKind(Record.Encoding, Kind))
    {
        OutError = FString::Printf(TEXT("encoding tag %d does not describe a payload of kind %d"),
            static_cast<int32>(Record.Encoding), static_cast<int32>(Kind));
        return false;
    }
    const int64 Count = static_cast<int64>(Record.Width) * Record.Height;
    if (Record.Width <= 0 || Record.Height <= 0 || Record.Payload->Num() != Count)
    {
        OutError = FString::Printf(TEXT("%lld pixels for %dx%d"), Record.Payload->Num(), Record.Width, Record.Height);
        return false;
    }

    Out.header.stamp = ToRosTime(Record.CaptureEndNs);   // capture_end_ns: the join key (ADR-0034)
    Out.header.frame_id = FrameId;
    Out.width = static_cast<uint32_t>(Record.Width);
    Out.height = static_cast<uint32_t>(Record.Height);
    Out.encoding = Encoding;
    Out.is_bigendian = 0;

    const int32 N = static_cast<int32>(Count);
    switch (Record.Encoding)
    {
        case ESensorPixelEncoding::Bgra8Color:
        case ESensorPixelEncoding::Bgra8FalseColor:
        {
            // NOTE: alpha forced opaque, like the file sink's encoder: an LDR sensor image's alpha is
            // renderer coverage, not signal (RS SensorExportUtils EncodeAndSaveLdr). Done
            // in this message's own copy — the payload is shared with every other sink.
            const TArray<FColor>& Px = Record.Payload->GetLdr();
            Out.step = static_cast<uint32_t>(Record.Width) * 4;
            Out.data.resize(static_cast<size_t>(N) * 4);
            uint8_t* Dst = Out.data.data();
            for (int32 i = 0; i < N; ++i, Dst += 4)
            {
                Dst[0] = Px[i].B; Dst[1] = Px[i].G; Dst[2] = Px[i].R; Dst[3] = 255;
            }
            break;
        }
        case ESensorPixelEncoding::Gray8:
        case ESensorPixelEncoding::SegClassId:
        {
            const TArray<FColor>& Px = Record.Payload->GetLdr();
            Out.step = static_cast<uint32_t>(Record.Width);
            Out.data.resize(static_cast<size_t>(N));
            for (int32 i = 0; i < N; ++i) { Out.data[i] = Px[i].R; }
            break;
        }
        case ESensorPixelEncoding::Norm16RG:
        {
            const TArray<FColor>& Px = Record.Payload->GetLdr();
            Out.step = static_cast<uint32_t>(Record.Width) * 2;
            Out.data.resize(static_cast<size_t>(N) * 2);
            for (int32 i = 0; i < N; ++i)
            {
                Out.data[2 * i]     = Px[i].G;   // little-endian: low byte first
                Out.data[2 * i + 1] = Px[i].R;
            }
            break;
        }
        case ESensorPixelEncoding::SegInstanceId:
        {
            const TArray<FColor>& Px = Record.Payload->GetLdr();
            Out.step = static_cast<uint32_t>(Record.Width) * 3;
            Out.data.resize(static_cast<size_t>(N) * 3);
            uint8_t* Dst = Out.data.data();
            for (int32 i = 0; i < N; ++i, Dst += 3)
            {
                Dst[0] = Px[i].R; Dst[1] = Px[i].G; Dst[2] = Px[i].B;
            }
            break;
        }
        case ESensorPixelEncoding::FloatCelsius:
        case ESensorPixelEncoding::FloatScalar:
        {
            const TArray<FLinearColor>& Px = Record.Payload->GetHdr();
            Out.step = static_cast<uint32_t>(Record.Width) * sizeof(float);
            Out.data.resize(static_cast<size_t>(N) * sizeof(float));
            float* Dst = reinterpret_cast<float*>(Out.data.data());
            for (int32 i = 0; i < N; ++i) { Dst[i] = Px[i].R; }
            break;
        }
        case ESensorPixelEncoding::FloatRgba:
        {
            static_assert(sizeof(FLinearColor) == 4 * sizeof(float), "FLinearColor is four packed floats R,G,B,A");
            const TArray<FLinearColor>& Px = Record.Payload->GetHdr();
            Out.step = static_cast<uint32_t>(Record.Width) * sizeof(FLinearColor);
            Out.data.resize(static_cast<size_t>(N) * sizeof(FLinearColor));
            FMemory::Memcpy(Out.data.data(), Px.GetData(), Out.data.size());
            break;
        }
        case ESensorPixelEncoding::FloatDepthCm:
        case ESensorPixelEncoding::FloatFlowPx:
        case ESensorPixelEncoding::None:
            break;   // rejected above
    }
    return true;
}

sensor_msgs::msg::CameraInfo ToCameraInfo(const FSensorCameraIntrinsics& Camera, int64 StampNs, const std::string& FrameId)
{
    // NOTE: RS's principal point is whatever FCameraIntrinsics::FromFOV says (W/2, H/2), passed
    // through unchanged — the file tree's sensor_config carries the same numbers (RS computes
    // both in UCameraSensorBase::DescribeCamera).
    sensor_msgs::msg::CameraInfo Info;
    Info.header.stamp = ToRosTime(StampNs);
    Info.header.frame_id = FrameId;
    Info.width = static_cast<uint32_t>(Camera.ImageWidth);
    Info.height = static_cast<uint32_t>(Camera.ImageHeight);
    Info.distortion_model = "plumb_bob";
    Info.d = { 0.0, 0.0, 0.0, 0.0, 0.0 };
    Info.k = { Camera.Fx, 0.0, Camera.Cx,
               0.0, Camera.Fy, Camera.Cy,
               0.0, 0.0, 1.0 };
    Info.r = { 1.0, 0.0, 0.0,
               0.0, 1.0, 0.0,
               0.0, 0.0, 1.0 };
    Info.p = { Camera.Fx, 0.0, Camera.Cx, 0.0,
               0.0, Camera.Fy, Camera.Cy, 0.0,
               0.0, 0.0, 1.0, 0.0 };
    return Info;
}

bool ToFrameMetadataJson(const FString& RecordJson, int64 FrameNumber, FString& OutJson)
{
    // Numbers are kept as their TEXT: parsed to double, capture_start_ns / capture_end_ns would
    // round past 2^53 ns (~104 days of world time). Test: RealisticSensorsROS.Mapping.FrameMetadataJson.
    TSharedPtr<FJsonObject> Root;
    if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(RecordJson), Root,
            FJsonSerializer::EFlags::StoreNumbersAsStrings) || !Root.IsValid())
    {
        return false;
    }
    Root->RemoveField(TEXT("output_files"));
    Root->SetField(TEXT("frame_number"), MakeShared<FJsonValueNumberString>(FString::Printf(TEXT("%lld"), FrameNumber)));

    OutJson.Reset();
    const TSharedRef<TJsonWriter<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>> Writer =
        TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&OutJson);
    return FJsonSerializer::Serialize(Root.ToSharedRef(), Writer);
}

FString SanitizeToken(const FString& Name)
{
    FString Out;
    Out.Reserve(Name.Len() + 1);
    for (const TCHAR C : Name)
    {
        const bool bAllowed = (C >= TEXT('a') && C <= TEXT('z')) || (C >= TEXT('A') && C <= TEXT('Z'))
            || (C >= TEXT('0') && C <= TEXT('9')) || C == TEXT('_');
        const TCHAR Mapped = bAllowed ? C : TEXT('_');
        if (Mapped == TEXT('_') && Out.EndsWith(TEXT("_")))
        {
            continue;
        }
        Out.AppendChar(Mapped);
    }
    if (Out.IsEmpty())
    {
        return TEXT("unnamed");
    }
    // A leading digit is illegal and a leading '_' makes a HIDDEN topic (ros2 topic list omits it
    // without --include-hidden-topics): prefix a letter instead.
    if (FChar::IsDigit(Out[0]) || Out[0] == TEXT('_'))
    {
        Out.InsertAt(0, TEXT('x'));
    }
    return Out;
}

}

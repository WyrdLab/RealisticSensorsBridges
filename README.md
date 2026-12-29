# RealisticSensorsBridges

Adapter plugins that connect RealisticSensors (RS)
to other systems. RS itself stays free of ROS and Tempo; each bridge depends on RS, never the other way round.

| Plugin | Needs | What it does |
|---|---|---|
| `RealisticSensorsROS` | RS, TempoROS | Publishes RS output as standard ROS 2 messages (`sensor_msgs` Image / CameraInfo, `std_msgs` String, `/clock`) as the `ros` output sink. Builds on a stock engine. |
| `RealisticSensorsTempo` | RS, Tempo (`TempoGeographic`), `GeoReferencing`, `SunPosition` | Makes RS follow Tempo's geographic date, time and place for the thermal time of day, clock and sun (RS ADR-0037). Builds only on a Tempo-patched engine; disabled by default. |

The two plugins do not depend on each other. Enable one, the other, or both.

`RealisticSensorsROS` publishes a `sensor_msgs/CameraInfo` (`<base>/<channel>/camera_info`) beside every image of a
perspective camera, with the image's stamp and frame id. It is built from the typed intrinsics the image record
itself carries (RS `FSensorOutputRecord::CameraIntrinsics`: the numbers the sensor's `sensor_config.json` states),
never from the text of `sensor_config`, so it is there from a sensor's first image, in either profile, whether or
not a `sensor_config` record reached the sink. An orthographic camera publishes no `camera_info` (a pinhole message
cannot describe it; its scale is in its `sensor_config`), and neither does an image that carries no camera (the
cube's). The topic table is in `RealisticSensorsROS/Source/RealisticSensorsROS/Private/RosSensorSink.h`.

For thermal pictures take `image_raw` or its `zstd` form: `compressedDepth` is made for distances, stops at 10 by default and
garbles temperatures.

ROS discovery reaches the whole local network by default. TempoROS's `ROS Discovery Range` setting (in the
TempoROS fork the testbed pins) defaults to `Subnet`, network-wide; set it to
`Localhost` to keep ROS traffic on this machine. `Localhost` also cuts off a subscriber in WSL2 (NAT networking, the default) or
in a container, silently.

## Status: no releases yet

There are no releases. A consumer pins a commit (a submodule pin, or a checked-out commit id) and moves the pin on
purpose: anything can change from one commit to the next, names, layouts and file formats included.

## Clone

```bash
git clone <repo URL> RealisticSensorsBridges
cd RealisticSensorsBridges
```

## Use

Add this repo as a submodule under the project's `Plugins/` folder, next to RS:

```
Plugins/
├── RealisticSensors/
└── RealisticSensorsBridges/
    ├── RealisticSensorsROS/
    └── RealisticSensorsTempo/
```

Unreal finds both `.uplugin` files below `Plugins/` at any depth. Enable the ones you want in the `.uproject`.

Both plugins are written against a specific RS commit. Pin this repo and RS together and bump them together.

## History

Split out of the thermal host project (`<Project>/Plugins/`) on 2026-10-01 with its commit history. Commit messages
that cite that project's record ids refer to that project's record.
Correction 2026-11-02: the public repository starts with fresh history, so those commit messages are not in it.

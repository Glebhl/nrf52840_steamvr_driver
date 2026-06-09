# JSON Configuration Design

## Goal

Add a convenient JSON-based API for reading and saving driver settings, then move the current hardcoded runtime settings into that JSON file.

The API must stay small and avoid one large settings translation unit that owns every project-specific schema detail.

## Configuration File

The driver uses:

```text
mytracker/resources/settings.json
```

The file is user-editable. If it is missing, the driver creates it with default values.

## Error Handling

The configuration system uses a soft/defaulting mode:

- Missing file: create a full default JSON file and continue.
- Missing field: use the default for that field and write the completed value back on save.
- Unknown field: preserve it when possible and ignore it.
- Invalid JSON or incompatible top-level type: log the problem and continue with defaults.
- Invalid individual value: use the default value for that field.

SteamVR driver startup should not fail only because the settings file is missing or partially edited.

## Public API Shape

Add a small generic JSON store module, not a monolithic typed settings module:

```cpp
namespace config {

nlohmann::json LoadOrCreateDefault(const char *relativePath,
                                   const nlohmann::json &defaults);

bool Save(const char *relativePath, const nlohmann::json &data);

} // namespace config
```

The JSON store owns file location, loading, creation, parsing, and saving. Feature-specific code owns conversion from JSON to its own typed data.

Expected files:

- `src/config/json_config.hpp`
- `src/config/json_config.cpp`

## Settings In Scope

Move these runtime values from hardcoded constants into `settings.json`:

- Serial connection:
  - `serial.port`
  - `serial.baud`
- Trackers:
  - `trackers[].name`
  - `trackers[].serialNumber`
- Hardware assignments:
  - `assignments[].devId`
  - `assignments[].trackerName`
- Skeleton:
  - `skeleton[].trackerName`
  - `skeleton[].length`
  - `skeleton[].parent`
  - `skeleton[].initialTiltEuler`
- Mount offsets:
  - `mountOffsets[].trackerName`
  - `mountOffsets[].pitchDeg`
  - `mountOffsets[].yawDeg`
  - `mountOffsets[].rollDeg`

## Settings Out Of Scope

Do not move VIVE tracker emulation properties into JSON. These are tracker identity properties, not user settings:

- tracking system name
- model number
- manufacturer name
- controller type
- render model name
- wireless/battery capability flags
- controller role hint

They stay in `TrackerDevice`.

## JSON Shape

Use hex strings for transmitter IDs because they are easier to read and copy from firmware/debug output.

```json
{
  "serial": {
    "port": "COM16",
    "baud": 921600
  },
  "trackers": [
    {
      "name": "chest",
      "serialNumber": "MYTRACKER_CHEST"
    }
  ],
  "assignments": [
    {
      "devId": "0xEBAE8F5C",
      "trackerName": "chest"
    }
  ],
  "skeleton": [
    {
      "trackerName": "chest",
      "length": 0.3,
      "parent": null,
      "initialTiltEuler": {
        "pitchDeg": 0.0,
        "yawDeg": 0.0,
        "rollDeg": 0.0
      }
    }
  ],
  "mountOffsets": [
    {
      "trackerName": "chest",
      "pitchDeg": 90.0,
      "yawDeg": 180.0,
      "rollDeg": 180.0
    }
  ]
}
```

The actual generated default file should contain all six current trackers, assignments, skeleton bones, and mount offsets.

## Integration Design

`ServerProvider` loads settings during initialization and uses them to:

- create `TrackerDevice` instances from `trackers`;
- configure `SerialReader` from `serial`;
- resolve incoming packet `devId` values through `assignments`;
- construct the skeleton from `skeleton`.

`MountOffsetFilter` receives mount offset data instead of using its internal hardcoded array.

`TrackerDevice` keeps its current VIVE properties unchanged.

## Verification

Use the existing build command as the primary verification:

```text
g++ -std=c++20 -shared -Iinclude src/steamvr/*.cpp src/serial/*.cpp src/filters/*.cpp src/config/*.cpp -o driver_mytracker.dll
```

Also verify that:

- default settings JSON is created when missing;
- partial JSON is completed with defaults;
- hex `devId` strings parse into the existing assignment IDs;
- existing behavior remains the same when the generated default config is used.

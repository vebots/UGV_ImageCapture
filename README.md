# Femto CAN Trigger Capture

[日本語](./README-ja.md)

This application saves the latest frames from Orbbec cameras with GNSS times received over CAN. This README describes CAN mode using `CanTriggerCapture`.

## Requirements and setup

- Windows and Visual Studio 2022 (C++, v143 toolset)
- Orbbec cameras, Orbbec SDK, and OpenCV
- A LAWICEL CAN-USB adapter. The CANUSB DLL and import library are downloaded separately for the Debug x64 configuration.
- The `SerialReadDll` library and runtime DLL
- A device that sends CAN messages containing GNSS time

Open [`fento_2.sln`](./fento_2.sln) in Visual Studio, configure the include and library paths for your environment, and build the project. The current [`fento_2.vcxproj`](./fento_2.vcxproj) contains absolute paths specific to the development environment. The `Debug | x64` and `Release | x64` configurations also differ: the latter does not include the CAN library link setting, so adjust the configuration you use. At runtime, ensure that the required DLLs, including Orbbec SDK, CAN-USB, and SerialReadDll, can be loaded.

The repository includes the Debug executable, configuration, Orbbec and SerialReadDll DLLs, and Orbbec extension DLLs in `x64\Debug`. The LAWICEL CANUSB DLL and import library are not included; obtain them as described below. Run the application with `x64\Debug` as the working directory. This Debug build also requires the Visual Studio 2022 x64 Debug runtime (`MSVCP140D.dll`, `VCRUNTIME140D.dll`, `VCRUNTIME140_1D.dll`, and `ucrtbased.dll`) and `FTD2XX.dll` from the FTDI D2XX driver. The Debug runtime is not redistributable and is not included. For other output directories, arrange for the required DLLs to be available separately.

### Obtaining the LAWICEL CANUSB DLL and library

Each user should download the official **CANUSB DLL Driver Package** from the [LAWICEL CANUSB support page](https://www.canusb.com/support/canusb-support/) and use its 64-bit files:

- Copy `dll64/canusbdrv64.dll` from the ZIP to `x64\Debug\canusbdrv64.dll`.
- Copy `lib64/canusbdrv64.lib` from the ZIP to `lib\canusbdrv64.lib`.

The `Debug | x64` configuration links `lib\canusbdrv64.lib` and loads `x64\Debug\canusbdrv64.dll` at runtime. These vendor files are not included in the repository and are ignored by Git. See [`LAWICEL-CANUSB-NOTICE.md`](./LAWICEL-CANUSB-NOTICE.md) for their source and the redistribution-license status.

See [`OrbbecSDK-LICENSE.txt`](./x64/Debug/OrbbecSDK-LICENSE.txt) for the Orbbec SDK 2.4.11 license and [OrbbecSDK_v2](https://github.com/orbbec/OrbbecSDK_v2/tree/v2.4.11) for its source code.

## Editing config.txt

At startup, the application reads `config.txt` from the **current working directory**, which is not necessarily the executable's directory. Place the configuration file in the working directory used to launch the application.

Example [`config.txt`](./config.txt):

```text
GNSS Connect : false
GNSS COM : 4
IMU Connect : false
IMU COM : 6
Device count : 2
CAN mode : true
```

Each line uses the format `item subitem : value`, with spaces around the colon. Specify `true` in lowercase.

| Item | Description |
| --- | --- |
| `Device count` | Number of cameras to use. Specify an integer no greater than the number of connected cameras. |
| `CAN mode` | Set to `true` for CAN mode. `false` selects traditional capture mode. |
| `GNSS Connect`, `GNSS COM` | GNSS serial connection settings for traditional capture mode. Not used in CAN mode. |
| `IMU Connect`, `IMU COM` | IMU serial connection settings for traditional capture mode. Not used in CAN mode. |

In CAN mode, GNSS time is obtained from CAN messages, not a serial port. If omitted, the camera count defaults to 3 and CAN mode defaults to `false`. The application cannot start capture if the configuration file is missing.

## Starting capture and CAN input

1. Connect the cameras, CAN-USB adapter, and CAN transmitter.
2. Set `Device count` and `CAN mode : true` in `config.txt`.
3. Launch the executable with the directory containing `config.txt` as the working directory.

The CAN bitrate is **500 kbit/s** and the target ID is **0xC1**. Data bytes 0–3 are read as a little-endian unsigned integer and divided by 100 to obtain GNSS time. Data byte 5 set to `0x00` is treated as a stop signal.

If multiple messages are in the receive buffer, only the latest `0xC1` among the drained messages is used as a trigger. Each camera queues its latest available frame for saving. The color stream is 3840×2160 MJPG at 15 fps; the depth stream is 512×512 Y16 at 15 fps.

**There is no one-image-per-GNSS-time limit.** Separately received `0xC1` messages with the same GNSS time can cause multiple saves from the same camera. If multiple triggers arrive before a camera frame is updated, the same frame can also be reused. Not every trigger necessarily produces a saved image, for example if triggers are skipped or no frame is available.

## Output files

Images are saved in the **executable's directory**. Each camera has a serial-number directory under a timestamped directory created when its capture thread starts.

```text
executable directory/
  YYYYMMDD_HHMMSS/
    camera serial number/
      HHMMSSmmm_GNSS-time_color.jpg
      HHMMSSmmm_GNSS-time_depth.y16
      trigger_log.csv
      missed_frame.csv
```

- The timestamp at the start of each filename is the PC's local time **when the save operation runs**, not the capture time or CAN receive time.
- Color images are JPEG; depth images are raw Y16 data. `missed_frame.csv` is written when a color or depth frame is missing.
- Each camera thread determines its own timestamped directory, so cameras may use different directories if startup crosses a second boundary.
- Camera parameter CSV files are written to the startup working directory, not the executable's directory.

### trigger_log.csv

The following information is recorded for each save operation:

| Column | Description |
| --- | --- |
| `save_pc` | PC local time when saving (`HHMMSSmmm`) |
| `gnsstime` | GNSS time obtained from CAN |
| `recv_tod_s` | PC local time when processing the CAN receive, in seconds since the start of the day |
| `color_tod_s`, `depth_tod_s` | SDK frame receive times converted to local seconds of day; 0 if the frame is missing |
| `color_sys_ms` | SDK system timestamp of the color frame, in milliseconds since the Unix epoch; 0 if the frame is missing |
| `can_ts_ms` | CAN adapter timestamp in milliseconds; wraps around |
| `trigger` | Receive trigger number associated with this save |
| `drained` | Total number of CAN messages drained from the FIFO in this receive operation, including messages other than `0xC1` |
| `save_queue` | Save queue length immediately before this task was added |

Account for clock differences when comparing `recv_tod_s` values from different PCs.

## Current shutdown behavior

The CAN receive loop stops when it receives a stop signal. However, the current implementation does not satisfy the save thread's exit condition, so the application may not exit automatically. Forcefully terminating the application can lose images still in the save queue; the shutdown behavior requires a future fix.

# delsys_trignosdk_client

[![Build](https://github.com/horus-arch/delsys_trignosdk_client/actions/workflows/build.yml/badge.svg)](https://github.com/horus-arch/delsys_trignosdk_client/actions/workflows/build.yml)
[![Test](https://github.com/horus-arch/delsys_trignosdk_client/actions/workflows/test.yml/badge.svg)](https://github.com/horus-arch/delsys_trignosdk_client/actions/workflows/test.yml)
[![Lint](https://github.com/horus-arch/delsys_trignosdk_client/actions/workflows/lint.yml/badge.svg)](https://github.com/horus-arch/delsys_trignosdk_client/actions/workflows/lint.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

C++ library for the **Delsys Trigno wireless EMG sensors**, through the Trigno SDK.

<p align="center">
  <img src="docs/images/trigno_base.png" width="420" alt="The base of the Trigno with its sensors">
</p>

## Features

- Raw EMG of up to 16 sensors, in volts
- Acceleration, angular velocity and magnetic field
- Orientation, with the filter VQF, a complementary filter, or from the sensor itself
- Gyroscope calibration
- Foot switches, load cells, goniometers and analog inputs
- Every mode of the sensors, with their range and filter
- Pairing
- Start and stop trigger of the base
- Time of the measurement or of the arrival
- Critical and optional sensors
- Rate and calibration report

## Architecture

The base is connected to a Windows computer, where the Trigno Control Utility sends the data into the network. The thread of this library reads it, finds the values of each sensor, gives them their units and times, and calls your callbacks. The EMG and the inertial data get their times from the same clock.

The data can come to you, or you ask for it: each callback of the data has its `getLatest`, which copies the newest value and never waits. That is for a loop with its own rate, as a controller. A callback gets every value, `getLatest` only the last one.

```mermaid
flowchart LR
    subgraph caller["Caller thread"]
        direction TB
        connection["<b>Connection</b><br/>connect · disconnect<br/>startStreaming · stopStreaming"]
        setup["<b>Sensors</b><br/>scan · pairSensor"]
        calibration["<b>Calibration</b><br/>calibrate"]
    end

    base(("Trigno Control<br/>Utility<br/>on Windows"))

    subgraph library["Library thread"]
        direction TB
        ports["DataPort, one for EMG<br/>and one for the rest<br/>bytes to radio frames"]
        client["Client<br/>time · losses"]
        sensor["Sensor, one for each Trigno<br/>units · rate"]
        filter["OrientationFilter<br/>offset · orientation"]
        ports --> client --> sensor --> filter
    end

    subgraph callbacks["Callbacks"]
        direction TB
        error["onError<br/>onWarning"]
        data["onEmg<br/>onOther"]
        inertial["onInertial"]
    end

    connection <-->|"questions, answers"| base
    setup <--> base
    calibration --> filter
    base -->|"TCP"| ports
    client -->|"silent or lost"| error
    sensor --> data
    filter --> inertial
```

## The folder

| Folder | What goes in |
|---|---|
| `include/delsys_trignosdk_client/` | the headers for whoever uses the library |
| `src/` | the code, in groups: `client`, `connection`, `sensors`, `filters` and `timing` |
| `examples/` | a small program that lists and pairs sensors, and prints their data |
| `tests/` | the tests, without and with a base |
| `docs/` | the picture, and the settings for the pages of the code |
| `third_party/` | the filters VQF and imu_tools |
| `cmake/` | warnings, sanitizers |

## Requirements

Ubuntu 24.04, and a Windows computer in the same network, with the base on its USB and the [Trigno SDK](https://delsys.com/support/trigno-sdk/) installed.

| What | Version | For |
|---|---|---|
| Asio (`libasio-dev`) | 1.28 | the network |
| CMake | 3.16 | building |
| C++ compiler | C++17 | building |
| GTest | any | the tests |
| Doxygen, Graphviz | any | the documentation, optional |

## Build

```bash
make build
```

This builds the library, the example and the tests. `make` alone shows all commands. `colcon build` works too, and leaves the tests out. All options are explained at the top of [CMakeLists.txt](CMakeLists.txt). Another CMake project uses the library with `find_package(delsys_trignosdk_client REQUIRED)` and the target `delsys_trignosdk_client::delsys_trignosdk_client`.

## Usage

1. On the Windows computer, start the [Trigno Control Utility](https://delsys.com/downloads/USERSGUIDE/emgworks/default.htm?turl=HTMLDocuments%2Ftrignocontrolutility.htm), and let it through the firewall: ports 50040, 50043 and 50044. In `Configure`, the tab `Digital Output` must have `Enable Digital Output` on. It also shows the addresses of the computer: take the one of the network that both computers share.
2. Switch the sensors on. The base finds each paired sensor by itself. If one was never paired to this base, [pair it once](#pairing).
3. See what the base has, with the address of the Windows computer:

```bash
./build/delsys_trignosdk_monitor 192.168.1.10
```

4. Print the data of the sensors at the places 1 and 2, until Ctrl-C:

```bash
./build/delsys_trignosdk_monitor 192.168.1.10 1 2
```

For your own program, start from [examples/delsys_trignosdk_monitor.cpp](examples/delsys_trignosdk_monitor.cpp). Every call is explained in [client.hpp](include/delsys_trignosdk_client/client.hpp), every setting and every value in [types.hpp](include/delsys_trignosdk_client/types.hpp). What is rarely changed is a constant at the top of the file that uses it: the gains of VQF are in [vqf_filter.cpp](src/filters/vqf_filter.cpp).

### Modes

The mode of a sensor says what it measures, and how fast. The library takes every mode of the [manual](https://delsys.com/downloads/USERSGUIDE/MAN-025-3-5-Trigno-SDK.pdf) (section 7): it asks the base what the mode sends. These are the modes of the Avanti:

| Mode | EMG | Inertial sensor | Places |
|---|---|---|---|
| 40 | 2148 Hz | none | 1 |
| 42 to 45 | 1926 Hz | accelerometer, 74 Hz | 1 |
| 46 to 49 | 1926 Hz | gyroscope, 74 Hz | 1 |
| 50 to 65; **64** is ±8 g, ±2000 deg/s | 1259 Hz | accelerometer and gyroscope, 148 Hz | 1 |
| 8 to 23 | 1111 Hz | the same, and a magnetometer | 1 |
| 39, 66, 67 | 1111, 1778, 1482 Hz | orientation of the sensor itself, 74 Hz | 1 |
| 68 to 83 | only its RMS, 148 Hz | accelerometer and gyroscope, 296 Hz | 1 |
| 84 | 4370 Hz | none | 2 |
| 86 to 133 | 1259 Hz | accelerometer up to 963 Hz, gyroscope up to 741 Hz | 2 |
| 153 to 168 | 4000 Hz | accelerometer and gyroscope, 74 Hz | 2 |
| 134, 169, 170 | 2370, 4000, 3704 Hz | orientation of the sensor itself | 2 |

- **EMG:** it is raw, but the sensor always filters it: 20 to 450 Hz, or 10 to 850 Hz with `bandwidth`.
- **Different modes together:** the base sends all EMG at the rate of the fastest sensor, and all inertial data too.
- **Fixed rates:** with `backwards_compatibility` the EMG comes at 2000 Hz, or at 1111 Hz without `upsampling`, and the inertial data at 148 Hz, whatever the modes. Older programs need it.
- **Orientation:** `filter` says who calculates it. `VQF` and `COMPLEMENTARY` need both the accelerometer and the gyroscope. `DEVICE` takes that of the sensor itself: it needs no calibration, but some time after the start until the heading is steady, and the mode gives no acceleration and no angular velocity.
- **After a mode with an orientation** the gyroscope has a large offset until the next connection: `calibrate` takes it off.
- **Two places:** the sensor also takes the place 4 further on, so it must be at one of the places 1 to 12. Otherwise the base starts, but sends no EMG at all.

This library was only tested with the **Trigno Avanti**. The other sensors follow the manual, but were not tested.

### Pairing

**Pair each sensor only once, not before each use.** The base remembers it: from then on it finds the sensor by itself when it is on, always at the same place. Pairing again without need only mixes the places up. Write the number of its place on each sensor.

It is needed again only when a sensor is replaced or was paired to another base, when the frequency set of the base is changed, or after a new firmware ([Delsys, Sensor Pairing](https://delsys.com/downloads/USERSGUIDE/emgworks/HTMLDocuments/sensorpairing.htm)).

Pair it in the Trigno Control Utility, or from here. This pairs one to place 3:

```bash
./build/delsys_trignosdk_monitor 192.168.1.10 pair 3
```

Then hold the button of the sensor for 3 s. An Avanti has no button: touch a magnet with it, as the lock of the charging case.

### Axes and units

| Value | Unit | Axes |
|---|---|---|
| EMG | V | |
| Acceleration, with gravity | m/s² | sensor |
| Angular velocity | rad/s | sensor |
| Magnetic field | T | sensor |
| Orientation of the sensor | quaternion w, x, y, z | fixed frame, z up |

What the radio has lost is `NaN`. The axes of the sensors are drawn in the Trigno Wireless EMG System User Guide of Delsys.

> [!IMPORTANT]
> - **The time is that of the reception,** made regular with the rate of the radio. The base sends none. The delay of the radio, of Windows and of the network is not known, and is not in it. With `time_source` set to `ARRIVAL` it is the plain arrival.
> - **The heading is not known** without a magnetometer: it begins at 0, and drifts slowly.
> - **Nothing calibrates by itself.** Keep all sensors still for `calibrate`: it measures the offset of each gyroscope in 3 s, and the orientation begins again with heading 0. VQF also corrects up to 2 °/s by itself, but only for the orientation; the complementary filter corrects nothing.
> - **After some time without data the calibration of a sensor is lost,** as with a new connection: nobody knows how it has turned. The data goes on, `report()` says "not calibrated", and `calibrate` starts it again.
> - **You say what must work,** with `critical`: `all`, `none`, or the names of some sensors. Without them `connect` fails, and losing one later is an error. The rest is only a warning in `report()`.
> - **For the EMG alone** set `inertial` to `false`: then nothing asks for a calibration.
> - **Nothing connects again by itself.** The library says when the connection has ended, and [the example](examples/delsys_trignosdk_monitor.cpp) shows how to connect again. Then calibrate again.
> - **One program at a time** controls the base. Another one, as EMGworks, must be closed. After its data was on, the base needs some seconds until it is free again: `connect` waits for that.

### When something goes wrong

| What you see | What to do |
|---|---|
| the Trigno Control Utility does not open, or says that the driver is in use | close Xsens MVN and all other programs of Delsys. MVN also installs a USB driver that stops the utility: uninstall [that driver](https://base.xsens.com/s/article/EMG-Integration-in-MVN?language=en_US) (section 5.2) |
| there is no Trigno Control Utility at the address | compare the address, start the utility with `Enable Digital Output` on, and let it through the firewall of Windows |
| another program has the control of the base | close it, as EMGworks |
| a sensor is not paired, or not on | compare its number, switch it on, or [pair it](#pairing) |
| a sensor does not take its mode | not each type has each mode: see the [modes](#modes) |
| the base has started, but no data arrives | look if the utility shows data. A mode that takes two places works only at the [places 1 to 12](#modes) |
| no sensor sends anything any more | look if they are on, and if the base is plugged in |
| too little data arrives | bring the base nearer, and take a cable in place of Wi-Fi |

## Tests

The unit tests need no device: a small fake base simulates the behavior of a real one.

| Tests | Needs | What they check |
|---|---|---|
| Unit | nothing | answers of the base, places of the values, units, times and errors |
| Feature | a base | each feature, one by one |
| Performance | a base | rate, jitter, and the latency of each layer |

The unit tests:

```bash
make test
```

For the other two, lay the sensors flat and still on a table. After the address you can name the places, as `1 2`; without them all sensors that are on take part. The last three feature tests ask you to take a sensor away, to close the Trigno Control Utility, and to give a pulse to the start trigger. Without them: `--gtest_filter=-Interactive*`.

```bash
./build/feature_test 192.168.1.10
```

```bash
./build/performance_test 192.168.1.10 --seconds 60
```

It takes the default mode of the library, or another one with `--mode 40`.

The performance test prints its results, and saves them with all values in `performance_results/`. A failed limit is not always a fault of the software: the distance to the base, the network or a busy computer can cause it too.

## Documentation

- **The Trigno SDK:** [page of Delsys](https://delsys.com/support/trigno-sdk/), and its [manual](https://delsys.com/downloads/USERSGUIDE/MAN-025-3-5-Trigno-SDK.pdf)
- **The Trigno Control Utility:** [guide of Delsys](https://delsys.com/downloads/USERSGUIDE/emgworks/default.htm?turl=HTMLDocuments%2Ftrignocontrolutility.htm), with the pairing and all settings
- **The code:** this writes `build/docs/html/index.html`

```bash
make docs
```

## Contributing

- Install the tools once, and the checks at each commit once in your clone:

```bash
sudo apt install make clang-format clang-tidy cppcheck pre-commit doxygen graphviz
```

```bash
pre-commit install
```

- `make format` corrects the format. `make check` runs everything quick: do it before a push.
- Only the unit tests run on GitHub. Before a pull request, run the feature and performance tests with a base.
- A new feature needs a test.

## Acknowledgements

- Daniel Laidig, for [VQF](https://github.com/dlaidig/vqf), the orientation filter used in this library ([license](third_party/vqf/LICENSE)). The method is described in D. Laidig and T. Seel, [VQF: Highly accurate IMU orientation estimation with bias estimation and magnetic disturbance rejection](https://doi.org/10.1016/j.inffus.2022.10.014), Information Fusion, 2023.
- Roberto G. Valenti, for the complementary filter of [imu_tools](https://github.com/CCNYRoboticsLab/imu_tools), also used in this library ([license](third_party/imu_tools/LICENSE)). The method is described in R. G. Valenti, I. Dryanovski and J. Xiao, [Keeping a Good Attitude: A Quaternion-Based Orientation Filter for IMUs and MARGs](https://doi.org/10.3390/s150819302), Sensors, 2015.

## License

MIT, see [LICENSE](LICENSE).

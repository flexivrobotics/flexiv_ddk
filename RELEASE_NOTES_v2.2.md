# v2.2

## COMPATIBILITY

- Flexiv software package **v3E.2** (for Flexiv Enlight series only). Robots on v3E.1 stay on DDK v2.1.
- DDK now ships as a single self-contained shared library (`.so` on Linux, `.dll` with its import `.lib` on Windows) instead of a static library. The C++ library no longer depends on `spdlog`, `zenohc` or `zenohcxx`, and the Python package no longer needs `spdlog` or `zenoh` to be installed alongside it.
- Linux: **x86_64** and **aarch64**.
- Windows: **x86_64**.
- Python: **3.10+**.

## ADD

- Add typed primitive states: `PrimitiveStates::names_and_values` now holds `FlexivDataTypes` values instead of strings.
- Add `FlexivDataTypes`, the variant of all data types exchanged with the robot: `int`, `bool`, `double`, `std::string`, `JPos`, `Coord`, `DJPos`, `DCoord`, `OCoord`, `Pose`, `std::array<int, N>`, `std::array<double, N>`, and `std::vector` of each of them.
- Add the data structs `JPos`, `DJPos`, `Coord`, `DCoord`, `OCoord` and `Pose`, each with a `str()` method. The Python package exposes them as `flexivddk.JPos`, `flexivddk.DJPos`, `flexivddk.Coord`, `flexivddk.DCoord`, `flexivddk.OCoord` and `flexivddk.Pose`.
- Add `PrimitiveStates::exe_count` to tell consecutive executions of the same primitive apart.
- Add `utility::FlexivTypes2Str()` to format a `FlexivDataTypes` value, and `utility::PrimitiveStateTrue()` to read a boolean primitive state.
- Add wrist pogo pin digital IO ports: `kIOPorts` raised from 20 to 24, ordered as 16 on the control box, then the M8 and pogo pin connectors of each wrist.

## CHANGE

Changes marked **[Breaking]** require code changes when upgrading from v2.1.

- Update Flexiv DDK to **v2.2.0**.
- **[Breaking]** `PlanInfo::velocity_scale` is now an `unsigned int` percentage in [0, 100] instead of a string.
- **[Breaking]** Boolean primitive states are read back as `bool` instead of the strings `"0"`/`"1"`, and every other primitive state is read back as its native type instead of a string.
- **[Breaking]** `digital_inputs()` and `digital_outputs()` return 24 ports instead of 20.
- **[Breaking]** The prebuilt C++ library is a shared library. Applications that copied or linked the static library directly need to ship `libflexiv_ddk.so` (or `flexiv_ddk.dll`) with the application; CMake users of `flexiv::flexiv_ddk` need no change beyond removing the `spdlog` and Zenoh lookups.
- The symbols of the embedded thirdparty libraries (Zenoh, spdlog, fmt, flexiv_base) are hidden, so an application that uses its own copy of any of them no longer conflicts with DDK at runtime.
- The C++ examples find and link `spdlog` themselves, since DDK no longer provides it.
- Update the primitive states and plan info examples to print typed primitive states, `exe_count` and the velocity scale percentage.
- Update the Zenoh middleware to v1.2.1 and the message definitions to the v2.2 protocol (`/states` and `/actions` topics).

## FIX

- Fix a data race in the robot states and robot actions subscribers, whose callback now receives the decoded message directly.
- Validate the primitive states, plan info, manipulability and joint group data returned by the robot, and throw `std::runtime_error` on a malformed reply instead of returning partial data.
- Retry a failed RPC request before reporting an error.

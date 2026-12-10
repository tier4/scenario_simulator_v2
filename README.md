# scenario_simulator_v2

> [!WARNING]
> **[DO NOT MERGE]** このブランチ（`feature/vehicle_model_tuner`）は、車両モデル同定ツール
> [vehicle_model_tuner](https://github.com/tier4/vehicle_model_tuner) が読み込む
> `libvehicle_model_wrapper.so` のビルド元を固定するためのものです。
>
> - 使うのは `simulation/simple_vehicle_models` だけです（同定用の拡張 C ABI と、
>   `DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE`・`DELAY_STEER_VEL` を C ABI に載せたものを含む）。
> - `develop` には追従させません。`develop` には `simple_vehicle_models` パッケージが無く、
>   tuner はこのブランチのコミットでビルド元を特定するためです。
> - `develop` 側（`simple_sensor_simulator`）のモデルとは `steer_bias` の置き方が違います。
>   ここではヨー角のオフセットとして扱います。

Scenario testing framework for Autoware.

[![BuildAndRun](https://github.com/tier4/scenario_simulator_v2/actions/workflows/BuildAndRun.yaml/badge.svg)](https://github.com/tier4/scenario_simulator_v2/actions/workflows/BuildAndRun.yaml)
[![Documentation](https://github.com/tier4/scenario_simulator_v2/actions/workflows/Documentation.yaml/badge.svg)](https://github.com/tier4/scenario_simulator_v2/actions/workflows/Documentation.yaml)
[![Documentation link check](https://github.com/tier4/scenario_simulator_v2/actions/workflows/DocumentationLinkCheck.yaml/badge.svg)](https://github.com/tier4/scenario_simulator_v2/actions/workflows/DocumentationLinkCheck.yaml)
[![Release](https://github.com/tier4/scenario_simulator_v2/actions/workflows/Release.yaml/badge.svg)](https://github.com/tier4/scenario_simulator_v2/actions/workflows/Release.yaml)
[![SpellCheck](https://github.com/tier4/scenario_simulator_v2/actions/workflows/SpellCheck.yaml/badge.svg)](https://github.com/tier4/scenario_simulator_v2/actions/workflows/SpellCheck.yaml)
[![Line lint](https://github.com/tier4/scenario_simulator_v2/actions/workflows/LineLint.yaml/badge.svg)](https://github.com/tier4/scenario_simulator_v2/actions/workflows/LineLint.yaml)

## Documentation

See [Documentation](https://tier4.github.io/scenario_simulator_v2-docs/)
See [C++ API Documentation](https://tier4.github.io/scenario_simulator_v2-api-docs/index.html)

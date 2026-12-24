# Sharpa Wave

`sharpa_wave.usdz` is repacked from the right-hand package used by the Gearbox Sharpa demo at `assets/machines/usd/sharpa_wave.usdz`. The two USD layers and all CAD meshes are byte-for-byte unchanged. Seven 16-bit PNGs are converted to 8-bit for the shared Gearbox viewport. To regenerate from the original, run `oslo make prepare-mars-sharpa` with FFmpeg, unzip and OpenUSD's `usdzip` available.

The [Sharpa Robotics model source](https://github.com/sharpa-robotics/sharpa-urdf-usd-xml) is licensed under Apache-2.0. The license and notice are included here. The Ares stage references that hand at one metre per unit, without resizing or replacing its mesh. The Ares wrist adapter, docking frames and pinch datum are authored separately in `../sharpa_tool.usda`.

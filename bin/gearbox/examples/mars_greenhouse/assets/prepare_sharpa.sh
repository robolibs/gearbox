#!/usr/bin/env bash
set -euo pipefail

root=$PWD
input="$root/assets/machines/usd/sharpa_wave.usdz"
output="$root/bin/gearbox/examples/mars_greenhouse/assets/sharpa/sharpa_wave.usdz"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

unzip -q "$input" -d "$work"
cd "$work"
textures=(
    T_Metal_N001:rgb24 T_Screw_BC001:rgb24 T_Screw_N001:rgb24 T_Screw_ORM001:rgb24
    Wireframe_blue:rgb24 WireframeBlur_basecolor:gray WireframeBlur_blue:rgba
)
for pair in "${textures[@]}"; do
    name="source/textures/${pair%:*}.png"
    ffmpeg -hide_banner -loglevel error -nostdin -i "$name" -frames:v 1 -pix_fmt "${pair#*:}" "$work/converted.png"
    mv "$work/converted.png" "$name"
done

"${USDZIP:-usdzip}" -r "$work/render.usdz" right_sharpa_wave.usda source
for part in right_sharpa_wave.usda source/right_hand_HB_HiRes.usd; do
    cmp <(unzip -p "$input" "$part") <(unzip -p "$work/render.usdz" "$part")
done
cp "$work/render.usdz" "$output.tmp"
mv "$output.tmp" "$output"

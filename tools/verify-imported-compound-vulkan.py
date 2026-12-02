#!/usr/bin/env python3
import argparse
import os
import re
import struct
import subprocess
from pathlib import Path


PROFILES = (
    "stl_convex_drop_v1",
    "stl_u_bracket_drop_v1",
    "stl_arch_passage_v1",
    "stl_faceted_boulder_roll_v1",
    "stl_offset_hammer_drop_v1",
    "stl_crescent_rocker_v1",
    "stl_stair_tumble_v1",
    "stl_key_slot_passage_v1",
)


def inspect_bmp(path: Path) -> tuple[int, int, int]:
    data = path.read_bytes()
    if len(data) < 54 or data[:2] != b"BM":
        raise SystemExit(f"invalid imported-compound capture: {path}")
    offset = struct.unpack_from("<I", data, 10)[0]
    width, height = struct.unpack_from("<ii", data, 18)
    bits_per_pixel = struct.unpack_from("<H", data, 28)[0]
    if width <= 0 or height == 0 or bits_per_pixel not in (24, 32):
        raise SystemExit(f"unsupported imported-compound capture: {path}")
    stride = ((width * bits_per_pixel + 31) // 32) * 4
    pixel_bytes = bits_per_pixel // 8
    colors: set[bytes] = set()
    for row in range(0, abs(height), max(1, abs(height) // 512)):
        for column in range(0, width, max(1, width // 512)):
            start = offset + row * stride + column * pixel_bytes
            colors.add(data[start : start + pixel_bytes])
    if len(colors) < 4:
        raise SystemExit(f"imported-compound capture lacks detail: {path}")
    return width, abs(height), len(colors)


def validation_environment(shader_root: Path) -> dict[str, str]:
    env = os.environ.copy()
    candidates = (
        Path("/opt/homebrew/opt/vulkan-validationlayers"),
        Path("/usr/local/opt/vulkan-validationlayers"),
    )
    prefix = next((p for p in candidates if
        (p / "lib/libVkLayer_khronos_validation.dylib").is_file()), None)
    if prefix is None:
        raise SystemExit("Khronos validation layer is unavailable on this Mac")
    env["NSUnbufferedIO"] = "YES"
    env["DYLD_LIBRARY_PATH"] = str(prefix / "lib")
    env["VK_LAYER_PATH"] = str(prefix / "share/vulkan/explicit_layer.d")
    env["BALL_BOUNCE_SIM_RENDER_BACKEND"] = "vulkan"
    env["BALL_BOUNCE_SIM_REQUIRE_VULKAN"] = "1"
    env["BALL_BOUNCE_SIM_REQUIRE_VK_VALIDATION"] = "1"
    env["BALL_BOUNCE_SIM_VULKAN_SHADER_ROOT"] = str(shader_root.resolve())
    return env


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--app", type=Path, required=True)
    parser.add_argument("--shader-root", type=Path, required=True)
    parser.add_argument("--capture-dir", type=Path, required=True)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--minimum-scale", type=float, default=1.0)
    args = parser.parse_args()
    args.capture_dir.mkdir(parents=True, exist_ok=True)
    args.log.parent.mkdir(parents=True, exist_ok=True)
    for profile in PROFILES:
        for stage in ("initial", "resized"):
            (args.capture_dir / f"{profile}-{stage}.bmp").unlink(missing_ok=True)

    env = validation_environment(args.shader_root)
    env["BALL_BOUNCE_SIM_IMPORTED_COMPOUND_CAPTURE_DIR"] = str(
        args.capture_dir.resolve())
    result = subprocess.run(
        [str(args.app.resolve()), "--imported-compound-vulkan-self-test"],
        env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    args.log.write_text(result.stdout or "")
    print(result.stdout or "", end="")
    if result.returncode:
        raise SystemExit(f"imported-compound Vulkan self-test exited {result.returncode}")
    if "[vk_runtime validation]" in (result.stdout or ""):
        raise SystemExit("Vulkan validation diagnostics were emitted")

    for profile in PROFILES:
        for stage in ("initial", "resized"):
            if f"stage={profile}_{stage} status=pass" not in (result.stdout or ""):
                raise SystemExit(f"missing runtime receipt: {profile}_{stage}")
        receipt = re.search(
            rf"BALL_BOUNCE_SIM_IMPORTED_COMPOUND_VULKAN schema=1 status=pass "
            rf"profile={re.escape(profile)} .* scale=([0-9.]+)",
            result.stdout or "")
        if not receipt or float(receipt.group(1)) < args.minimum_scale:
            raise SystemExit(f"missing or low-scale Vulkan receipt: {profile}")
        initial = inspect_bmp(args.capture_dir / f"{profile}-initial.bmp")
        resized = inspect_bmp(args.capture_dir / f"{profile}-resized.bmp")
        if initial[:2] == resized[:2]:
            raise SystemExit(f"capture dimensions did not change: {profile}")
        print(f"Ball Bounce {profile}: initial={initial} resized={resized}")

    fallback_env = env.copy()
    fallback_env.pop("BALL_BOUNCE_SIM_REQUIRE_VULKAN", None)
    fallback_env.pop("BALL_BOUNCE_SIM_REQUIRE_VK_VALIDATION", None)
    fallback_env["BALL_BOUNCE_SIM_RENDER_BACKEND"] = "sdl"
    fallback_env["VK_ICD_FILENAMES"] = "/private/tmp/codework-nonexistent-vulkan-icd.json"
    fallback = subprocess.run(
        [str(args.app.resolve()), "--imported-compound-sdl-fallback-self-test"],
        env=fallback_env, text=True, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT)
    print(fallback.stdout or "", end="")
    if fallback.returncode:
        raise SystemExit("imported-compound SDL fallback self-test failed")
    for profile in PROFILES:
        receipt = ("BALL_BOUNCE_SIM_IMPORTED_COMPOUND_SDL_FALLBACK "
                   f"schema=1 status=pass profile={profile}")
        if receipt not in (fallback.stdout or ""):
            raise SystemExit(f"missing SDL fallback receipt: {profile}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

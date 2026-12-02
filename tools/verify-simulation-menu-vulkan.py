#!/usr/bin/env python3
import argparse
import os
import re
import struct
import subprocess
from pathlib import Path


def inspect_bmp(path: Path) -> tuple[int, int, int]:
    data = path.read_bytes()
    if len(data) < 54 or data[:2] != b"BM":
        raise SystemExit(f"invalid simulation-menu capture: {path}")
    offset = struct.unpack_from("<I", data, 10)[0]
    width, height = struct.unpack_from("<ii", data, 18)
    bits_per_pixel = struct.unpack_from("<H", data, 28)[0]
    if width <= 0 or height == 0 or bits_per_pixel not in (24, 32):
        raise SystemExit(f"unsupported simulation-menu capture: {path}")
    stride = ((width * bits_per_pixel + 31) // 32) * 4
    pixel_bytes = bits_per_pixel // 8
    colors: set[bytes] = set()
    for row in range(0, abs(height), max(1, abs(height) // 96)):
        for column in range(0, width, max(1, width // 96)):
            start = offset + row * stride + column * pixel_bytes
            colors.add(data[start : start + pixel_bytes])
    if len(colors) < 12:
        raise SystemExit(f"simulation-menu capture lacks UI detail: {path}")
    return width, abs(height), len(colors)


def validation_environment(shader_root: Path) -> dict[str, str]:
    env = os.environ.copy()
    candidates = [
        Path("/opt/homebrew/opt/vulkan-validationlayers"),
        Path("/usr/local/opt/vulkan-validationlayers"),
    ]
    prefix = next(
        (
            candidate
            for candidate in candidates
            if (candidate / "lib/libVkLayer_khronos_validation.dylib").is_file()
        ),
        None,
    )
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
    parser.add_argument("--initial-capture", type=Path, required=True)
    parser.add_argument("--resized-capture", type=Path, required=True)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--minimum-scale", type=float, default=1.0)
    args = parser.parse_args()
    for capture in (args.initial_capture, args.resized_capture):
        capture.unlink(missing_ok=True)
        capture.parent.mkdir(parents=True, exist_ok=True)
    args.log.parent.mkdir(parents=True, exist_ok=True)
    env = validation_environment(args.shader_root)
    env["BALL_BOUNCE_SIM_MENU_INITIAL_CAPTURE"] = str(
        args.initial_capture.resolve()
    )
    env["BALL_BOUNCE_SIM_MENU_RESIZED_CAPTURE"] = str(
        args.resized_capture.resolve()
    )
    result = subprocess.run(
        [str(args.app.resolve()), "--simulation-menu-vulkan-self-test"],
        env=env,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    args.log.write_text(result.stdout or "")
    print(result.stdout or "", end="")
    if result.returncode:
        raise SystemExit(f"simulation-menu Vulkan self-test exited {result.returncode}")
    if "[vk_runtime validation]" in (result.stdout or ""):
        raise SystemExit("Vulkan validation diagnostics were emitted")
    stages = re.findall(
        r"BALL_BOUNCE_SIM_VULKAN_RUNTIME schema=1 "
        r"stage=(menu_initial|menu_resized) status=pass runtime=0\.6\.0 .* "
        r"validation_requested=1 validation_enabled=1 warnings=0 errors=0 "
        r"handles=shared",
        result.stdout or "",
    )
    if stages != ["menu_initial", "menu_resized"]:
        raise SystemExit(f"incomplete simulation-menu runtime receipts: {stages}")
    receipt = re.search(
        r"BALL_BOUNCE_SIM_MENU_VULKAN schema=1 status=pass .* input_probe=pass .* "
        r"initial_scale=([0-9.]+) resized_scale=([0-9.]+)",
        result.stdout or "",
    )
    if not receipt:
        raise SystemExit("simulation-menu completion receipt is missing")
    if min(float(receipt.group(1)), float(receipt.group(2))) < args.minimum_scale:
        raise SystemExit("simulation-menu drawable scale is below the required minimum")
    initial = inspect_bmp(args.initial_capture)
    resized = inspect_bmp(args.resized_capture)
    if initial[:2] == resized[:2]:
        raise SystemExit("simulation-menu capture dimensions did not change")
    fallback_env = env.copy()
    fallback_env.pop("BALL_BOUNCE_SIM_REQUIRE_VULKAN", None)
    fallback_env.pop("BALL_BOUNCE_SIM_REQUIRE_VK_VALIDATION", None)
    fallback_env["VK_ICD_FILENAMES"] = "/private/tmp/codework-nonexistent-vulkan-icd.json"
    fallback = subprocess.run(
        [str(args.app.resolve()), "--simulation-menu-sdl-fallback-self-test"],
        env=fallback_env,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    print(fallback.stdout or "", end="")
    if fallback.returncode or (
        "BALL_BOUNCE_SIM_MENU_SDL_FALLBACK schema=1 status=pass "
        "window=recreated backend=sdl canvas=direct lifecycle=menu"
        not in (fallback.stdout or "")
    ):
        raise SystemExit("simulation-menu automatic SDL fallback proof failed")
    print(
        "Ball Bounce simulation-menu Vulkan captures: "
        f"initial={initial[0]}x{initial[1]} colors={initial[2]} "
        f"resized={resized[0]}x{resized[1]} colors={resized[2]}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

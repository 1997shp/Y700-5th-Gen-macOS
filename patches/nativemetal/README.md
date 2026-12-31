# Baldur NativeMetal (`NMAdrenoMetal.bundle`) Patch Series

This directory carries the Baldur/TB323FU-specific patch overlay applied on top of
`mzakamin-hub/iceland-gpu-userland` (`45cb1b60c3`, patches `0001`–`0214`, including wide colour,
sandboxed shader cache, per-draw CPU reduction, parallel shader compile, and 32-lane virtual
compute SIMD-groups) and `UniXNU/NativeMetal` (`e6fc48081f8c`) + Mesa (`1b7dfc3d56f4`).

## Included Patches

All patches below are ported from [`juniorWee/y700-gen5-macos`](https://github.com/juniorWee/y700-gen5-macos)
(BSD-2-Clause-Patent, with upstream credits preserved in patch headers):

| Patch | Purpose |
| --- | --- |
| `0002-lost-fence.patch` | Return `NM_V2_ERR_HANG (-13)` on `kIOReturnAborted` fences dropped during GPU recovery so only the hung command buffer fails |
| `0003-windowserver-texture-pool.patch` | Raise WindowServer owned texture pool to 128 MiB with longer idle TTL (empties immediately under memory pressure; opt-out: `nm-ws-pool=0`) |
| `0004-core-image-kernel-headers.patch` | Forward `MTLCompileOptions.additionalCompilerArguments` and `-I/System/Library/Frameworks/CoreImage.framework/Versions/A/Headers` inside `NMAdrenoMetal` (fixes Preview.app, Photo Booth, and CoreImage filters globally) |
| `0005-opengl-mipmaps.patch` | Return `NO` from `canGenerateMipmapLevels` (matching Apple's driver) to fix macOS 27 `glGenerateMipmap` `abort()` crash |
| `0006-windowserver-triple-buffering.patch` | Enable `CA_FORCE_TRIPLE_BUFFERED_LATENCY` for WindowServer to smooth 165 Hz frame pacing (`notifyutil -s org.baldur.triple 2 -p org.baldur.triple` to toggle) |
| `0007-opengl-depth-once.patch` | Set bit 10 of GLIR vertex plugin options so OpenGL depth `[-1, 1] -> [0, 1]` is converted once instead of twice |
| `0008-hdr-movie-formats.patch` | Support Apple private 2-plane 4:2:0 HDR formats `540` (8-bit) and `543` (10-bit) with Cr/Y/Cb swizzle (from `olivezane/UniXNU-caihong ef9ea1e`, fixes black HDR videos) |
| `0009-no-binning-variant.patch` + `mesa/0023-ir3-option-no-binning-variant.patch` | Skip compiling unused vertex shader binning variants in Mesa `ir3` (cuts vertex shader compile time ~2× with byte-identical main shaders) |
| `0015-wait-for-the-gpu-before-a-surface-is-read.patch` | **`ReadWait.h`** (enabled by default; opt-out: `nm-read=0` or `NATIVE_METAL_DISABLE_READ_WAIT=1`): wait for GPU completion on IOSurface-writing command buffers in `waitUntilScheduled` before CPU `IOSurfaceLock` readback — fixes Safari 2D Canvas, CoreGraphics, and Electron/Chromium/QQ surface readback corruption |
| `0020-read-legacy-stores-and-debug-locations.patch` | Support LLVM `FN_INST_STORE_OLD (24)` typed-pointer stores and skip debug location records `(35)` in `air-to-nir` (`UniXNU/NativeMetal#161`, fixes DaVinci Resolve & legacy Metal shaders) |

## Reproducible Build

- **GitHub Actions (recommended, free `macos-26` runner)**: trigger `.github/workflows/build-nativemetal.yml` via `workflow_dispatch` and download the `NMAdrenoMetal-bundle` artifact.
- **Local Apple Silicon Mac**: run `bash tools/build-nativemetal.sh`.

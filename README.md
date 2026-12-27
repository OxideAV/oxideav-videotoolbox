# oxideav-videotoolbox

[![CI](https://github.com/OxideAV/oxideav-videotoolbox/actions/workflows/ci.yml/badge.svg)](https://github.com/OxideAV/oxideav-videotoolbox/actions/workflows/ci.yml) [![crates.io](https://img.shields.io/crates/v/oxideav-videotoolbox.svg)](https://crates.io/crates/oxideav-videotoolbox) [![docs.rs](https://docs.rs/oxideav-videotoolbox/badge.svg)](https://docs.rs/oxideav-videotoolbox) [![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Apple-platform (macOS + iOS) VideoToolbox hardware decode/encode bridge for the [oxideav](https://github.com/OxideAV/oxideav) framework.

## Why a bridge crate?

Apple's [VideoToolbox](https://developer.apple.com/documentation/videotoolbox) exposes the dedicated media engine on Apple Silicon (and the equivalent IP on Intel Macs). For codecs the chip supports natively this is **5-50× faster** than software decoding and orders of magnitude more energy-efficient.

This crate is a **thin runtime-loaded bridge** — no compile-time link dependency on VideoToolbox, no Objective-C / Swift. The framework is opened via [`dlsym`](https://crates.io/crates/dlsym) on first use.

## Fallback behaviour

Two distinct failure paths fall back automatically to the pure-Rust codec:

1. **Load failure** — older OS, missing framework, sandboxed environment without VT entitlements. `register()` logs and returns without registering, so the SW codec is the only candidate at dispatch. On macOS this surfaces if `dlsym::Library::open("/System/Library/Frameworks/...")` cannot map the framework; on iOS the system dyld has link-loaded the four frameworks at process start, so the only path that fires this branch is a `Library::this()` failure (effectively impossible for a running process — Apple's runtime always provides the frameworks on every supported iOS version).
2. **Init failure** — `VTDecompressionSessionCreate` / `VTCompressionSessionCreate` returns a non-zero `OSStatus` for the requested parameters. Common triggers: stream above the device's max resolution, hardware encoder slot already busy (concurrent-session cap), unsupported pixel format, codec profile the device doesn't accelerate. The factory returns `Err`; `oxideav_pipeline::make_decoder_with` / `make_encoder_with` (the selection layer the pipeline and CLI use) retries the next-priority impl (typically the SW one). On iOS this also catches the platform-specific gaps Apple documents — e.g. AV1 encode requires A17+, ProRes encode requires iPhone 13 Pro+, some `kVTCompressionPropertyKey_*` keys are macOS-only and return `kVTPropertyNotSupportedErr` (treated as non-fatal by the property-write helper).

## Error taxonomy

Every non-zero `OSStatus` is rendered with its symbolic header name —
e.g. `VTDecompressionSessionCreate: OSStatus -12906
(kVTCouldNotFindVideoDecoderErr)` — via `sys::describe_os_status`, which
covers the error enums of `VideoToolbox/VTErrors.h`, CoreMedia's
`CMBlockBuffer.h` / `CMFormatDescription.h` /
`CMFormatDescriptionBridge.h` / `CMSampleBuffer.h`, and CoreVideo's
`CVReturn.h`. Statuses are classified onto the typed core
error surface:

* `Error::Unsupported` — the "not available on this host" family
  (`kVTCouldNotFindVideo{De,En}coderErr`,
  `kVTVideo{De,En}coderNotAvailableNowErr`,
  `kVTVideoDecoderUnsupportedDataFormatErr`,
  `kVTPropertyNotSupportedErr`, `kVTPixelTransferNotSupportedErr`,
  needs-Rosetta, …) — the registry retries the pure-Rust impl.
* `Error::InvalidData` — `kVTParameterErr`, `kVTVideoDecoderBadDataErr`.
* `Error::ResourceExhausted` — allocation failures
  (`kVTAllocationFailedErr`, the CoreMedia buffer / description
  allocation statuses).
* `Error::Other` — what is left: encoder malfunctions and codes no
  bound header names.

Decoders never report a stream-driven failure as `Error::Other`; each
stage has its own rule:

| Stage | `InvalidData` | `Unsupported` |
|-------|---------------|---------------|
| H.264 / HEVC parameter sets, before the OS is called | an SPS `oxideav-bitstream` finds truncated or out of range | — (a set using a tool the parser does not model is passed on) |
| Format description (`CMVideoFormatDescriptionCreate*`) | `kCMFormatDescription{,Bridge}Error_Invalid*` — for H.264 / HEVC only `Unsupported`, since the sets already passed the syntax check | every other status |
| Session creation (`VTDecompressionSessionCreate`) | `kVTParameterErr`, `kVTVideoDecoderBadDataErr` | every other status |
| Decode call and output callback | `kVTVideoDecoderBadDataErr`, `kVTVideoDecoderReferenceMissingErr` | the host family above, plus the decoder giving up (`kVTVideoDecoderMalfunctionErr`, `kVTSessionMalfunctionErr`, `kVTInvalidSessionErr`, `kVTVideoDecoderUnknownErr`, …) |

With a configuration record in `CodecParameters::extradata` (`avcC` /
`hvcC` / Annex-B sets) all of the first three stages run inside the
decoder factory, so a refusal is a construction error — the point where
`oxideav_pipeline::make_decoder_with` moves on to the next
implementation. Sets that only arrive in the stream are judged on the
packet that carries them.

Errors reported by VT's output callbacks surface once — at the end of
the `send_packet` / `send_frame` that caused them, at `flush`, or from
`receive_frame` — and are then cleared: one corrupt access unit does
not latch the session into a permanent error state, and a single still
VideoToolbox cannot decode is an error rather than zero frames.

A session the system takes away (`kVTInvalidSessionErr`,
`kVTVideoDecoderMalfunctionErr`, `kVTVideoDecoderRemovedErr`,
`kVTSessionMalfunctionErr` — sleep, a decoder service restart) is
replaced. Decoding resumes at the next picture that can start a stream,
silently when that is the picture that failed, otherwise after one error.

## Timestamps & packet metadata

* **Decoded frames carry their PTS.** Each submitted access unit rides
  a sequence stamp through the by-value `CMTime` of the
  decompression-output callback (seven-parameter prototype in
  `VTDecompressionSession.h`); the bridge matches the decoded picture
  back to its packet, so `VideoFrame::pts` is the caller's own
  timestamp (`None` for packets that carried none) and frames come out
  in **display order** (see "Output order" below).
* **Encoder packets carry stream metadata**: `flags.keyframe` (from the
  access unit's VCL NAL types for H.264/HEVC — IDR / IDR_W_RADL /
  IDR_N_LP / CRA — and unconditionally for the intra-only MJPEG /
  ProRes), `dts` mirroring `pts` (frame reordering is disabled at
  session-create time), and `duration` derived from
  `options["expected_frame_rate"]` / `params.frame_rate`.

## Hardware policy knob

`options["hardware"]` builds the session-specification dictionary for
**all four encoders and all nine decoders**:

| Value | Specification | Behaviour |
|-------|---------------|-----------|
| `require` / `required` | `kVT*Specification_RequireHardwareAccelerated*` = true | Hardware only; session creation fails when the media engine is absent / the format isn't hardware-supported / the hardware slot is busy — no silent software fallback. The header documents `kVTCouldNotFindVideo{De,En}coderErr` (→ typed `Error::Unsupported`); virtualized hosts have been observed returning `kVTInvalidSessionErr` (→ `Error::Other`). |
| `enable` / `allow` | `kVT*Specification_EnableHardwareAccelerated*` = true | Prefer hardware, allow VT fallback (VT's documented default, stated explicitly). |
| `disable` / `software` / `sw` | the Enable key = false | Force VT's internal software codec (distinct from the registry's pure-Rust fallback). |

Absent / unrecognised values keep VT's default policy (no specification
dictionary).

Pipelines that **require** hardware (e.g. real-time low-latency capture where the SW path can't keep up) can opt out of the SW fallback by setting `CodecPreferences { require_hardware: true, .. }` — the registry will then surface the `OSStatus` error instead of degrading silently.

## Platform gating

The whole crate is `#![cfg(any(target_os = "macos", target_os = "ios"))]`. On Linux / Windows it compiles to an empty rlib; the umbrella `oxideav` crate gates the `register` call behind the same cfg.

Symbol-loading shape differs by platform:

* **macOS** — `dlsym::Library::open("/System/Library/Frameworks/<Name>.framework/<Name>")` opens each of VideoToolbox / CoreVideo / CoreMedia / CoreFoundation via `dlopen` at first use. **No compile-time link dependency.**
* **iOS** — the four Apple system frameworks are link-loaded at process start by the system dyld via `build.rs` (`cargo:rustc-link-lib=framework=VideoToolbox` etc.). At runtime `dlsym::Library::this()` returns the host process's `RTLD_DEFAULT` handle and every framework symbol resolves via `dlsym` against the dyld shared cache.

The vtable assembly code and every call site are identical across the two branches — the only difference is the `sys::open()` helper.

## iOS targets

* `aarch64-apple-ios` — iOS device builds (iPhone, iPad)
* `aarch64-apple-ios-sim` — Apple Silicon iOS simulator
* `x86_64-apple-ios-sim` — Intel-Mac iOS simulator (legacy host)

The crate's `cargo check` is exercised against all three in CI. Live `cargo test` on iOS would need an iOS simulator runner; the current integration suite drives a black-box validator binary, which isn't shipped in the iOS sim — live iOS testing is a follow-up. macOS tests cover the shared crate body, which is symmetric on the two platforms above the symbol-loading layer.

## Priority

Hardware factories register with `CodecCapabilities::with_priority(10)` — **lower numbers win at resolution time**, so on macOS hardware paths are preferred over the pure-Rust impls (which sit at priority 100+).

The codec ids are the ones the demuxers and the pure-Rust crates use (`h265` for HEVC, `mpeg4video` for MPEG-4 Part 2): an implementation is only found under the id of the stream, and the fallback only works between implementations of the same id. HEVC also answers to `hevc`.

## Opt-out

Users who want to force the pure-Rust path globally can pass `--no-hwaccel` to the `oxideav` CLI; this sets `CodecPreferences { no_hardware: true }`, which the pipeline forwards to `oxideav_pipeline::make_decoder_with` / `make_encoder_with` so HW factories are skipped at dispatch time. The runtime context still registers VT — `oxideav list` shows the `*_videotoolbox` rows regardless of the flag — only resolution is biased.

## Coverage roadmap

| Codec        | Decode (M-series) | Encode (M-series) | Status                  |
|--------------|-------------------|-------------------|-------------------------|
| H.264        | hardware          | hardware          | wired (≈ 51 dB PSNR_Y)  |
| HEVC         | hardware          | hardware          | wired (≈ 54 dB PSNR_Y)  |
| ProRes       | hardware          | hardware          | wired (≈ 52 dB PSNR_Y)  |
| JPEG (MJPEG) | hardware (4:2:0 + grey scans; others fall back) | hardware | wired (58–73 dB vs the pure-Rust decode) |
| MPEG-2       | hardware          | — (no VT encoder) | wired (≈ 61 dB PSNR_Y, decode-only) |
| VP9          | hardware, after the supplemental-decoder request (macOS 11+) | — (no VT encoder) | wired (decode-only, `vpcC` extension atom; bit-exact on the vendored streams) |
| MPEG-4 Pt 2  | hardware          | — (no VT encoder) | wired (decode-only, no B-VOPs, VOL→ESDS extension atoms, ≈ 72 dB PSNR_Y) |
| AV1          | hardware (M3+) / VT-internal SW elsewhere | hardware (M3+) | decode wired (av1C extension-atom); encode roadmap |
| VVC (H.266)  | hardware (M3+, macOS 26+) / VT-internal SW elsewhere | — (no VT VVC compression session yet) | decode wired (H.264 / HEVC path + vvcC extension-atom) |

## Supplemental decoders (VP9, AV1)

VideoToolbox keeps some decoders out of a process until it asks for
them. `VideoToolbox/VTUtilities.h` declares the request:

```c
void VTRegisterSupplementalVideoDecoderIfAvailable( CMVideoCodecType codecType )
    API_AVAILABLE(macos(11.0), ios(26.2), tvos(26.2), visionos(26.2)) API_UNAVAILABLE(watchos);
```

> This call will register a video decoder for the provided
> CMVideoCodecType if such a decoder is present on the system but not
> registered by default.

The bridge makes that request for `'vp09'` and `'av01'`:

* **lazily, once per process and codec type** — before the first
  decoder session for that type is created and before
  `hardware_decode_supported` probes it, never at library load or in
  `register()`;
* **optionally** — the symbol is looked up at run time; on systems
  that do not export it (macOS before 11.0, iOS-family systems before
  26.2) nothing is called and nothing fails, sessions are created as
  before;
* for no other codec type.

`oxideav_videotoolbox::hardware_decode_supported(codec_type)` wraps
`VTIsHardwareDecodeSupported` (`VTDecompressionSession.h`) behind the
same request, so a capability probe and a session see the same
decoders.

Measured on an Apple M5 Max, macOS 26.6: VP9 reports *not supported*
before the request and *supported* after it, and session creation goes
from `kVTCouldNotFindVideoDecoderErr` to a working (also
hardware-required) session — 1080p at about 450–500 frames/s through
the bridge. AV1 is already offered without the request on that
machine; the request changes nothing there.

## Encoder knobs

Encoders accept four optional knobs threaded through `CodecParameters`:

| Knob | Source | Applies to | VT property |
|------|--------|------------|-------------|
| Target bit-rate (bps) | `params.bit_rate: Option<u64>` | H.264, HEVC, MJPEG | `kVTCompressionPropertyKey_AverageBitRate` (CFNumber-i32, saturating-clamped to `i32::MAX`) |
| Quality (0.0..1.0) | `params.options["quality"]` | MJPEG (primary), H.264 / HEVC / ProRes (hint) | `kVTCompressionPropertyKey_Quality` (CFNumber-Float32) |
| Profile / level | `params.options["profile"]` | H.264 (auto-level: `baseline` / `main` / `high` / `extended` / `constrained_baseline` / `constrained_high`; explicit level: `baseline_{1_3,3_0..5_2}` / `main_{3_0..5_2}` / `high_{3_0..5_2}` / `extended_5_0`; canonical `H264_*` pass-through); HEVC (`main` / `main10` / `main4_2_2_10` / `main42210`; canonical `HEVC_*` pass-through) | `kVTCompressionPropertyKey_ProfileLevel` (CFString) |
| ProRes flavour | `params.tag = Some(CodecTag::fourcc(b"..."))` | ProRes encoder | `kCMVideoCodecType_AppleProRes*` (one of `apco` / `apcs` / `apcn` / `apch` / `ap4h` / `ap4x`) |
| Max keyframe interval (frames) | `params.options["keyframe_interval"]` (non-negative integer; 0 = no forced cadence) | H.264, HEVC (intra-only MJPEG / ProRes silently ignore) | `kVTCompressionPropertyKey_MaxKeyFrameInterval` (CFNumber-i32, clamped to `i32::MAX`) |
| Max keyframe interval (seconds) | `params.options["keyframe_interval_duration"]` (finite non-negative; 0 = no forced cadence) | H.264, HEVC (intra-only MJPEG / ProRes silently ignore) | `kVTCompressionPropertyKey_MaxKeyFrameIntervalDuration` (CFNumber-Float64) |
| Expected frame rate (fps) | `params.options["expected_frame_rate"]` (finite-positive Float64); fall-back: `params.frame_rate` reduced via `Rational::as_f64()` | H.264, HEVC, MJPEG (ProRes ignores; fixed-CBR) | `kVTCompressionPropertyKey_ExpectedFrameRate` (CFNumber-Float64) |
| Data-rate hard cap | `params.options["data_rate_limits"]` (`bytes:seconds[,bytes:seconds]`, 1–2 segments) | H.264, HEVC, MJPEG (ProRes ignores; fixed-CBR) | `kVTCompressionPropertyKey_DataRateLimits` (CFArray\<CFNumber\>, alternating `[bytes, seconds, ...]`) |
| Constant bit-rate (bps, macOS 13+) | `params.options["constant_bit_rate"]` (non-negative integer; clamped to `i32::MAX`) | H.264, HEVC, MJPEG (ProRes ignores; fixed-CBR). Mutually exclusive with `bit_rate` (`AverageBitRate`) + `data_rate_limits` per SDK header. | `kVTCompressionPropertyKey_ConstantBitRate` (CFNumber bits/second) |
| Hardware policy | `params.options["hardware"]` (`require` / `enable` / `disable`) | every encoder **and** decoder (session-specification, not a property) | `kVT{VideoEncoder,VideoDecoder}Specification_{Require,Enable}HardwareAccelerated*` (CFBoolean) |

All knobs are optional; absent / out-of-range values keep the previous defaults (H.264 Baseline_AutoLevel, HEVC Main_AutoLevel, ProRes 422, no explicit bit-rate or quality, VT-default keyframe cadence, no data rate limits, default rate-control mode). VT silently ignores properties it doesn't support for a given codec, so `bit_rate` on ProRes is a no-op (ProRes is fixed-CBR per profile), `MaxKeyFrameInterval*` on MJPEG / ProRes is a no-op (both are intra-only), and `constant_bit_rate` on pre-macOS-13 hosts or encoders without CBR support returns `kVTPropertyNotSupportedErr` (treated as non-fatal) — round-trip still succeeds in every case.

The three rate-control knobs (`AverageBitRate` soft long-term target,
`DataRateLimits` hard short-window cap composable up to two segments,
and the legacy fixed-CBR `ConstantBitRate` mode), the cadence knobs
(`MaxKeyFrameInterval` / `MaxKeyFrameIntervalDuration` /
`ExpectedFrameRate`), the quality knob, and the full H.264 / HEVC
profile-level alias map are wired through both encoder paths (`encoder.rs`
H.264 / HEVC and `blob.rs` MJPEG / ProRes), with shared option-parser
helpers so both paths have identical input semantics. Property keys are
those declared in the macOS SDK header
`VideoToolbox/VTCompressionProperties.h`.

### Encoder input

The encoders take 8-bit 4:2:0 frames (`Yuv420P`, `YuvJ420P`) and say so in
their registered capabilities, so a pipeline converts other layouts
first; asked for anything else they return `Unsupported`. Full-range
frames (`YuvJ420P`, or `color_signal` says so) are handed over as `420f`,
the others as `420v`.

### Output labels

A decoder's frames — and `Decoder::output_pixel_format()` — are
labelled with the layout it **actually produces**. The label is
negotiated once: the container's declared `CodecParameters::pixel_format`
when VideoToolbox can emit it, otherwise the codec's own layout (H.264 /
HEVC: the SPS's chroma format × bit depth; ProRes 422 flavours:
`Yuv422P10Le`; ProRes 4444 flavours: `Yuv444P16Le`; MPEG-2 / MPEG-4 /
VP9 / AV1 / VVC: `Yuv420P`; JPEG: read from the SOF). VideoToolbox is
asked for exactly that layout through `destinationImageBufferAttributes`
(the `pixbuf` module maps `PixelFormat` ⇄ `kCVPixelFormatType_*`: 8-bit
4:2:0 / 4:2:2 / 4:4:4 in both ranges, grey, 10-bit 4:2:0 / 4:2:2 /
4:4:4, 16-bit 4:2:2 / 4:4:4, BGRA; 4:1:1 and 4:4:0 are derived from a
4:4:4 request by a software chroma re-sampling) and the buffer is
converted into planar frames of that label. A declared layout
VideoToolbox has no pixel format for (12-bit planar, CMYK, RGB, alpha
planes, …) is refused at construction with a typed `Unsupported`, so the
registry falls back to the pure-Rust decoder instead of getting
mislabelled frames.

**JPEG** is the measured exception: the VideoToolbox JPEG decompressor
(hardware and its software path alike) decodes every source at 4:2:0 —
a 4:2:2 / 4:4:4 output request only adds a pixel-transfer upsample
(chroma ≈ 32 dB against the real samples, luma broken at odd sizes),
4:4:0 / 4:1:1 scans fail outright and CMYK is rejected. The decoder
therefore claims 4:2:0 and single-component scans only (`YuvJ420P` /
`Gray8`, 58–73 dB against the pure-Rust decode at every size down to
1×1) and returns `Unsupported` for everything else, which the pure-Rust
decoder decodes exactly.

The frames hold the sample values as coded: a full-range stream is
requested in the full-range flavour of the pixel format (`420f`, `xf20`,
…). `output_params().color_signal` reports the range and H.273 code points
the stream signals (H.264 / HEVC VUI, VP9 and AV1 headers).

### Known differences from the pure-Rust decoders

Measured on an M1 Max with macOS 27.2.1. What the video chip decodes
comes out bit-identical to the pure-Rust decoders: progressive H.264
(1080p and 4K, with B-pictures), 8-bit and 10-bit HEVC up to 4K, 8-bit
VP9.

What the chip refuses, VideoToolbox decodes in software of its own,
without saying so, and that software is not always exact:

* Interlaced H.264 (`frame_mbs_only_flag` 0). In streams that mix frame
  and field macroblocks (x264, MBAFF), 26 of 60 pictures of one clip
  differ, and up to 38 of 40 with weighted B-pictures, in few samples but
  by up to 236. AVFoundation alone gives the same pictures as this bridge.
  By default the bridge leaves the choice to VideoToolbox, as it does
  for every other stream. With `options["interlaced"]` set to `hardware`
  it asks for the chip or nothing for these streams, and answers
  `Error::Unsupported` when there is none, so that the exact pure-Rust
  decoder takes over (`options["hardware"]`, when set, wins).
* MPEG-2 and MPEG-4 Part 2. Every picture differs, by 0.2 on average and
  58 at most, mostly in the chroma planes; the pure-Rust MPEG-2 decoder
  stays within 3 of the reference. The bridge still offers both; use
  `--no-hwaccel` where exact pictures matter.

### Surface frames: the `CVPixelBuffer` instead of a copy

By default every decoder copies each picture out of VideoToolbox's
`CVPixelBuffer` into a planar `VideoFrame`. A consumer that can use the
buffer itself (a renderer binding it as a texture) asks for it when it
builds the decoder:

```rust,ignore
use oxideav_core::{Frame, SurfaceKind};
use oxideav_videotoolbox::{CV_PIXEL_BUFFER_SURFACE, PixelBufferSurface};

// Same kind, for a consumer that does not link this crate:
// SurfaceKind::new("cv-pixel-buffer")
let params = stream_params.with_accepted_surfaces([CV_PIXEL_BUFFER_SURFACE]);
let mut decoder = registry.first_decoder(&params)?;
// ...
match decoder.receive_frame()? {
    Frame::Surface(s) => {
        let cv_pixel_buffer = s.raw_handle();          // CVPixelBufferRef, borrowed
        let info = PixelBufferSurface::from_frame(&s);  // format, planes, IOSurface, colour
        let bytes = s.to_video_frame()?;                // or: the copy, on demand
    }
    Frame::Video(v) => { /* still possible: keep handling it */ }
    _ => {}
}
```

* **Opt-in only.** Without `CV_PIXEL_BUFFER_SURFACE` in
  `CodecParameters::accepted_surfaces` nothing changes: the same
  `Frame::Video` frames, the same session attributes. All decoders of
  the crate take the request (H.264, HEVC, VVC, JPEG, ProRes, MPEG-2,
  MPEG-4 Part 2, VP9, AV1).
* **Same stream either way.** Order, timestamps, `output_params` and
  `Frame::StreamParams` events are identical, and `to_video_frame()`
  goes through the conversion the copying path uses, so it returns the
  same bytes (`tests/surface_frames.rs` compares the two on this host's
  VideoToolbox for H.264, HEVC 8-bit and 10-bit, VP9, AV1, JPEG and
  ProRes, with the session required to be the hardware one where the
  chip takes the stream; MPEG-2, MPEG-4 Part 2 and VVC share the code
  but have no surface test).
* **The handle** is the `CVPixelBufferRef`, borrowed from the frame:
  valid while the frame or a clone lives; `CFRetain` it to keep it
  longer. The surface holds one reference and gives it back exactly once
  when its last clone is dropped; it may outlive the decoder.
* **For binding it:** `PixelBufferSurface` answers
  `pixel_format_type()` (the `kCVPixelFormatType_*` code: `'420v'` /
  `'420f'` for 8-bit 4:2:0, `'x420'` / `'xf20'` for 10-bit, …),
  `width()` / `height()`, `plane_count()` / `plane(i)` (width, height,
  bytes per row), `io_surface()` (the `IOSurfaceRef`), `pixel_format()`
  (the label of the read-back) and `color_signal()`. The buffer is in
  VideoToolbox's layout — bi-planar, 10-bit samples in the high bits —
  not the read-back's planar one. Sessions that hand out buffers are
  created with `kCVPixelBufferMetalCompatibilityKey`; the crate does no
  Metal work itself.
* **A held surface pins a decoder buffer** (`pinned_bytes()`: 12.4 MB
  for 4K 8-bit, 24.9 MB for 4K 10-bit, plus row padding). The session
  allocates a new buffer for every one it cannot recycle, so hold few
  and release them in step with presentation.

What the copy costs, from `cargo bench --bench surface_decode` on an
Apple-silicon Mac (streams made on the spot, hardware decode, per
picture, processor time of the whole process):

| stream | picture | copy (default) | surface | `to_video_frame()` alone |
|---|---|---|---|---|
| HEVC 8-bit 1920×1080 | 3.1 MB | 0.18 ms | 0.12 ms | 0.07 ms |
| H.264 8-bit 3840×2160 | 12.4 MB | 0.43 ms | 0.20 ms | 0.30 ms |
| HEVC 8-bit 3840×2160 | 12.4 MB | 0.31 ms | 0.08 ms | 0.22 ms |
| HEVC 10-bit 3840×2160 | 24.9 MB | 0.78 ms | 0.19 ms | 0.55 ms |

Wall-clock time per picture moves less (2.86 → 2.40 ms for 4K 10-bit),
because the default path copies on VideoToolbox's callback thread while
the chip is already decoding. The default path itself measures the same
before and after surfaces were added.

### Output description and mid-stream shape changes

Every decoder implements the core output-description contract:
`Decoder::output_params()` answers the picture size and label of the
frames, `output_params_generation()` moves when they change, and
`receive_frame` returns one `Frame::StreamParams` event (payload ==
`output_params()`) immediately before the first frame of a new shape —
never for the first shape, never for repeated identical headers, after
every queued picture of the old shape, and the same way across `flush`
drains and after `reset`. The shape is taken from the geometry
VideoToolbox actually delivered each picture in, so the event always
sits at the real boundary.

Before the first frame the description is a prediction: H.264 / HEVC
from the first SPS (the size after frame cropping / the conformance
window, read with `oxideav-bitstream`, and the negotiated label) —
available at construction with an `avcC` / `hvcC` record, else after
the first packet; the blob codecs from the container size, refined by
the first picture's own header.

A shape change re-creates the session where VideoToolbox needs it:

| Codec | Detected from | Re-negotiated |
|---|---|---|
| H.264 / HEVC / VVC | new SPS (any parameter-set change) | size, chroma format × bit depth (e.g. HEVC Main → Main 10) |
| JPEG | SOF of each image | size; `YuvJ420P` ⇄ `Gray8` when undeclared |
| MPEG-2 | sequence header (+ sequence extension) | size |
| AV1 | new sequence header OBU (`av1C` rebuilt) | size, bit depth, range |
| VP9 | key-frame uncompressed header (`vpcC` rebuilt) | size, bit depth, range |
| MPEG-4 Part 2 | new VOL (`esds` rebuilt) | record only — the session keeps the container size |
| ProRes | — | none |

MPEG-4 Part 2 and ProRes size switches are refused with an error (every
picture of the old shape still comes out first) rather than delivered
mislabelled: the bridge does not parse the VOL / ProRes frame-header
picture size.

### Output order

VideoToolbox returns pictures in decode order on the M-series media
engine (`kVTDecodeFrame_EnableTemporalProcessing` and the asynchronous
flag only defer the callbacks). The H.264 / HEVC / VVC decoders derive
every picture's order count from its slice or picture header (read by
`oxideav-bitstream`, which holds every parser the bridge uses: H.264
§8.2.1 for all three `pic_order_cnt_type`s, H.265 and H.266 §8.3.1) and
hold pictures in
a buffer sorted by order count, releasing them when the stream's reorder
depth is exceeded (H.264 VUI `max_num_reorder_frames`, else the level's
`MaxDpbFrames`; H.265 `sps_max_num_reorder_pics`; H.266
`dpb_max_num_reorder_pics`), when the container's
decode timeline (`dts < pts` seen; only for streams that do not state
their reorder depth) proves them due, at a new coded video
sequence, and in full at `flush`. An H.264 picture with
`memory_management_control_operation` 5 starts a sequence for this
purpose, like an IDR picture. RASL pictures
of the CRA picture decoding starts at are passed over (H.265 / H.266
§8.3.3). An HEVC sequence whose parameter sets carry a multilayer, 3D or
screen content coding extension is ordered and described like any
other (its general syntax and the head of each slice header are read);
whether its pictures decode is VideoToolbox's call.

MPEG-2 reference pictures wait for the next reference picture, so
B-pictures come out ahead of it.

JPEG, ProRes, VP9, AV1 and MPEG-4 Part 2, whose B-VOPs the system decoder
does not take, are delivered as decoded.

### Decoder framing details

H.264 / HEVC / VVC accept both framings: the `avcC` / `hvcC` / `vvcC`
configuration record (or Annex-B parameter sets) in `CodecParameters::extradata`
builds the session at construction. In-band parameter sets are filed by
id next to the others, in a store with one slot per id the standards
allow (a stream cannot make it grow); when they change, the session is
offered the new
description and re-created only if it does not accept it. HEVC layers
above the base one are left out. Each packet is read as length-prefixed (the
record's `lengthSizeMinusOne + 1`, 4 without a record) or Annex B —
a length prefix that spells a start code (`00 00 01 xx`) is resolved by
the record's length size. A length-prefixed sample cut short keeps the
NAL units that arrived whole. Packets holding several coded pictures are
split into access units on the H.264 §7.4.1.2.3 / H.265 §7.4.2.4.4
boundaries; a picture whose slice header cannot be read (no parameter
sets for it) still starts where the first syntax element of its slice
says so.

The crate has no bit reader, start code scanner or marker scanner of
its own: JPEG frame headers, MPEG-2 / MPEG-4 Part 2 picture splitting,
AV1 OBUs and `av1C`, VP9 headers and the NAL-unit codecs are all read
with `oxideav-bitstream`.

An H.264 frame coded as a field pair is two access units, in one packet
or two. The first field waits for the second and both go in one
`CMSampleBuffer`, which holds frames: one picture comes back, with the
time of the first field. A field whose other half never comes is
submitted alone, when the next picture or `flush` shows it.

Codecs without parameter sets (MJPEG `'jpeg'`, ProRes) share one
`blob.rs` `BlobDecoder` / `BlobEncoder` driver built on
`CMVideoFormatDescriptionCreate(width, height, codecType)`. ProRes
flavour is selected from `CodecParameters::tag` (one of `apco` / `apcs`
/ `apcn` / `apch` / `ap4h` / `ap4x`) on both the encode and the decode
side, defaulting to ProRes 422.

Codecs whose elementary stream is not pre-framed get an in-codec
`FrameSplit` framer that carves access units from the bitstream:

* `FrameSplit::Mpeg2Es` — splits MPEG-2 on the picture start code,
  attaching leading sequence / GOP / extension headers to the first
  picture. The two field pictures of a frame are put together again, as
  for H.264.
* `FrameSplit::Mpeg4PartTwoEs` — splits MPEG-4 Part 2 on VOP start
  codes (`00 00 01 B6`), attaching preceding VOS / VO / VOL / GOV /
  user-data headers to the first VOP.

Container-framed codecs (VP9, AV1) use `FrameSplit::Whole` — one
demuxed `Packet` is one access unit.

The system's MPEG-4 Part 2 decoder refuses some streams. On an M1 Max with
macOS 27.2.1, `VTDecompressionSessionCreate` answered -8969 to one that
announces the Advanced Simple Profile, which B-VOPs need, and took a
Simple Profile one. That is reported as `Unsupported`, at construction when the
container has the headers, so the pure-Rust decoder takes over.

MPEG-4 Part 2 headers held by the container (`esds`
DecoderSpecificInfo, Matroska CodecPrivate) are used when
`CodecParameters::extradata` has them. Otherwise, for decoders whose VT
path requires the configuration record out-of-band, the bridge harvests the leading non-VCL configuration
prefix from the first packet and supplies it through
`kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms`: an
ISO/IEC 14496-1 ESDS blob keyed `"esds"` for MPEG-4 Part 2, an `av1C`
record for AV1, and a `vpcC` record for VP9 (profile, bit depth,
sampling, range and matrix from the key frame's header; level from the
picture size). A VP9 stream entered on an inter frame has no record and
reports `Error::Unsupported`. VVC goes the same way: CoreMedia has no
"create from parameter sets" for it, so the description gets the
container's `vvcC` record, or one built from the parameter sets once
they differ.
The public `blob`
module exposes the NAL / OBU walkers and config-record builders these
paths use.

## Workspace policy

Calling a system OS framework via FFI is the same shape as calling `libc::malloc` — it's the platform, not a copied algorithm. The workspace's clean-room rule (no embedding third-party codec source) does not apply to bridging a system OS framework.

## License

MIT.

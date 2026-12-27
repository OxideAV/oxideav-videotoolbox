#![cfg(any(target_os = "macos", target_os = "ios"))]
//! Apple-platform VideoToolbox hardware decode/encode bridge (macOS + iOS).
//!
//! This crate is a bridge to Apple's
//! [VideoToolbox](https://developer.apple.com/documentation/videotoolbox)
//! framework. The framework C ABI is identical on macOS and iOS — the
//! same `VTDecompressionSession*` / `VTCompressionSession*` /
//! `CMVideoFormatDescription*` / `CVPixelBuffer*` / `CF*` surface — so
//! the entire crate body is platform-agnostic above the symbol-loading
//! layer.
//!
//! Symbol-loading shape:
//!
//! * **macOS:** `dlsym::Library::open("/System/Library/Frameworks/<Name>.framework/<Name>")`
//!   opens each of VideoToolbox / CoreVideo / CoreMedia / CoreFoundation
//!   via `dlopen` at first use. **No compile-time link dependency** —
//!   load failure (older OS, missing framework, sandboxed environment
//!   without entitlements) flows through `register()` as a graceful
//!   no-op, and the framework registry falls back to the pure-Rust
//!   codec implementation.
//! * **iOS:** the four frameworks are link-loaded at process start by
//!   the system dyld (see `build.rs` which emits the conventional
//!   `cargo:rustc-link-lib=framework=...` directives). At runtime
//!   `dlsym::Library::this()` returns the host process's
//!   `RTLD_DEFAULT` handle and every framework symbol resolves via the
//!   dyld shared cache. The `register()` graceful-failure path still
//!   exists structurally but rarely fires on iOS — Apple's runtime
//!   ensures the frameworks are present on every supported iOS version.
//!
//! No Objective-C / Swift on either platform. VideoToolbox is a C API;
//! symbol resolution + Core Foundation refcounting is all FFI.
//!
//! The crate is gated to `cfg(any(target_os = "macos", target_os = "ios"))`
//! at the source level: on Linux / Windows the entire crate compiles to
//! an empty rlib, and consumers (umbrella `oxideav`) gate the `register`
//! call behind the same cfg.
//!
//! # Status
//!
//! H.264 + HEVC decode + encode and JPEG + ProRes decode + encode are wired
//! via `VTDecompressionSession` / `VTCompressionSession`. Round 4 added
//! **MPEG-2 video decode** (`kCMVideoCodecType_MPEG2Video`, decode-only —
//! VideoToolbox has no MPEG-2 encoder), with an elementary-stream framer
//! that carves per-picture access units. Round 5 added **VP9 decode**
//! (`kCMVideoCodecType_VP9` = `'vp09'`, decode-only — VT has no VP9 encoder
//! either); VP9 frames are container-framed (IVF / Matroska / MP4) so each
//! demuxed `Packet` is one access unit and the existing blob
//! `FrameSplit::Whole` path applies unchanged. Round 6 added **MPEG-4
//! Part 2 video decode** (`kCMVideoCodecType_MPEG4Video` = `'mp4v'` — the
//! DivX / Xvid / ASP family, **not** H.264). VT exposes no MPEG-4 Part 2
//! compression session, so it is decode-only as well; a new
//! `FrameSplit::Mpeg4PartTwoEs` framer splits on VOP start codes
//! (`00 00 01 B6`) and attaches preceding VOS / VOL / GOV headers to the
//! first VOP. **Round 7 (this commit) closes the VOL-extradata follow-up**
//! for MPEG-4 Part 2: the decoder sniffs the configuration prefix from the
//! first packet, wraps it in an ISO/IEC 14496-1 ESDS descriptor, and feeds
//! the result to `CMVideoFormatDescriptionCreate` via
//! `kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms = { "esds"
//! : CFData }`. PSNR_Y vs ffmpeg's software decode reaches ≈ 72.8 dB
//! (sample-exact within IDCT tolerance) on the integration fixture.
//! Round 8 added AV1 video decode via
//! `kCMVideoCodecType_AV1 = 'av01'`. Decode-only — AV1 hardware decode
//! is gated to Apple Silicon M3+, and VT falls back to its internal SW
//! AV1 path elsewhere where available; an encoder factory is a
//! follow-up round (VT's AV1 encode session is M3+ / macOS 14+ only).
//! AV1 frames are container-framed (IVF / Matroska / MP4) so each
//! demuxed `Packet` is one temporal unit and the blob
//! `FrameSplit::Whole` path applies unchanged. All codec ids register
//! with `priority = 10` and `hardware_accelerated = true`.
//! Round 9 wired encoder knobs across all four VT encoders:
//! `CodecParameters::bit_rate` flows into
//! `kVTCompressionPropertyKey_AverageBitRate`;
//! `params.options["quality"]` (Float32 `[0.0, 1.0]`) flows into
//! `kVTCompressionPropertyKey_Quality`; `params.options["profile"]`
//! short aliases (`baseline` / `main` / `high` / `extended` for H.264,
//! `main` / `main10` / `main4_2_2_10` for HEVC) flow into
//! `kVTCompressionPropertyKey_ProfileLevel`; and the ProRes encoder's
//! `params.tag` selects one of the six `kCMVideoCodecType_AppleProRes*`
//! flavours (`apco` / `apcs` / `apcn` (default) / `apch` / `ap4h` /
//! `ap4x`). Round 10 closed the AV1 av1C extension-atom path. Round 11
//! added VVC (H.266) video decode via `kCMVideoCodecType_VVC = 'vvc1'` —
//! decode-only (no VVC compression session yet exposed by VideoToolbox).
//! A `FrameSplit::VvcEs` framer splits a VVC Annex-B elementary stream
//! into per-access-unit payloads on AUD / PH / VCL boundaries per H.266
//! Annex B, and on the first packet the leading non-VCL NAL units
//! (DCI / OPI / VPS / SPS / PPS / PREFIX_APS) are wrapped in a
//! `VvcDecoderConfigurationRecord` (per ISO/IEC 14496-15 §11.2.4.2.2,
//! `ptl_present_flag = 0` / `LengthSizeMinusOne = 3` form) and supplied
//! to `CMVideoFormatDescriptionCreate` via
//! `kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms = {
//! "vvcC": CFData }`. Hardware decode is gated to Apple Silicon M3+ on
//! macOS 26+; older hosts fall back through the registry to the pure-Rust
//! `oxideav-h266` decoder. Round 12 expanded the H.264 + HEVC
//! profile-alias map to every value the macOS SDK header
//! `VideoToolbox/VTCompressionProperties.h` declares (30 H.264
//! named-level aliases, two H.264 constrained-profile aliases, an
//! HEVC `Main42210` bug fix, and canonical `H264_*` / `HEVC_*`
//! pass-throughs). Round 13 wired the three cadence knobs
//! (`MaxKeyFrameInterval` / `MaxKeyFrameIntervalDuration` /
//! `ExpectedFrameRate`) across every VT encoder. **Round 14 (this
//! commit) wires the remaining two rate-control knobs Apple documents
//! alongside `AverageBitRate` in `VTCompressionProperties.h`:**
//! `kVTCompressionPropertyKey_DataRateLimits` (CFArray\<CFNumber\>,
//! alternating `[bytes, seconds, ...]` per the SDK header, 1–2
//! segments) and `kVTCompressionPropertyKey_ConstantBitRate`
//! (CFNumber bits/second, macOS 13.0+). The two new knobs complete
//! the soft-target / hard-cap / fixed-CBR rate-control trio across
//! both encoder paths (`encoder.rs` H.264 / HEVC and `blob.rs`
//! MJPEG / ProRes). A new `sys::cf_array` helper backed by
//! `CFArrayCreate` + the `kCFTypeArrayCallBacks` data symbol supports
//! the `DataRateLimits` CFArray write path; new option parsers
//! (`parse_data_rate_limits`, `parse_constant_bit_rate`) live alongside
//! the round-13 cadence parsers and are shared between the two
//! encoder backends.
//!
//! # Supplemental decoders
//!
//! VideoToolbox registers some decoders only on request
//! (`VTRegisterSupplementalVideoDecoderIfAvailable`, `VTUtilities.h`,
//! macOS 11.0+ / iOS 26.2+). The bridge resolves that entry point
//! optionally and calls it once per process for VP9 and for AV1, right
//! before the first session or [`hardware_decode_supported`] probe of
//! that type. Where the entry point does not exist nothing is called.
//!
//! # Workspace policy
//!
//! Calling a system OS framework via FFI is the same shape as calling
//! `libc::malloc` — it's the platform, not a copied algorithm. The
//! workspace's clean-room rule (no embedding third-party codec source)
//! does not apply to bridging a system OS framework.

#[doc(hidden)] // raw dylib-loading FFI bindings — internal plumbing, not supported API
pub mod sys;

#[cfg(feature = "registry")]
pub mod blob;
#[cfg(feature = "registry")]
pub mod decoder;
#[cfg(feature = "registry")]
pub mod encoder;
#[cfg(feature = "registry")]
mod nalfront;
#[cfg(feature = "registry")]
mod shape;

#[cfg(feature = "registry")]
pub mod surface;

#[doc(hidden)] // CVPixelBuffer ⇄ VideoFrame plumbing shared by the decoders
#[cfg(feature = "registry")]
pub mod pixbuf;

#[cfg(feature = "registry")]
pub use surface::{CV_PIXEL_BUFFER_SURFACE, PixelBufferSurface, PlaneLayout};

/// Whether this system reports hardware decode support for the
/// `CMVideoCodecType` four-character code `codec_type` (for example
/// `'vp09'` = `0x7670_3039` for VP9, `'av01'` = `0x6176_3031` for AV1).
///
/// For VP9 and AV1 the answer is taken after VideoToolbox has been asked
/// (once per process) to register its supplemental decoder for the type,
/// the same request every decoder session of this crate makes first — so
/// the probe and the sessions see the same set of decoders. `None` when
/// the framework or the probe is unavailable on this system; `Some(true)`
/// does not promise the hardware is free at any given moment.
pub fn hardware_decode_supported(codec_type: u32) -> Option<bool> {
    sys::hardware_decode_supported(codec_type)
}

/// Register VideoToolbox hardware factories: H.264 / HEVC / JPEG / ProRes
/// decode + encode, plus MPEG-2 video, VP9, MPEG-4 Part 2, AV1, and VVC
/// (H.266) decode (the last five are decode-only — VideoToolbox exposes no
/// MPEG-2 / VP9 / MPEG-4 Part 2 / VVC compression session at all, and the
/// AV1 compression session is a follow-up round). If the framework cannot
/// be loaded (older OS, sandboxed environment, non-macOS) the function
/// logs and returns without registering anything — the runtime falls back
/// to the pure-Rust impls.
#[cfg(feature = "registry")]
pub fn register(ctx: &mut oxideav_core::RuntimeContext) {
    use oxideav_core::{CodecCapabilities, CodecId, CodecInfo, CodecTag, PixelFormat};

    /// What the encoders take (see `encoder::input_pixel_format`);
    /// pipelines convert other layouts first.
    const ENCODER_INPUT: [PixelFormat; 2] = [PixelFormat::Yuv420P, PixelFormat::YuvJ420P];

    /// Demuxers say `h265`; image sequences and command lines also ask for
    /// `hevc`. The pure-Rust crate answers to both.
    const HEVC_IDS: [&str; 2] = ["h265", "hevc"];

    // Confirm the framework loads before registering factories.
    match sys::vtable() {
        Ok(_) => {}
        Err(e) => {
            // Library not available (e.g. running under Rosetta on an old
            // OS, or in a Linux cross-build test). Graceful no-op.
            eprintln!("oxideav-videotoolbox: framework unavailable, skipping registration: {e}");
            return;
        }
    }

    // ── H.264 decoder ──────────────────────────────────────────────────────
    let h264_caps = CodecCapabilities::video("h264_videotoolbox")
        .with_lossy(true)
        .with_intra_only(false)
        .with_hardware(true)
        .with_priority(10);

    ctx.codecs.register(
        CodecInfo::new(CodecId::new("h264"))
            .capabilities(h264_caps.clone().with_decode())
            .decoder(decoder::H264VtDecoder::make)
            .tags([
                CodecTag::fourcc(b"H264"),
                CodecTag::fourcc(b"h264"),
                CodecTag::fourcc(b"AVC1"),
                CodecTag::fourcc(b"avc1"),
                CodecTag::fourcc(b"X264"),
                CodecTag::matroska("V_MPEG4/ISO/AVC"),
            ]),
    );

    // ── H.264 encoder ──────────────────────────────────────────────────────
    ctx.codecs.register(
        CodecInfo::new(CodecId::new("h264"))
            .capabilities(
                CodecCapabilities::video("h264_videotoolbox")
                    .with_lossy(true)
                    .with_intra_only(false)
                    .with_hardware(true)
                    .with_priority(10)
                    .with_pixel_formats(ENCODER_INPUT.to_vec())
                    .with_encode(),
            )
            .encoder(encoder::make_h264_encoder),
    );

    // ── HEVC decoder ───────────────────────────────────────────────────────
    let hevc_caps = CodecCapabilities::video("hevc_videotoolbox")
        .with_lossy(true)
        .with_intra_only(false)
        .with_hardware(true)
        .with_priority(10);

    for id in HEVC_IDS {
        ctx.codecs.register(
            CodecInfo::new(CodecId::new(id))
                .capabilities(hevc_caps.clone().with_decode())
                .decoder(decoder::HevcVtDecoder::make)
                .tags([
                    CodecTag::fourcc(b"hvc1"),
                    CodecTag::fourcc(b"hev1"),
                    CodecTag::matroska("V_MPEGH/ISO/HEVC"),
                ]),
        );
    }

    // ── HEVC encoder ───────────────────────────────────────────────────────
    for id in HEVC_IDS {
        ctx.codecs.register(
            CodecInfo::new(CodecId::new(id))
                .capabilities(
                    CodecCapabilities::video("hevc_videotoolbox")
                        .with_lossy(true)
                        .with_intra_only(false)
                        .with_hardware(true)
                        .with_priority(10)
                        .with_pixel_formats(ENCODER_INPUT.to_vec())
                        .with_encode(),
                )
                .encoder(encoder::make_hevc_encoder),
        );
    }

    // ── JPEG decoder ───────────────────────────────────────────────────────
    let jpeg_caps = CodecCapabilities::video("mjpeg_videotoolbox")
        .with_lossy(true)
        .with_intra_only(true)
        .with_hardware(true)
        .with_priority(10);

    ctx.codecs.register(
        CodecInfo::new(CodecId::new("mjpeg"))
            .capabilities(jpeg_caps.clone().with_decode())
            .decoder(blob::make_jpeg_decoder)
            .tags([
                CodecTag::fourcc(b"jpeg"),
                CodecTag::fourcc(b"JPEG"),
                CodecTag::fourcc(b"MJPG"),
                CodecTag::fourcc(b"mjpg"),
            ]),
    );

    // ── JPEG encoder ───────────────────────────────────────────────────────
    ctx.codecs.register(
        CodecInfo::new(CodecId::new("mjpeg"))
            .capabilities(
                jpeg_caps
                    .clone()
                    .with_pixel_formats(ENCODER_INPUT.to_vec())
                    .with_encode(),
            )
            .encoder(blob::make_jpeg_encoder),
    );

    // ── ProRes decoder ─────────────────────────────────────────────────────
    let prores_caps = CodecCapabilities::video("prores_videotoolbox")
        .with_lossy(true)
        .with_intra_only(true)
        .with_hardware(true)
        .with_priority(10);

    ctx.codecs.register(
        CodecInfo::new(CodecId::new("prores"))
            .capabilities(prores_caps.clone().with_decode())
            .decoder(blob::make_prores_decoder)
            .tags([
                CodecTag::fourcc(b"apco"),
                CodecTag::fourcc(b"apcs"),
                CodecTag::fourcc(b"apcn"),
                CodecTag::fourcc(b"apch"),
                CodecTag::fourcc(b"ap4h"),
                CodecTag::fourcc(b"ap4x"),
            ]),
    );

    // ── ProRes encoder ─────────────────────────────────────────────────────
    ctx.codecs.register(
        CodecInfo::new(CodecId::new("prores"))
            .capabilities(
                prores_caps
                    .clone()
                    .with_pixel_formats(ENCODER_INPUT.to_vec())
                    .with_encode(),
            )
            .encoder(blob::make_prores_encoder),
    );

    // ── MPEG-2 decoder (decode-only — VT has no MPEG-2 encoder) ─────────────
    let mpeg2_caps = CodecCapabilities::video("mpeg2_videotoolbox")
        .with_lossy(true)
        .with_intra_only(false)
        .with_hardware(true)
        .with_priority(10);

    ctx.codecs.register(
        CodecInfo::new(CodecId::new("mpeg2video"))
            .capabilities(mpeg2_caps.clone().with_decode())
            .decoder(blob::make_mpeg2_decoder)
            .tags([
                CodecTag::fourcc(b"mp2v"),
                CodecTag::fourcc(b"MPG2"),
                CodecTag::fourcc(b"mpg2"),
                CodecTag::fourcc(b"hdv2"),
                CodecTag::fourcc(b"m2v1"),
                CodecTag::matroska("V_MPEG2"),
            ]),
    );

    // ── VP9 decoder (decode-only — VT has no VP9 encoder) ───────────────────
    let vp9_caps = CodecCapabilities::video("vp9_videotoolbox")
        .with_lossy(true)
        .with_intra_only(false)
        .with_hardware(true)
        .with_priority(10);

    ctx.codecs.register(
        CodecInfo::new(CodecId::new("vp9"))
            .capabilities(vp9_caps.clone().with_decode())
            .decoder(blob::make_vp9_decoder)
            .tags([
                CodecTag::fourcc(b"vp09"),
                CodecTag::fourcc(b"VP90"),
                CodecTag::matroska("V_VP9"),
            ]),
    );

    // ── MPEG-4 Part 2 decoder (decode-only — VT has no MPEG-4 Pt 2 encoder) ─
    //
    // This is MPEG-4 Part 2 (Visual / ASP / SP) — the family that includes
    // DivX and Xvid — **not** MPEG-4 Part 10 (H.264). H.264 is registered
    // separately above with `kCMVideoCodecType_H264` (`'avc1'`).
    let mpeg4_caps = CodecCapabilities::video("mpeg4_videotoolbox")
        .with_lossy(true)
        .with_intra_only(false)
        .with_hardware(true)
        .with_priority(10);

    ctx.codecs.register(
        CodecInfo::new(CodecId::new("mpeg4video"))
            .capabilities(mpeg4_caps.clone().with_decode())
            .decoder(blob::make_mpeg4_part_two_decoder)
            .tags([
                CodecTag::fourcc(b"mp4v"),
                CodecTag::fourcc(b"MP4V"),
                CodecTag::fourcc(b"M4S2"),
                CodecTag::fourcc(b"m4s2"),
                CodecTag::fourcc(b"DIVX"),
                CodecTag::fourcc(b"divx"),
                CodecTag::fourcc(b"DX50"),
                CodecTag::fourcc(b"XVID"),
                CodecTag::fourcc(b"xvid"),
                CodecTag::fourcc(b"FMP4"),
                CodecTag::fourcc(b"fmp4"),
                CodecTag::matroska("V_MPEG4/ISO/ASP"),
            ]),
    );

    // ── AV1 decoder (decode-only — VT AV1 encoder is M3+/macOS 14+, future round)
    //
    // AV1 hardware decode is gated to Apple Silicon M3+ chips. On older
    // hardware VideoToolbox falls back to its internal software AV1 path
    // on macOS versions where it exists, and otherwise returns a non-zero
    // `OSStatus` at session creation — the registry's SW fallback to the
    // pure-Rust `oxideav-av1` decoder handles that case.
    let av1_caps = CodecCapabilities::video("av1_videotoolbox")
        .with_lossy(true)
        .with_intra_only(false)
        .with_hardware(true)
        .with_priority(10);

    ctx.codecs.register(
        CodecInfo::new(CodecId::new("av1"))
            .capabilities(av1_caps.clone().with_decode())
            .decoder(blob::make_av1_decoder)
            .tags([
                CodecTag::fourcc(b"av01"),
                CodecTag::fourcc(b"AV01"),
                CodecTag::matroska("V_AV1"),
            ]),
    );

    // ── VVC (H.266) decoder (decode-only — VT has no VVC encoder yet) ──────
    //
    // VVC hardware decode lands on Apple Silicon M3+ via macOS 26+. On older
    // hosts VideoToolbox either falls back to its internal software VVC path
    // on macOS versions where it exists, or returns a non-zero `OSStatus` at
    // session creation — the registry's SW fallback to the pure-Rust
    // `oxideav-h266` decoder handles that case.
    let h266_caps = CodecCapabilities::video("h266_videotoolbox")
        .with_lossy(true)
        .with_intra_only(false)
        .with_hardware(true)
        .with_priority(10);

    ctx.codecs.register(
        CodecInfo::new(CodecId::new("h266"))
            .capabilities(h266_caps.clone().with_decode())
            .decoder(blob::make_vvc_decoder)
            .tags([
                CodecTag::fourcc(b"vvc1"),
                CodecTag::fourcc(b"vvi1"),
                CodecTag::fourcc(b"VVC1"),
                CodecTag::fourcc(b"H266"),
                CodecTag::fourcc(b"h266"),
                CodecTag::matroska("V_MPEGI/ISO/VVC"),
            ]),
    );

    let _ = (
        h264_caps,
        hevc_caps,
        jpeg_caps,
        prores_caps,
        mpeg2_caps,
        vp9_caps,
        mpeg4_caps,
        av1_caps,
        h266_caps,
    ); // suppress unused warnings
}

#[cfg(feature = "registry")]
oxideav_core::register!("videotoolbox", register);

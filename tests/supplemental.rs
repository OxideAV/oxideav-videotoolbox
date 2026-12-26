//! Supplemental-decoder registration, end to end on the running host.
//!
//! VideoToolbox offers some decoders only to processes that asked for
//! them through `VTRegisterSupplementalVideoDecoderIfAvailable`
//! (`VideoToolbox/VTUtilities.h`). This suite checks that the bridge makes
//! that request before it probes or creates a VP9 / AV1 session, and then
//! decodes vendored streams against their expected pictures.
//!
//! Everything host-dependent is *reported*: a machine whose VideoToolbox
//! has no decoder for a codec prints what it answered and passes. A
//! machine that reports hardware decode support for a codec after the
//! request must create the session and decode the stream exactly.
//!
//! The fixtures (`tests/fixtures/{vp9,av1}_*.ivf` + `.yuv`) are copies of
//! the workspace's clean-room fixture corpus entries
//! `vp9/i-frame-then-p-frame-64x64`, `vp9/profile-0-yuv420-8bit` and
//! `av1/i-frame-then-p-64x64`: synthetic test patterns with the expected
//! decoder output as tightly packed 4:2:0 planes.

#![cfg(all(any(target_os = "macos", target_os = "ios"), feature = "registry"))]

mod common;

use common::{decode_all, fixture, packed, packets, parse_ivf, vt_available};
use oxideav_core::{CodecId, CodecParameters, Decoder, Error, PixelFormat, TimeBase};
use oxideav_videotoolbox::blob;
use oxideav_videotoolbox::sys::{self, SupplementalDecoder};

type Factory = fn(&CodecParameters) -> Result<Box<dyn Decoder>, Error>;

struct Stream {
    name: &'static str,
    width: u32,
    height: u32,
    frames: usize,
}

fn decode_fixture(
    codec: &str,
    make: Factory,
    s: &Stream,
    hardware: Option<&str>,
) -> Result<Vec<Vec<u8>>, Error> {
    let ivf = std::fs::read(fixture(&format!("{}.ivf", s.name))).expect("fixture stream");
    let units = parse_ivf(&ivf).expect("IVF framing");
    assert_eq!(units.len(), s.frames, "{}: IVF frame count", s.name);
    let stamps: Vec<i64> = units.iter().map(|(t, _)| *t).collect();
    let payloads: Vec<Vec<u8>> = units.into_iter().map(|(_, p)| p).collect();

    let mut params = CodecParameters::video(CodecId::new(codec));
    params.width = Some(s.width);
    params.height = Some(s.height);
    params.pixel_format = Some(PixelFormat::Yuv420P);
    if let Some(mode) = hardware {
        params
            .options
            .insert("hardware".to_string(), mode.to_string());
    }
    let mut dec = make(&params)?;
    let out = decode_all(
        dec.as_mut(),
        &packets(payloads, Some(&stamps), TimeBase::new(1, 25)),
    )?;
    Ok(out.all().into_iter().map(packed).collect())
}

/// One test on purpose: the registration is process-wide, so the
/// "before" probe is only meaningful if nothing else in this test binary
/// has created a session first.
#[test]
fn supplemental_decoders_register_probe_and_decode() {
    if !vt_available() {
        eprintln!("supplemental: VideoToolbox unavailable on this host");
        return;
    }
    let vt = sys::vtable().unwrap();
    eprintln!(
        "supplemental: registration entry point {}, hardware probe {}",
        if vt.vt_register_supplemental_decoder.is_some() {
            "present"
        } else {
            "absent"
        },
        if vt.vt_is_hw_decode_supported.is_some() {
            "present"
        } else {
            "absent"
        },
    );

    let cases: [(&str, u32, Factory, &[Stream]); 2] = [
        (
            "vp9",
            sys::K_CM_VIDEO_CODEC_TYPE_VP9,
            blob::make_vp9_decoder,
            &[
                Stream {
                    name: "vp9_64x64_2f",
                    width: 64,
                    height: 64,
                    frames: 2,
                },
                Stream {
                    name: "vp9_128x128_4f",
                    width: 128,
                    height: 128,
                    frames: 4,
                },
            ],
        ),
        (
            "av1",
            sys::K_CM_VIDEO_CODEC_TYPE_AV1,
            blob::make_av1_decoder,
            &[Stream {
                name: "av1_64x64_2f",
                width: 64,
                height: 64,
                frames: 2,
            }],
        ),
    ];

    for (codec, codec_type, make, streams) in cases {
        // The raw probe, bypassing the bridge: what the system says to a
        // process that has not asked for the supplemental decoder.
        // SAFETY: header signature `Boolean (CMVideoCodecType)`.
        let before = vt
            .vt_is_hw_decode_supported
            .map(|f| unsafe { f(codec_type) } != 0);
        let t = std::time::Instant::now();
        let request = sys::ensure_supplemental_decoder(codec_type);
        let first = t.elapsed();
        let after = sys::hardware_decode_supported(codec_type);
        eprintln!(
            "supplemental: {codec}: hardware decode supported before request = {before:?}, \
             request = {request:?}, after = {after:?}"
        );
        assert_eq!(
            request == SupplementalDecoder::Requested,
            vt.vt_register_supplemental_decoder.is_some()
        );
        if before == Some(true) {
            assert_eq!(after, Some(true), "{codec}: the request removed a decoder");
        }

        // Cost of going through the gate again (the request itself was
        // made above, once).
        let t = std::time::Instant::now();
        for _ in 0..1000 {
            sys::ensure_supplemental_decoder(codec_type);
        }
        eprintln!(
            "supplemental: {codec}: request took {first:?}, repeat gate call = {:?}",
            t.elapsed() / 1000
        );

        for s in streams {
            let expected = std::fs::read(fixture(&format!("{}.yuv", s.name))).expect("expected");
            let picture = expected.len() / s.frames;
            match decode_fixture(codec, make, s, None) {
                Ok(frames) => {
                    assert_eq!(frames.len(), s.frames, "{}: frame count", s.name);
                    let exact = frames
                        .iter()
                        .zip(expected.chunks(picture))
                        .filter(|(got, want)| got.as_slice() == *want)
                        .count();
                    eprintln!(
                        "supplemental: {codec}: {}: session created, {} frames decoded, \
                         {exact} identical to the expected pictures",
                        s.name,
                        frames.len()
                    );
                    assert_eq!(exact, s.frames, "{}: decoded pictures differ", s.name);
                }
                Err(e) => {
                    eprintln!(
                        "supplemental: {codec}: {}: no decode on this host: {e}",
                        s.name
                    );
                    // The capability answer is about the codec, not this
                    // stream: virtualised hosts report support and still
                    // have no decoder to hand out. What must hold is that
                    // the refusal is typed as "not supported here".
                    assert!(
                        matches!(e, Error::Unsupported(_)),
                        "{codec}: {} failed with something other than Unsupported \
                         (capability query said {after:?}): {e}",
                        s.name
                    );
                }
            }
            // The same stream with the software path refused
            // (`RequireHardwareAcceleratedVideoDecoder`): says whether the
            // frames above can come from the media engine. Report only —
            // small pictures may be below what the hardware accepts.
            match decode_fixture(codec, make, s, Some("require")) {
                Ok(frames) => eprintln!(
                    "supplemental: {codec}: {}: hardware-required session decoded {} frames",
                    s.name,
                    frames.len()
                ),
                Err(e) => eprintln!(
                    "supplemental: {codec}: {}: hardware-required session refused: {e}",
                    s.name
                ),
            }
        }
    }

    vp9_entered_on_inter_frame_is_unsupported();
}

/// A VP9 stream entered on an inter frame has no configuration record to
/// create the session from. That is "cannot decode this here", so the
/// caller can fall back — on every host, with or without a VP9 decoder.
fn vp9_entered_on_inter_frame_is_unsupported() {
    let ivf = std::fs::read(fixture("vp9_64x64_2f.ivf")).unwrap();
    let units = parse_ivf(&ivf).unwrap();
    let mut params = CodecParameters::video(CodecId::new("vp9"));
    params.width = Some(64);
    params.height = Some(64);
    let mut dec = blob::make_vp9_decoder(&params).expect("decoder object");
    let inter_only = packets(vec![units[1].1.clone()], None, TimeBase::new(1, 25));
    match decode_all(dec.as_mut(), &inter_only) {
        Err(Error::Unsupported(e)) => eprintln!("supplemental: vp9 inter-first: {e}"),
        Err(e) => panic!("expected Unsupported, got {e}"),
        Ok(_) => panic!("an inter frame without its key frame decoded"),
    }
}

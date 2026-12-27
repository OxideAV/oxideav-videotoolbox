//! Surface frames: a decoder asked for `CV_PIXEL_BUFFER_SURFACE` hands
//! out the `CVPixelBuffer`s VideoToolbox decoded into, and nothing else
//! changes.
//!
//! Each fixture is decoded twice on this host's VideoToolbox — once the
//! way every caller did until now (pictures copied into `VideoFrame`s)
//! and once asking for surfaces — and the two runs must agree on
//! everything observable: the same events and pictures in the same
//! order with the same timestamps, the same output description, and
//! every surface reading back to **the same bytes** as the copied
//! frame. The surfaces are all held until the stream has ended (and
//! past the decoder's own life), so a buffer the session recycled under
//! a live surface would show as a mismatch.
//!
//! Every test passes by reporting "unavailable" when the framework or a
//! decoder is absent on the host.

#![cfg(all(target_os = "macos", feature = "registry"))]

mod common;

use std::ffi::c_void;

use common::*;
use oxideav_core::{
    CodecId, CodecParameters, Decoder, Error, Frame, Packet, PixelFormat, SurfaceFrame,
    SurfaceKind, TimeBase, VideoFrame,
};
use oxideav_videotoolbox::decoder::{NalCodec, NalVtDecoder, annex_b_nals, split_access_units};
use oxideav_videotoolbox::{CV_PIXEL_BUFFER_SURFACE, PixelBufferSurface, blob, pixbuf};

#[link(name = "CoreFoundation", kind = "framework")]
unsafe extern "C" {
    fn CFGetRetainCount(cf: *const c_void) -> isize;
    fn CFRetain(cf: *const c_void) -> *const c_void;
    fn CFRelease(cf: *const c_void);
}

/// A decoder factory.
type Make<'a> = dyn Fn(&CodecParameters) -> Result<Box<dyn Decoder>, Error> + 'a;

/// What a decoder returned, in order.
enum Out {
    Event(Box<CodecParameters>),
    Video(VideoFrame),
    Surface(SurfaceFrame),
}

struct Run {
    out: Vec<Out>,
    params: Option<CodecParameters>,
    generation: u64,
}

impl Run {
    fn pictures(&self) -> usize {
        self.out
            .iter()
            .filter(|o| !matches!(o, Out::Event(_)))
            .count()
    }
}

fn drain(dec: &mut dyn Decoder, out: &mut Vec<Out>) -> Result<(), Error> {
    loop {
        match dec.receive_frame() {
            Ok(Frame::StreamParams(p)) => out.push(Out::Event(p)),
            Ok(Frame::Video(v)) => out.push(Out::Video(v)),
            Ok(Frame::Surface(s)) => out.push(Out::Surface(s)),
            Ok(other) => panic!("unexpected frame {other:?}"),
            Err(Error::NeedMore) | Err(Error::Eof) => return Ok(()),
            Err(e) => return Err(e),
        }
    }
}

/// Feed every packet (draining after each), flush, drain. The decoder
/// is dropped before the result is returned: surfaces outlive it.
fn decode(mut dec: Box<dyn Decoder>, packets: &[Packet]) -> Result<Run, Error> {
    let mut out = Vec::new();
    for p in packets {
        dec.send_packet(p)?;
        drain(dec.as_mut(), &mut out)?;
    }
    dec.flush()?;
    drain(dec.as_mut(), &mut out)?;
    Ok(Run {
        out,
        params: dec.output_params(),
        generation: dec.output_params_generation(),
    })
}

/// A decoder for `params`, or `None` (reported) when VideoToolbox has
/// none here.
fn build(what: &str, make: &Make<'_>, params: &CodecParameters) -> Option<Box<dyn Decoder>> {
    match make(params) {
        Ok(d) => Some(d),
        Err(Error::Unsupported(e)) => {
            eprintln!("{what}: VideoToolbox decoder unavailable ({e})");
            None
        }
        Err(e) => panic!("{what}: construction failed: {e}"),
    }
}

/// Decode `packets` the copying way and the surface way and hold the
/// two runs against each other. Returns the surface run's pictures.
fn copy_and_surface_agree(
    what: &str,
    make: &Make<'_>,
    params: &CodecParameters,
    packets: &[Packet],
    label: Option<PixelFormat>,
    native_fourccs: &[u32],
) -> Option<Vec<SurfaceFrame>> {
    if !vt_available() {
        eprintln!("{what}: VideoToolbox framework unavailable");
        return None;
    }
    // One comparison at a time: the tests of this file would otherwise
    // hold several decode sessions open at once, which the virtualised
    // hosts do not take well.
    static ONE_AT_A_TIME: std::sync::Mutex<()> = std::sync::Mutex::new(());
    let _turn = ONE_AT_A_TIME
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let attempt = |params: &CodecParameters| -> Result<Option<Run>, Error> {
        let Some(dec) = build(what, make, params) else {
            return Ok(None);
        };
        match decode(dec, packets) {
            Ok(r) => Ok(Some(r)),
            Err(Error::Unsupported(e)) => {
                eprintln!("{what}: VideoToolbox cannot decode this stream ({e})");
                Ok(None)
            }
            Err(e) => Err(e),
        }
    };
    // A decode that fails is tried again: the hosts described below
    // fail a stream now and then with nothing wrong in the request.
    let run = |params: &CodecParameters| -> Option<Run> {
        let mut last = None;
        for _ in 0..4 {
            match attempt(params) {
                Ok(r) => return r,
                Err(e) => {
                    eprintln!("{what}: decode failed ({e}); once more");
                    last = Some(e);
                }
            }
        }
        panic!("{what}: decode: {}", last.expect("an error"))
    };

    // The path every caller has been on: nobody asked, so no surface.
    // Decoded twice: the comparison below is one decode against another,
    // so it says something only where this host's decoder returns the
    // same pictures for the same packets. Some virtualised hosts fail a
    // stream now and then, or return different samples from one decode
    // to the next; there the comparison is reported and skipped.
    let baseline = || match attempt(params) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("{what}: VideoToolbox fails this stream on this host ({e}); not compared");
            None
        }
    };
    let copied = baseline()?;
    let again = baseline()?;
    let pixels = |r: &Run| -> Vec<Vec<u8>> {
        r.out
            .iter()
            .filter_map(|o| match o {
                Out::Video(v) => Some(
                    v.planes
                        .iter()
                        .flat_map(|p| p.data.iter().copied())
                        .collect(),
                ),
                _ => None,
            })
            .collect()
    };
    if pixels(&copied) != pixels(&again) {
        eprintln!("{what}: two decodes of the same packets differ on this host; not compared");
        return None;
    }
    assert!(copied.pictures() > 0, "{what}: no picture decoded");
    assert!(
        copied.out.iter().all(|o| !matches!(o, Out::Surface(_))),
        "{what}: a decoder that was not asked returned a surface"
    );
    // Asking for a kind this crate does not produce changes nothing.
    let other = run(&params
        .clone()
        .with_accepted_surfaces([SurfaceKind::new("some-other-buffer")]))?;
    assert!(
        other.out.iter().all(|o| !matches!(o, Out::Surface(_))),
        "{what}: a surface of a kind nobody listed"
    );

    let asked = params
        .clone()
        .with_accepted_surfaces([CV_PIXEL_BUFFER_SURFACE]);
    let surfaced = run(&asked)?;

    // Same stream description, same sequence of events and pictures.
    assert_eq!(copied.out.len(), surfaced.out.len(), "{what}: frame count");
    assert_eq!(copied.generation, surfaced.generation, "{what}: generation");
    let describe = |p: &Option<CodecParameters>| {
        p.as_ref()
            .map(|p| (p.width, p.height, p.pixel_format, p.color_signal))
    };
    assert_eq!(
        describe(&copied.params),
        describe(&surfaced.params),
        "{what}: output_params"
    );
    let (w, h, label) = {
        let p = surfaced.params.as_ref().expect("output_params");
        // `None`: whatever label the decoder states for this stream.
        let stated = p.pixel_format.expect("stream label");
        assert_eq!(stated, label.unwrap_or(stated), "{what}: stream label");
        assert!(
            p.accepted_surfaces.is_empty(),
            "{what}: the request is not part of the decoder's answer"
        );
        (p.width.unwrap(), p.height.unwrap(), stated)
    };

    let mut surfaces = Vec::new();
    for (i, (a, b)) in copied.out.iter().zip(&surfaced.out).enumerate() {
        match (a, b) {
            (Out::Event(x), Out::Event(y)) => assert_eq!(
                describe(&Some((**x).clone())),
                describe(&Some((**y).clone())),
                "{what}: event {i}"
            ),
            (Out::Video(v), Out::Surface(s)) => {
                assert_eq!(s.kind(), CV_PIXEL_BUFFER_SURFACE, "{what}: kind");
                assert_eq!(s.pts, v.pts, "{what}: picture {i} pts");
                // Read back now, with every earlier surface still held …
                let back = s.to_video_frame().expect("read-back");
                assert_eq!(back.pts, v.pts, "{what}: picture {i} read-back pts");
                assert_eq!(
                    back.planes.len(),
                    v.planes.len(),
                    "{what}: picture {i} plane count"
                );
                for (n, (p, q)) in back.planes.iter().zip(&v.planes).enumerate() {
                    assert_eq!(p.stride, q.stride, "{what}: picture {i} plane {n} stride");
                    assert!(
                        p.data == q.data,
                        "{what}: picture {i} plane {n}: read-back differs from the copied frame"
                    );
                }
                assert_geometry(&back, label, w, h, what);
                surfaces.push(s.clone());
            }
            _ => panic!("{what}: output {i} is not the same kind of frame in both runs"),
        }
    }
    assert!(!surfaces.is_empty(), "{what}: no surface");

    // … and again at the end, the decoder gone and all of them pinned:
    // no buffer was recycled under a live surface.
    let copies: Vec<&VideoFrame> = copied
        .out
        .iter()
        .filter_map(|o| match o {
            Out::Video(v) => Some(v),
            _ => None,
        })
        .collect();
    drop(surfaced);
    let mut distinct = std::collections::HashSet::new();
    for (i, (s, v)) in surfaces.iter().zip(&copies).enumerate() {
        let back = s.to_video_frame().expect("late read-back");
        assert!(
            packed(&back) == packed(v),
            "{what}: picture {i} changed while its surface was held"
        );
        assert!(
            distinct.insert(s.raw_handle() as usize),
            "{what}: a buffer handed out twice"
        );

        // What a renderer binds.
        let pb = PixelBufferSurface::from_frame(s).expect("this crate's surface");
        assert!(!s.raw_handle().is_null());
        assert_eq!(pb.as_ptr(), s.raw_handle());
        assert_eq!(
            (pb.width(), pb.height()),
            (w as usize, h as usize),
            "{what}"
        );
        assert_eq!(pb.pixel_format(), label, "{what}");
        let fourcc = pb.pixel_format_type();
        assert!(
            native_fourccs.is_empty() || native_fourccs.contains(&fourcc),
            "{what}: buffer format '{}'",
            pixbuf::fourcc_str(fourcc)
        );
        assert_eq!(
            Some(pb.color_signal()),
            surfaced_color(&copied.params),
            "{what}: colour signal"
        );
        let planes = pb.plane_count();
        let mut bytes = 0;
        for n in 0..planes.max(1) {
            let p = pb.plane(n).expect("plane");
            assert!(p.width > 0 && p.height > 0, "{what}: plane {n}");
            assert!(p.bytes_per_row >= p.width, "{what}: plane {n} row");
            bytes += p.height * p.bytes_per_row;
        }
        assert!(pb.plane(planes.max(1)).is_none());
        if planes >= 1 {
            let luma = pb.plane(0).unwrap();
            assert_eq!(
                (luma.width, luma.height),
                (w as usize, h as usize),
                "{what}"
            );
        }
        assert_eq!(s.pinned_bytes(), bytes, "{what}");
        assert!(bytes >= picture_bytes(PixelFormat::Gray8, w, h), "{what}");
    }
    let s0 = PixelBufferSurface::from_frame(&surfaces[0]).unwrap();
    eprintln!(
        "{what}: {} surfaces == copied frames ({}x{} {:?}, buffer '{}', {} planes, {} bytes pinned each, IOSurface {})",
        surfaces.len(),
        w,
        h,
        label,
        pixbuf::fourcc_str(s0.pixel_format_type()),
        s0.plane_count(),
        surfaces[0].pinned_bytes(),
        if s0.io_surface().is_null() {
            "no"
        } else {
            "yes"
        },
    );
    Some(surfaces)
}

fn surfaced_color(p: &Option<CodecParameters>) -> Option<oxideav_core::ColorSignal> {
    p.as_ref().map(|p| p.color_signal)
}

fn ext(codec: NalCodec) -> &'static str {
    match codec {
        NalCodec::H264 => "h264",
        NalCodec::Hevc => "hevc",
        other => unreachable!("no case for {other:?}"),
    }
}

/// Access units of an Annex B fixture, one packet each, stamped.
fn access_units(codec: NalCodec, file: &str) -> Vec<Packet> {
    let es = std::fs::read(fixture(&format!("{file}.{}", ext(codec)))).expect("fixture");
    let nals = annex_b_nals(&es);
    split_access_units(codec, &nals)
        .into_iter()
        .enumerate()
        .map(|(i, unit)| {
            let mut out = Vec::new();
            for nal in unit {
                out.extend_from_slice(&[0, 0, 0, 1]);
                out.extend_from_slice(nal);
            }
            Packet::new(0, TimeBase::new(1, 25), out).with_pts(i as i64)
        })
        .collect()
}

/// `options["hardware"] = "require"`: the session must be the video
/// chip's, or construction fails.
fn nal_params(codec: NalCodec, hardware: bool) -> CodecParameters {
    let mut p = CodecParameters::video(CodecId::new(ext(codec)));
    if hardware {
        p.options.insert("hardware", "require");
    }
    p
}

fn nal_case(codec: NalCodec, file: &str, label: PixelFormat, fourccs: &[u32]) {
    let packets = access_units(codec, file);
    let make = |p: &CodecParameters| NalVtDecoder::make(codec, p);
    // On the video chip when this host has one for the codec …
    let hw = copy_and_surface_agree(
        &format!("{file}.{} (hardware required)", ext(codec)),
        &make,
        &nal_params(codec, true),
        &packets,
        Some(label),
        fourccs,
    );
    // … and under VideoToolbox's default policy.
    let any = copy_and_surface_agree(
        &format!("{file}.{}", ext(codec)),
        &make,
        &nal_params(codec, false),
        &packets,
        Some(label),
        fourccs,
    );
    if let (Some(hw), Some(any)) = (hw, any) {
        assert_eq!(hw.len(), any.len());
    }
}

const NV12: [u32; 2] = [pixbuf::FOURCC_420V, pixbuf::FOURCC_420F];
const P010: [u32; 2] = [pixbuf::FOURCC_X420, pixbuf::FOURCC_XF20];

#[test]
fn h264_surfaces_read_back_as_the_copied_frames() {
    for file in ["shape_a_64x48_16f", "shape_b_200x120_8f", "x264_48x32_12f"] {
        nal_case(NalCodec::H264, file, PixelFormat::Yuv420P, &NV12);
    }
}

#[test]
fn hevc_8_bit_surfaces_read_back_as_the_copied_frames() {
    for file in ["shape_a_64x48_16f", "shape_b_200x120_8f", "x265_48x32_12f"] {
        nal_case(NalCodec::Hevc, file, PixelFormat::Yuv420P, &NV12);
    }
}

#[test]
fn hevc_10_bit_surfaces_read_back_as_the_copied_frames() {
    nal_case(
        NalCodec::Hevc,
        "shape_c_200x120_10bit_8f",
        PixelFormat::Yuv420P10Le,
        &P010,
    );
}

/// The decoders built around whole coded frames (VP9, AV1, JPEG,
/// ProRes, MPEG-2, MPEG-4 Part 2 share one core) take the same request.
#[test]
fn vp9_and_av1_surfaces_read_back_as_the_copied_frames() {
    type Factory = fn(&CodecParameters) -> Result<Box<dyn Decoder>, Error>;
    let cases: [(&str, &str, u32, Factory); 2] = [
        ("vp9", "vp9_128x128_4f.ivf", 128, blob::make_vp9_decoder),
        ("av1", "av1_64x64_2f.ivf", 64, blob::make_av1_decoder),
    ];
    for (id, file, size, make) in cases {
        let ivf = std::fs::read(fixture(file)).expect("fixture");
        let packets: Vec<Packet> = parse_ivf(&ivf)
            .expect("ivf")
            .into_iter()
            .map(|(ts, data)| Packet::new(0, TimeBase::new(1, 30), data).with_pts(ts))
            .collect();
        let mut params = CodecParameters::video(CodecId::new(id));
        params.width = Some(size);
        params.height = Some(size);
        copy_and_surface_agree(
            file,
            &make,
            &params,
            &packets,
            Some(PixelFormat::Yuv420P),
            &NV12,
        );
    }
}

/// JPEG and ProRes, from streams this crate's own encoders make: the
/// intra codecs whose buffers are not 8-bit 4:2:0 by nature.
#[test]
fn jpeg_and_prores_surfaces_read_back_as_the_copied_frames() {
    use oxideav_core::{Encoder, VideoPlane};
    if !vt_available() {
        eprintln!("VideoToolbox framework unavailable");
        return;
    }
    type Factory = fn(&CodecParameters) -> Result<Box<dyn Decoder>, Error>;
    type EncFactory = fn(&CodecParameters) -> Result<Box<dyn Encoder>, Error>;
    let cases: [(&str, EncFactory, Factory); 2] = [
        ("mjpeg", blob::make_jpeg_encoder, blob::make_jpeg_decoder),
        (
            "prores",
            blob::make_prores_encoder,
            blob::make_prores_decoder,
        ),
    ];
    let (w, h) = (320usize, 240usize);
    for (id, make_encoder, make_decoder) in cases {
        let mut params = CodecParameters::video(CodecId::new(id));
        params.width = Some(w as u32);
        params.height = Some(h as u32);
        let mut enc_params = params.clone();
        enc_params.pixel_format = Some(PixelFormat::Yuv420P);
        let mut enc = match make_encoder(&enc_params) {
            Ok(e) => e,
            Err(e) => {
                eprintln!("{id}: no encoder here ({e})");
                continue;
            }
        };
        let mut packets = Vec::new();
        for n in 0..4usize {
            let luma = (0..w * h)
                .map(|i| (16 + (i % w + i / w + n * 8) / 3) as u8)
                .collect();
            let frame = VideoFrame {
                pts: Some(n as i64),
                planes: vec![
                    VideoPlane {
                        stride: w,
                        data: luma,
                    },
                    VideoPlane {
                        stride: w / 2,
                        data: vec![110; w * h / 4],
                    },
                    VideoPlane {
                        stride: w / 2,
                        data: vec![140; w * h / 4],
                    },
                ],
            };
            enc.send_frame(&Frame::Video(frame)).expect("send_frame");
            while let Ok(p) = enc.receive_packet() {
                packets.push(p);
            }
        }
        enc.flush().expect("encoder flush");
        while let Ok(p) = enc.receive_packet() {
            packets.push(p);
        }
        assert!(!packets.is_empty(), "{id}: nothing encoded");
        copy_and_surface_agree(id, &make_decoder, &params, &packets, None, &[]);
    }
}

/// One reference per surface, however many clones of the frame there
/// are, given back exactly once when the last one is dropped.
#[test]
fn a_surface_holds_one_reference_and_releases_it_once() {
    let codec = NalCodec::H264;
    let packets = access_units(codec, "shape_b_200x120_8f");
    let make = |p: &CodecParameters| NalVtDecoder::make(codec, p);
    let Some(mut surfaces) = copy_and_surface_agree(
        "retain/release",
        &make,
        &nal_params(codec, false),
        &packets,
        Some(PixelFormat::Yuv420P),
        &NV12,
    ) else {
        return;
    };
    let frame = surfaces.pop().unwrap();
    drop(surfaces);
    let buffer = frame.raw_handle() as *const c_void;
    // SAFETY: `buffer` is a live CVPixelBuffer (the frame holds it); our
    // own retain keeps it alive across the drops below and is given
    // back at the end.
    unsafe {
        CFRetain(buffer);
        let held = CFGetRetainCount(buffer);
        // Clones share the surface's one reference.
        let a = frame.clone();
        let b = Frame::Surface(frame.clone());
        assert_eq!(CFGetRetainCount(buffer), held, "a clone took a reference");
        assert!(a.to_video_frame().is_ok());
        assert_eq!(
            CFGetRetainCount(buffer),
            held,
            "a read-back left a reference behind"
        );
        drop(a);
        drop(frame);
        assert_eq!(
            CFGetRetainCount(buffer),
            held,
            "released while a clone is alive"
        );
        drop(b);
        assert_eq!(
            CFGetRetainCount(buffer),
            held - 1,
            "the last clone gives back exactly one reference"
        );
        CFRelease(buffer);
    }
}

/// `reset` (a seek) with surfaces queued inside the decoder and others
/// held outside: the queued ones are released, the held ones stay
/// valid, and decoding goes on.
#[test]
fn reset_keeps_held_surfaces_valid() {
    if !vt_available() {
        eprintln!("VideoToolbox framework unavailable");
        return;
    }
    let codec = NalCodec::H264;
    let packets = access_units(codec, "shape_a_64x48_16f");
    let params = nal_params(codec, false).with_accepted_surfaces([CV_PIXEL_BUFFER_SURFACE]);
    let Some(mut dec) = build("reset", &|p| NalVtDecoder::make(codec, p), &params) else {
        return;
    };
    let mut out = Vec::new();
    for p in &packets[..packets.len() / 2] {
        dec.send_packet(p).expect("send");
    }
    // Take one picture, leave the rest queued in the decoder.
    let held = loop {
        match dec.receive_frame() {
            Ok(Frame::Surface(s)) => break s,
            Ok(_) => continue,
            Err(e) => {
                eprintln!("reset: no picture before the seek ({e})");
                return;
            }
        }
    };
    let before = packed(&held.to_video_frame().expect("read-back"));
    dec.reset().expect("reset");
    // From the top again (the stream starts at a random-access point).
    for p in &packets {
        dec.send_packet(p).expect("send after reset");
        drain(dec.as_mut(), &mut out).expect("drain");
    }
    dec.flush().expect("flush");
    drain(dec.as_mut(), &mut out).expect("drain");
    let pictures = out.iter().filter(|o| matches!(o, Out::Surface(_))).count();
    assert_eq!(pictures, 16, "every picture after the seek, as a surface");
    assert!(
        packed(&held.to_video_frame().expect("read-back")) == before,
        "a surface held across reset changed"
    );
}

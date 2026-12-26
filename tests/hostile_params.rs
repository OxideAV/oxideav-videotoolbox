//! Hostile and odd parameter sets must end in a typed error.
//!
//! A decoder built on a configuration record refuses bad sets at
//! construction, and one fed in-band sets refuses them on the packet —
//! in both cases as `InvalidData` (the stream syntax rules them out,
//! decided without calling the OS) or `Unsupported` (the syntax is fine,
//! this system does not take them), so a caller can report the failure
//! precisely or move on to another decoder. Never an untyped error.
//!
//! The `hvcC` records are reduced from HEIF fuzz-corpus inputs (the
//! item's configuration record, nothing else).

#![cfg(all(any(target_os = "macos", target_os = "ios"), feature = "registry"))]

mod common;

use common::{fixture, vt_available};
use oxideav_core::{CodecId, CodecParameters, Decoder, Error, Packet, TimeBase};
use oxideav_videotoolbox::decoder::{H264VtDecoder, HevcVtDecoder, NalCodec, ParamSets};

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

/// `hvcC` whose SPS codes `log2_max_pic_order_cnt_lsb_minus4 = 296`.
const HVCC_POC_BITS_296: &str = "0101600000000000000000001ef000fcfdf8f800000f03600001001840010c01ffff01600000030090000003000003001e968090610001002942010101600000030090000003000003001ea0308185804a5a6b96929b8683020002bf200002bf201062000100074401c172b42240";

/// The same record with bytes of the SPS moved so `CtbLog2SizeY` is 3.
fn hvcc_ctb_log2_3() -> Vec<u8> {
    let mut r = hex(HVCC_POC_BITS_296);
    r[79..86].copy_from_slice(&[0x96, 0x5a, 0xff, 0xff, 0x6b, 0x9b, 0x80]);
    r
}

/// A record whose SPS passes the syntax check but which VideoToolbox
/// refuses (`general_profile_compatibility` bytes overwritten).
fn hvcc_odd_but_parsable() -> Vec<u8> {
    let mut r = hex(HVCC_POC_BITS_296);
    r[62] = 0xff;
    r[63] = 0xfa;
    r[79..86].copy_from_slice(&[0x96, 0x5a, 0x92, 0x4a, 0x6b, 0x9b, 0x80]);
    r
}

fn params(codec: &str, extradata: Vec<u8>) -> CodecParameters {
    let mut p = CodecParameters::video(CodecId::new(codec));
    p.extradata = extradata;
    p
}

fn make(codec: NalCodec, extradata: Vec<u8>) -> Result<Box<dyn Decoder>, Error> {
    match codec {
        NalCodec::Hevc => HevcVtDecoder::make(&params("h265", extradata)),
        NalCodec::H264 => H264VtDecoder::make(&params("h264", extradata)),
        _ => unreachable!(),
    }
}

fn kind(r: &Result<Box<dyn Decoder>, Error>) -> String {
    match r {
        Ok(_) => "Ok".into(),
        Err(e) => format!("{e:?}"),
    }
}

fn is_typed(e: &Error) -> bool {
    matches!(
        e,
        Error::InvalidData(_) | Error::Unsupported(_) | Error::ResourceExhausted(_)
    )
}

#[test]
fn corpus_records_with_out_of_range_sps_are_invalid_data() {
    if !vt_available() {
        return;
    }
    for (what, rec) in [
        ("poc bits 296", hex(HVCC_POC_BITS_296)),
        ("CtbLog2SizeY 3", hvcc_ctb_log2_3()),
    ] {
        let r = make(NalCodec::Hevc, rec);
        assert!(
            matches!(r, Err(Error::InvalidData(_))),
            "{what}: expected InvalidData at construction, got {}",
            kind(&r)
        );
    }
}

#[test]
fn corpus_record_the_os_refuses_is_typed() {
    if !vt_available() {
        return;
    }
    let r = make(NalCodec::Hevc, hvcc_odd_but_parsable());
    eprintln!("hostile_params: odd-but-parsable record: {}", kind(&r));
    match r {
        // A system that takes the sets is fine too.
        Ok(_) => {}
        Err(e) => assert!(is_typed(&e), "untyped: {e:?}"),
    }
}

/// Annex-B configuration (start-code prefixed VPS / SPS / PPS) with the
/// SPS cut short.
#[test]
fn truncated_sps_is_invalid_data() {
    if !vt_available() {
        return;
    }
    let rec = hex(HVCC_POC_BITS_296);
    let ps = ParamSets::from_extradata(NalCodec::Hevc, &rec).expect("record framing");
    let mut annex_b = Vec::new();
    for (slot, set) in ps.sets.iter().enumerate() {
        let nal = &set[0];
        let keep = if slot == 1 { 12 } else { nal.len() };
        annex_b.extend_from_slice(&[0, 0, 0, 1]);
        annex_b.extend_from_slice(&nal[..keep]);
    }
    let r = make(NalCodec::Hevc, annex_b);
    assert!(
        matches!(r, Err(Error::InvalidData(_))),
        "expected InvalidData, got {}",
        kind(&r)
    );

    // H.264: an avcC whose only SPS is two bytes long.
    let avcc = vec![
        1, 0x42, 0x00, 0x1e, 0xff, 0xe1, 0, 2, 0x67, 0x42, 1, 0, 4, 0x68, 0xce, 0x3c, 0x80,
    ];
    let r = make(NalCodec::H264, avcc);
    assert!(
        matches!(r, Err(Error::InvalidData(_))),
        "h264: expected InvalidData, got {}",
        kind(&r)
    );
}

/// The same refusal when the sets arrive in the stream instead of in a
/// configuration record.
#[test]
fn in_band_hostile_sets_fail_the_packet_typed() {
    if !vt_available() {
        return;
    }
    let ps = ParamSets::from_extradata(NalCodec::Hevc, &hex(HVCC_POC_BITS_296)).unwrap();
    let mut au = Vec::new();
    for set in &ps.sets {
        au.extend_from_slice(&[0, 0, 0, 1]);
        au.extend_from_slice(&set[0]);
    }
    // An IDR slice NAL header with a few payload bytes.
    au.extend_from_slice(&[0, 0, 0, 1, 0x26, 0x01, 0xaf, 0x09, 0x80]);
    let mut dec = make(NalCodec::Hevc, Vec::new()).expect("decoder without configuration");
    let r = dec.send_packet(&Packet::new(0, TimeBase::new(1, 25), au));
    assert!(
        matches!(r, Err(Error::InvalidData(_))),
        "expected InvalidData, got {r:?}"
    );
}

/// Every single-byte corruption of a real stream's SPS either still
/// opens a decoder or is refused typed — for both codecs.
#[test]
fn sps_byte_corruptions_never_fail_untyped() {
    if !vt_available() {
        return;
    }
    for (codec, file) in [
        (NalCodec::Hevc, "x265_48x32_12f.hevc"),
        (NalCodec::H264, "x264_48x32_12f.h264"),
    ] {
        let stream = std::fs::read(fixture(file)).unwrap();
        let ps = ParamSets::from_extradata(codec, &stream).expect("parameter sets");
        let (mut ok, mut invalid, mut unsupported) = (0, 0, 0);
        let sps_len = ps.sets[1][0].len();
        for at in 1..sps_len {
            for flip in [0x01u8, 0x10, 0x80, 0xff] {
                let mut annex_b = Vec::new();
                for (slot, set) in ps.sets.iter().enumerate() {
                    let Some(nal) = set.first() else { continue };
                    let mut nal = nal.clone();
                    if slot == 1 {
                        nal[at] ^= flip;
                    }
                    annex_b.extend_from_slice(&[0, 0, 0, 1]);
                    annex_b.extend_from_slice(&nal);
                }
                match make(codec, annex_b) {
                    Ok(_) => ok += 1,
                    Err(Error::InvalidData(_)) => invalid += 1,
                    Err(Error::Unsupported(_)) => unsupported += 1,
                    Err(e) => panic!("{file}: SPS byte {at} ^ {flip:#04x}: untyped {e:?}"),
                }
            }
        }
        eprintln!(
            "hostile_params: {file}: {} corruptions: {ok} open, {invalid} invalid data, \
             {unsupported} unsupported",
            (sps_len - 1) * 4
        );
    }
}

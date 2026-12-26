//! NAL-stream front end of the H.264 / HEVC / VVC decoders.
//!
//! VideoToolbox decodes whole access units and returns the pictures in
//! *decode* order, so the bridge has to know, without decoding, where a
//! picture starts, where decoding can start, and where each picture
//! belongs in display order. Every syntax element behind those answers
//! is read by `oxideav-bitstream`; nothing in these decoders reads a
//! parameter set, a slice header, a configuration record or a start
//! code itself. This module drives the shared parsers:
//!
//! * framing — `h264::stream::nal_units` for Annex B,
//!   `nal::walk_length_prefixed` for length-prefixed samples;
//! * configuration records — `h264::avcc`, `hevc::hvcc`, `h266::vvcc`;
//! * pictures — the stream parsers (`H264Parser`, `HevcParser`,
//!   `VvcParser`) report each NAL unit and the first slice of each
//!   picture; the order count comes from `h264::poc` (types 0 / 1 / 2,
//!   `memory_management_control_operation` 5 included), `hevc::dpb`
//!   (`NoRaslOutputFlag`, RASL pictures to pass over) and `h266::poc`;
//!   a slice the parser cannot read (its parameter sets are missing or
//!   refused) still opens its picture where `nal::NalCodec::starts_picture`
//!   says so;
//! * stream description — size after cropping, sample layout, colour
//!   signal and reorder depth from the parsed sequence parameter sets.

use oxideav_bitstream::nal::{NalCodec as Syntax, ParameterSetKind, walk_length_prefixed};
use oxideav_bitstream::{BitstreamError, h264, h266, hevc};
use oxideav_core::{ColorSignal, PixelFormat};

/// Which of the NAL-stream codecs a decoder drives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum NalCodec {
    H264,
    Hevc,
    Vvc,
}

impl NalCodec {
    pub(crate) fn id(self) -> &'static str {
        match self {
            NalCodec::H264 => "h264",
            NalCodec::Hevc => "h265",
            NalCodec::Vvc => "h266",
        }
    }

    /// The codec as `oxideav-bitstream` names it.
    pub(crate) fn syntax(self) -> Syntax {
        match self {
            NalCodec::H264 => Syntax::H264,
            NalCodec::Hevc => Syntax::Hevc,
            NalCodec::Vvc => Syntax::Vvc,
        }
    }

    /// NAL unit type of `nal` (`None` for a unit shorter than its header).
    pub fn nal_type(self, nal: &[u8]) -> Option<u8> {
        self.syntax().nal_unit_type(nal)
    }

    /// `true` for a VCL (coded slice) NAL unit type.
    pub fn is_vcl(self, nal_type: u8) -> bool {
        self.syntax().is_vcl(nal_type)
    }

    /// `true` when `nal` (header included) opens a coded picture, by its
    /// own first syntax element: an H.264 slice with `first_mb_in_slice`
    /// 0 (§7.3.3), an H.265 slice segment with
    /// `first_slice_segment_in_pic_flag` set (§7.3.6.1), an H.266
    /// picture header unit or a slice that carries its picture header
    /// (§7.3.7). `false` for every other unit.
    pub fn starts_picture(self, nal: &[u8]) -> bool {
        self.syntax().starts_picture(nal)
    }

    /// `true` for the non-VCL NAL unit types that may only precede the
    /// first VCL NAL unit of an access unit, in the base layer (H.264
    /// §7.4.1.2.3, H.265 §7.4.2.4.4, H.266 §7.4.2.4.3).
    pub fn starts_access_unit(self, nal_type: u8) -> bool {
        // The header of a base-layer unit of that type, for the test
        // that reads units.
        let header = match self {
            NalCodec::H264 => [nal_type & 0x1F, 0],
            NalCodec::Hevc => [(nal_type & 0x3F) << 1, 1],
            NalCodec::Vvc => [0, (nal_type & 0x1F) << 3 | 1],
        };
        let syntax = self.syntax();
        syntax.starts_access_unit(&header[..syntax.header_len()])
    }

    /// The parameter-set kind of a NAL unit, if it is one.
    pub(crate) fn parameter_set_kind(self, nal: &[u8]) -> Option<ParameterSetKind> {
        let syntax = self.syntax();
        syntax.parameter_set_kind(syntax.nal_unit_type(nal)?)
    }
}

/// Index of a parameter-set kind in [`ParamSets::sets`]: VPS, SPS, PPS.
pub(crate) fn slot(kind: ParameterSetKind) -> usize {
    match kind {
        ParameterSetKind::Vps => 0,
        ParameterSetKind::Sps => 1,
        _ => 2,
    }
}

// ─────────────────────────── Framing ─────────────────────────────────────────

/// The NAL units of an Annex B byte stream (start codes and trailing
/// zero bytes removed).
#[doc(hidden)]
pub fn annex_b_nals(buf: &[u8]) -> Vec<&[u8]> {
    h264::stream::nal_units(buf)
}

/// `true` when `buf` starts with an Annex B start code (3- or 4-byte).
#[doc(hidden)]
pub fn starts_with_start_code(buf: &[u8]) -> bool {
    buf.starts_with(&[0, 0, 1]) || buf.starts_with(&[0, 0, 0, 1])
}

/// NAL units of one packet in whichever framing it uses. A length prefix
/// can look like a start code (`00 00 01 xx` is a 4-byte length of
/// 256–511 bytes), so when a configuration record declared the sample
/// length size the length-prefixed reading wins whenever it consumes
/// the packet exactly; without a record a start code means Annex B and
/// anything else is read with 4-byte lengths. A sample cut short keeps
/// the NAL units that arrived whole: the walk ends at the first length
/// that overruns the packet.
#[doc(hidden)]
pub fn packet_nals(buf: &[u8], length_size: Option<usize>) -> Vec<&[u8]> {
    let prefixed = |size: usize| {
        let mut walk = walk_length_prefixed(buf, size);
        walk.nals.retain(|nal| !nal.is_empty());
        (walk.is_complete(), walk.nals)
    };
    match length_size {
        Some(size) => {
            let (complete, nals) = prefixed(size);
            if complete && !nals.is_empty() {
                return nals;
            }
            // In-band Annex B data under a declared length size, or a
            // sample cut short.
            let annex_b = annex_b_nals(buf);
            if annex_b.is_empty() { nals } else { annex_b }
        }
        None if starts_with_start_code(buf) => annex_b_nals(buf),
        None => prefixed(4).1,
    }
}

// ─────────────────────────── Configuration records ───────────────────────────

/// Parameter sets and sample NAL length size read from a codec
/// configuration record (`avcC` / `hvcC` / `vvcC`) or from Annex-B
/// extradata, as they came: nothing is checked beyond the framing.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
#[doc(hidden)]
pub struct ParamSets {
    /// `[VPS, SPS, PPS]` NAL units (VPS stays empty for H.264).
    pub sets: [Vec<Vec<u8>>; 3],
    /// `lengthSizeMinusOne + 1` of the record, when one was parsed.
    pub length_size: Option<usize>,
    /// The `vvcC` record the sets came from: it also states profile,
    /// tier and level.
    pub vvcc: Option<Vec<u8>>,
}

impl ParamSets {
    /// At least one SPS and one PPS.
    pub fn is_complete(&self) -> bool {
        !self.sets[1].is_empty() && !self.sets[2].is_empty()
    }

    /// The sets in the order a decoder needs them: VPS, SPS, PPS.
    pub(crate) fn iter(&self) -> impl Iterator<Item = &[u8]> {
        self.sets.iter().flatten().map(Vec::as_slice)
    }

    /// Read `extradata`: an `avcC` record (ISO/IEC 14496-15 §5.3.3.1.2),
    /// an `hvcC` record (§8.3.3.1.2), a `vvcC` record (§11.2.4.2, with
    /// or without the version / flags word of its box), or Annex-B-framed
    /// parameter sets. `None` when nothing usable was found.
    pub fn from_extradata(codec: NalCodec, extradata: &[u8]) -> Option<Self> {
        let mut ps = ParamSets::default();
        // A set of the base layer goes to the slot of its kind, once,
        // and no more of them than the standard has ids: extradata
        // cannot make this grow or search without bound either.
        let file = |ps: &mut ParamSets, nal: &[u8]| {
            if let Some(kind) = codec.parameter_set_kind(nal)
                && codec.syntax().layer_id(nal) == Some(0)
            {
                let held = &mut ps.sets[slot(kind)];
                if held.len() < codec.syntax().id_count(kind) && !held.iter().any(|h| h == nal) {
                    held.push(nal.to_vec());
                }
            }
        };
        if extradata.is_empty() {
            return None;
        }
        if starts_with_start_code(extradata) {
            for nal in annex_b_nals(extradata) {
                file(&mut ps, nal);
            }
            return ps.is_complete().then_some(ps);
        }
        match codec {
            NalCodec::H264 => {
                let record = h264::avcc::AvcDecoderConfigurationRecord::parse(extradata).ok()?;
                ps.length_size = Some(record.length_size());
                // The record says which is which; a unit of another type
                // is for the syntax check to refuse, not to lose here.
                ps.sets[1].extend(record.sequence_parameter_sets().map(<[u8]>::to_vec));
                ps.sets[2].extend(record.picture_parameter_sets().map(<[u8]>::to_vec));
            }
            NalCodec::Hevc => {
                let record = hevc::hvcc::HevcDecoderConfigurationRecord::parse(extradata).ok()?;
                ps.length_size = Some(record.length_size());
                for unit in record.nal_units() {
                    file(&mut ps, unit.nal);
                }
            }
            NalCodec::Vvc => {
                let record =
                    h266::vvcc::VvcDecoderConfigurationRecord::parse_record_or_box(extradata)
                        .ok()?;
                ps.length_size = Some(record.length_size());
                ps.vvcc = Some(record.record.to_vec());
                for unit in record.nal_units() {
                    file(&mut ps, unit.nal);
                }
            }
        }
        ps.is_complete().then_some(ps)
    }
}

/// A `vvcC` record without a profile / tier / level block for
/// `nal_units` (two-byte header first), announcing 4-byte lengths.
pub(crate) fn build_vvcc(nal_units: &[&[u8]]) -> Result<Vec<u8>, BitstreamError> {
    h266::vvcc::write_vvcc(4, false, nal_units)
}

// ─────────────────────────── Stream description ──────────────────────────────

/// What a sequence parameter set says about the pictures that use it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct SpsFacts {
    /// Planar label of the coded layout (`None` for one the core enum
    /// does not name).
    pub label: Option<PixelFormat>,
    /// VUI colour signal; unspecified when the VUI has none.
    pub color: ColorSignal,
    /// Picture size after cropping (H.264 §7.4.2.1.1 frame cropping,
    /// H.265 §7.4.3.2.1 / H.266 §7.4.3.4 conformance window).
    pub size: Option<(u32, u32)>,
    /// H.264 `frame_mbs_only_flag` 0: fields and field macroblocks are
    /// allowed.
    pub field_coding: bool,
}

/// Parse an SPS NAL unit (header included) and state its facts.
pub(crate) fn sps_facts(codec: NalCodec, nal: &[u8]) -> Result<SpsFacts, BitstreamError> {
    let color = |description: Option<(u8, u8, u8, bool)>| match description {
        Some((primaries, transfer, matrix, full_range)) => {
            ColorSignal::from_code_points(primaries, transfer, matrix, full_range)
        }
        None => ColorSignal::unspecified(),
    };
    let size = |width: u32, height: u32| (width > 0 && height > 0).then_some((width, height));
    Ok(match codec {
        NalCodec::H264 => {
            let s = h264::parse_sps_nal(nal)?;
            SpsFacts {
                label: layout_label(
                    s.chroma_format_idc.into(),
                    u32::from(s.bit_depth_luma_minus8) + 8,
                ),
                color: color(s.vui.as_ref().and_then(|v| v.colour_description())),
                size: size(s.display_width(), s.display_height()),
                field_coding: !s.frame_mbs_only_flag,
            }
        }
        NalCodec::Hevc => {
            // The general syntax: a set with a multilayer, 3D or screen
            // content extension describes its pictures all the same.
            let s = hevc::parse_sps_nal_general(nal)?;
            SpsFacts {
                label: layout_label(
                    s.chroma_format_idc.into(),
                    u32::from(s.bit_depth_luma_minus8) + 8,
                ),
                color: color(s.vui.as_ref().and_then(|v| v.colour_description())),
                size: size(s.display_width(), s.display_height()),
                field_coding: false,
            }
        }
        NalCodec::Vvc => {
            let s = h266::parse_sps(nal)?;
            let vui = s.vui().and_then(Result::ok);
            SpsFacts {
                label: layout_label(s.sps_chroma_format_idc.into(), s.bit_depth()),
                color: color(vui.and_then(|v| v.colour_description())),
                size: s.cropped_width().zip(s.cropped_height()),
                field_coding: false,
            }
        }
    })
}

/// Planar label of a (chroma_format_idc, bit depth) pair.
pub(crate) fn layout_label(chroma_format_idc: u32, bit_depth: u32) -> Option<PixelFormat> {
    use PixelFormat as P;
    Some(match (chroma_format_idc, bit_depth) {
        (0, 8) => P::Gray8,
        (0, 10) => P::Gray10Le,
        (0, 12) => P::Gray12Le,
        (1, 8) => P::Yuv420P,
        (1, 10) => P::Yuv420P10Le,
        (1, 12) => P::Yuv420P12Le,
        (2, 8) => P::Yuv422P,
        (2, 10) => P::Yuv422P10Le,
        (2, 12) => P::Yuv422P12Le,
        (3, 8) => P::Yuv444P,
        (3, 10) => P::Yuv444P10Le,
        (3, 12) => P::Yuv444P12Le,
        _ => return None,
    })
}

// ─────────────────────────── Pictures ────────────────────────────────────────

/// Largest decoded picture buffer of the three standards, in frames
/// (H.264 §A.3.1, H.265 §A.4.2, H.266 §A.4.2): the reorder depth never
/// exceeds it.
const MAX_REORDER_DEPTH: u32 = 16;

/// Bytes of a slice NAL unit handed to the slice-header parsers first.
/// Headers are a few dozen bytes; one that does not fit (many entry
/// points) is read again from the whole unit.
const SLICE_HEAD: usize = 2048;

/// One field of a frame coded as two pictures (H.264 `field_pic_flag`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct CodedField {
    pub bottom: bool,
    pub reference: bool,
    pub frame_num: u32,
    /// IDR pictures and those with MMCO 5 only come as first fields.
    pub starts_sequence: bool,
}

impl CodedField {
    /// Whether `next`, the following picture in decoding order, is the
    /// other field of this one's frame: opposite parity and the same
    /// `frame_num` (H.264 §3.30, §3.31). A reference field followed by a
    /// non-reference one is accepted too: a new frame would have another
    /// `frame_num` (§7.4.3).
    pub fn is_completed_by(&self, next: &CodedField) -> bool {
        self.bottom != next.bottom
            && self.frame_num == next.frame_num
            && (self.reference || !next.reference)
            && !next.starts_sequence
    }
}

/// Where a picture belongs in display order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PictureOrder {
    /// Picture order count within the coded video sequence.
    pub count: i64,
    /// The picture starts a coded video sequence: counts before and
    /// after it are unrelated, and every earlier picture is output
    /// first (H.264 §C.4.4, H.265 §8.3.1, H.266 §8.3.1).
    pub starts_sequence: bool,
    /// A RASL picture of the IRAP picture decoding started at: what it
    /// refers to is missing, it is neither decoded nor output (H.265
    /// §8.3.3, H.266 §8.3.1).
    pub skip: bool,
    /// The picture is one field of a frame.
    pub field: Option<CodedField>,
    /// Id of the SPS the picture refers to.
    pub sps_id: u8,
    /// Reorder depth of that SPS, and whether the stream states it (as
    /// opposed to the upper bound of its level).
    pub depth: usize,
    pub depth_is_exact: bool,
}

/// The coded picture of a [`Unit`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PictureStart {
    /// Decoding can start here: an IDR picture or a recovery point SEI
    /// message (H.264 §D.2.8), an H.265 IRAP picture, an H.266 IRAP or
    /// GDR picture.
    pub random_access: bool,
    /// `None` when the slice header could not be read: the picture is
    /// then output in decode order.
    pub order: Option<PictureOrder>,
}

/// One coded picture with the NAL units that precede it, or a run of
/// NAL units without a picture.
#[derive(Clone, Debug, Default)]
pub(crate) struct Unit<'a> {
    /// The NAL units in stream order; `true` marks a parameter set.
    pub nals: Vec<(bool, &'a [u8])>,
    pub picture: Option<PictureStart>,
}

/// The first slice of a picture, as its stream parser read it.
enum Slice {
    H264(Box<h264::stream::H264Slice>),
    Hevc(Box<hevc::stream::HevcSlice>),
    Vvc(Box<h266::stream::VvcSlice>),
}

impl Slice {
    fn first_of_picture(&self) -> bool {
        match self {
            Slice::H264(s) => s.first_of_picture,
            Slice::Hevc(s) => s.first_of_picture,
            Slice::Vvc(s) => s.first_of_picture,
        }
    }
}

/// What a NAL unit is to the access-unit walk.
enum Seen {
    /// A parameter set (the stream parser has it).
    Set,
    /// A non-VCL unit that can only precede the first VCL unit of a
    /// picture (H.264 §7.4.1.2.3, H.265 §7.4.2.4.4, H.266 §7.4.2.4.3).
    Start,
    /// A VCL unit, with its header when the parser could read it.
    Vcl(Option<Slice>),
    /// Anything else.
    Other,
}

/// Parameter-set tables and order-count history of one codec.
enum State {
    H264 {
        parser: Box<h264::stream::H264Parser>,
        poc: h264::poc::PocState,
    },
    Hevc {
        parser: Box<hevc::stream::HevcParser>,
        dpb: hevc::dpb::HevcDpb,
    },
    Vvc {
        parser: Box<h266::stream::VvcParser>,
        poc: h266::poc::VvcPocState,
    },
}

/// The stream parser of one decoder (see the module docs).
pub(crate) struct Front {
    codec: NalCodec,
    state: State,
}

/// A slice header that ended with the bytes it was given.
fn is_truncation<T>(result: &Result<T, BitstreamError>) -> bool {
    matches!(result, Err(BitstreamError::UnexpectedEnd(_)))
}

impl Front {
    pub fn new(codec: NalCodec) -> Self {
        let state = match codec {
            NalCodec::H264 => State::H264 {
                parser: Box::default(),
                poc: h264::poc::PocState::new(),
            },
            NalCodec::Hevc => State::Hevc {
                // Sequences with SCC / multilayer / 3D extensions too:
                // the head of their slice headers has the order count.
                parser: Box::new(hevc::stream::HevcParser::new().with_extension_sequences(true)),
                dpb: hevc::dpb::HevcDpb::new(),
            },
            NalCodec::Vvc => State::Vvc {
                parser: Box::default(),
                poc: h266::poc::VvcPocState::new(),
            },
        };
        Front { codec, state }
    }

    /// Hand a parameter set to the stream parser. One it refuses only
    /// leaves the pictures that use it without an order count; the
    /// decoder's own check of the set says why.
    pub fn ingest(&mut self, nal: &[u8]) {
        match &mut self.state {
            State::H264 { parser, .. } => drop(parser.process_nal(nal)),
            State::Hevc { parser, .. } => drop(parser.process_nal(nal)),
            State::Vvc { parser, .. } => drop(parser.process_nal(nal)),
        }
    }

    /// The next IRAP (or GDR) picture starts a sequence: an end of
    /// sequence was met, or decoding starts over.
    fn end_of_sequence(&mut self) {
        match &mut self.state {
            // The next picture is an IDR picture, which says so itself.
            State::H264 { .. } => {}
            State::Hevc { dpb, .. } => dpb.end_of_sequence(),
            State::Vvc { poc, .. } => poc.end_of_sequence(),
        }
    }

    /// Classify one NAL unit, in stream order. `None` for a unit that is
    /// not for this decoder: too short for a header, or of a layer above
    /// the base layer (a second view or an alpha plane, with parameter
    /// sets of their own under the same ids).
    fn see(&mut self, nal: &[u8]) -> Option<Seen> {
        let syntax = self.codec.syntax();
        let t = syntax.nal_unit_type(nal)?;
        if syntax.layer_id(nal)? != 0 {
            return None;
        }
        if syntax.parameter_set_kind(t).is_some() {
            self.ingest(nal);
            return Some(Seen::Set);
        }
        let vcl = syntax.is_vcl(t);
        let head = &nal[..nal.len().min(SLICE_HEAD)];
        Some(match &mut self.state {
            State::H264 { parser, .. } => {
                use h264::stream::H264Event as E;
                let mut event = parser.process_nal(if vcl { head } else { nal });
                if vcl && head.len() < nal.len() && is_truncation(&event) {
                    event = parser.process_nal(nal);
                }
                match event {
                    Ok(E::Slice(slice)) => Seen::Vcl(Some(Slice::H264(slice))),
                    _ if vcl => Seen::Vcl(None),
                    Ok(E::AccessUnitStart(_)) => Seen::Start,
                    _ => Seen::Other,
                }
            }
            State::Hevc { parser, dpb } => {
                use hevc::stream::HevcEvent as E;
                let mut event = parser.process_nal(if vcl { head } else { nal });
                if vcl && head.len() < nal.len() && is_truncation(&event) {
                    event = parser.process_nal(nal);
                }
                match event {
                    Ok(E::Slice(slice)) => Seen::Vcl(Some(Slice::Hevc(slice))),
                    _ if vcl => Seen::Vcl(None),
                    Ok(E::AccessUnitStart(_)) => Seen::Start,
                    Ok(E::EndOfSequence | E::EndOfBitstream) => {
                        dpb.end_of_sequence();
                        Seen::Other
                    }
                    _ => Seen::Other,
                }
            }
            State::Vvc { parser, poc } => {
                use h266::stream::VvcEvent as E;
                // The parser reads the head of a slice only.
                match parser.process_nal(nal) {
                    Ok(E::Slice(slice)) => Seen::Vcl(Some(Slice::Vvc(slice))),
                    _ if vcl => Seen::Vcl(None),
                    // A picture header unit opens a picture whether or
                    // not its parameter sets are there to read it.
                    _ if t == h266::NAL_TYPE_PH => Seen::Start,
                    Ok(E::AccessUnitStart(_)) => Seen::Start,
                    Ok(E::EndOfSequence | E::EndOfBitstream) => {
                        poc.end_of_sequence();
                        Seen::Other
                    }
                    _ => Seen::Other,
                }
            }
        })
    }

    /// Count the picture that starts with the VCL unit `nal`. `restart`:
    /// decoding starts over at the next picture it can start at, as at
    /// the head of a stream. `recovery_point`: such an SEI message came
    /// with the picture.
    fn begin(
        &mut self,
        nal: &[u8],
        slice: Option<&Slice>,
        restart: bool,
        recovery_point: bool,
    ) -> PictureStart {
        let nal_type = self.codec.nal_type(nal).unwrap_or_default();
        // By type alone when the header is unread (H.264 Table 7-1,
        // H.265 Table 7-1: IRAP types 16..=23, H.266 Table 5).
        let random_access = match self.codec {
            NalCodec::H264 => nal_type == h264::NAL_TYPE_IDR || recovery_point,
            NalCodec::Hevc => (16..=23).contains(&nal_type),
            NalCodec::Vvc => {
                (h266::NAL_TYPE_IDR_W_RADL..=h266::NAL_TYPE_RSV_IRAP_11).contains(&nal_type)
            }
        };
        if restart && random_access {
            self.end_of_sequence();
        }
        let order = slice.and_then(|slice| self.order(slice));
        PictureStart {
            random_access,
            order,
        }
    }

    /// Order count of the picture whose first slice is `slice`, moving
    /// the history on to it.
    fn order(&mut self, slice: &Slice) -> Option<PictureOrder> {
        match (&mut self.state, slice) {
            (State::H264 { parser, poc }, Slice::H264(slice)) => {
                let (sps, _) = parser.active(slice)?;
                let h = &slice.header;
                let counts = poc.derive(sps, h).ok()?;
                let mmco5 = h.has_mmco5();
                poc.finish(sps, h, &counts, mmco5);
                let count = if mmco5 {
                    // §8.2.1: its own count is taken off, and what
                    // follows counts from there.
                    counts
                        .after_mmco5(h264::poc::PictureStructure::of(h))
                        .pic_order_cnt
                } else {
                    counts.pic_order_cnt
                };
                // Either way every earlier picture is output first.
                let starts_sequence = h.is_idr() || mmco5;
                // §8.2.1.3: with type 2 the output order is the decoding
                // order.
                let (depth, depth_is_exact) = match sps.pic_order_cnt_type {
                    2 => (0, true),
                    _ => sps.max_num_reorder_frames(),
                };
                Some(PictureOrder {
                    count: count.into(),
                    starts_sequence,
                    skip: false,
                    field: h.field_pic_flag.then_some(CodedField {
                        bottom: h.bottom_field_flag,
                        reference: h.nal_ref_idc != 0,
                        // §7.4.3: inferred to be 0 after MMCO 5.
                        frame_num: if mmco5 { 0 } else { h.frame_num },
                        starts_sequence,
                    }),
                    sps_id: slice.sps_id,
                    depth: depth.min(MAX_REORDER_DEPTH) as usize,
                    depth_is_exact,
                })
            }
            (State::Hevc { parser, dpb }, Slice::Hevc(slice)) => {
                let (sps, _) = parser.active(slice)?;
                let picture = dpb.begin_picture(sps, &slice.header).ok()?;
                if !picture.skip {
                    // Nothing is decoded here: the picture is a
                    // reference for the counts of the next ones at once.
                    dpb.finish_picture().ok()?;
                }
                Some(PictureOrder {
                    count: picture.poc.into(),
                    starts_sequence: picture.irap && picture.no_rasl_output_flag,
                    skip: picture.skip,
                    // H.265 fields are pictures of their own (§D.3.3).
                    field: None,
                    sps_id: slice.sps_id,
                    depth: sps.sps_max_num_reorder_pics.min(MAX_REORDER_DEPTH) as usize,
                    depth_is_exact: true,
                })
            }
            (State::Vvc { parser, poc }, Slice::Vvc(slice)) => {
                let sps = parser.sps(slice.sps_id)?;
                let counts = poc
                    .next(
                        sps,
                        slice.nal_unit_type,
                        slice.temporal_id,
                        &slice.picture_header,
                    )
                    .ok()?;
                let stated = sps.max_num_reorder_pics();
                Some(PictureOrder {
                    count: counts.pic_order_cnt_val,
                    starts_sequence: counts.starts_sequence,
                    skip: counts.skipped_rasl,
                    field: None,
                    sps_id: slice.sps_id,
                    // Else the VPS has the depth: the largest there is.
                    depth: stated.unwrap_or(MAX_REORDER_DEPTH).min(MAX_REORDER_DEPTH) as usize,
                    depth_is_exact: stated.is_some(),
                })
            }
            _ => None,
        }
    }
}

/// Walk over the NAL units of one packet, one coded picture at a time.
///
/// A picture ends where the stream parser reports the first slice of the
/// next one, or a NAL unit that can only precede a picture. A VCL unit
/// whose header the parser cannot read (no parameter sets for it) opens
/// a picture when its own first syntax element says so
/// (`nal::NalCodec::starts_picture`).
pub(crate) struct Units<'a> {
    nals: std::vec::IntoIter<&'a [u8]>,
    /// The NAL unit that ended the last unit: the first of the next.
    ahead: Option<(&'a [u8], Seen)>,
}

impl<'a> Units<'a> {
    pub fn new(nals: Vec<&'a [u8]>) -> Self {
        Units {
            nals: nals.into_iter(),
            ahead: None,
        }
    }

    /// The next unit. Parameter sets reach `front` as they are met; the
    /// caller files them before it decodes the unit's picture. `restart`
    /// as for [`Front::begin`].
    pub fn next(&mut self, front: &mut Front, restart: bool) -> Option<Unit<'a>> {
        let mut unit = Unit::default();
        let mut recovery_point = false;
        loop {
            let (nal, seen) = match self.ahead.take() {
                Some(ahead) => ahead,
                None => {
                    let Some(nal) = self.nals.next() else { break };
                    match front.see(nal) {
                        Some(seen) => (nal, seen),
                        None => continue,
                    }
                }
            };
            let opens_a_picture = match &seen {
                Seen::Set | Seen::Start => true,
                Seen::Vcl(Some(slice)) => slice.first_of_picture(),
                Seen::Vcl(None) => front.codec.syntax().starts_picture(nal),
                Seen::Other => false,
            };
            if unit.picture.is_some() && opens_a_picture {
                self.ahead = Some((nal, seen));
                break;
            }
            match seen {
                Seen::Set => {
                    unit.nals.push((true, nal));
                    continue;
                }
                Seen::Vcl(slice) if unit.picture.is_none() => {
                    unit.picture = Some(front.begin(nal, slice.as_ref(), restart, recovery_point));
                }
                Seen::Start if front.codec == NalCodec::H264 => {
                    recovery_point |= h264::sei::has_recovery_point(nal);
                }
                _ => {}
            }
            unit.nals.push((false, nal));
        }
        (!unit.nals.is_empty()).then_some(unit)
    }
}

/// Group NAL units into access units (one coded picture each, with the
/// non-VCL units that precede it). Parameter sets stay in place.
#[doc(hidden)]
pub fn split_access_units<'a>(codec: NalCodec, nals: &[&'a [u8]]) -> Vec<Vec<&'a [u8]>> {
    let mut front = Front::new(codec);
    let mut units = Units::new(nals.to_vec());
    std::iter::from_fn(|| units.next(&mut front, false))
        .map(|unit| unit.nals.into_iter().map(|(_, nal)| nal).collect())
        .collect()
}

/// HEVC sequence parameter sets with an extension, for the tests.
#[cfg(test)]
#[path = "../tests/common/sps_ext.rs"]
mod sps_ext;

#[cfg(test)]
mod tests {
    use super::sps_ext::{SpsExtension, stream_with_sps_extension};
    use super::*;

    const H264: &[u8] = include_bytes!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/x264_48x32_12f.h264"
    ));
    const HEVC: &[u8] = include_bytes!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/x265_48x32_12f.hevc"
    ));

    /// The pictures of a stream handed over in one piece.
    fn pictures(codec: NalCodec, stream: &[u8]) -> Vec<PictureStart> {
        let mut front = Front::new(codec);
        let mut units = Units::new(annex_b_nals(stream));
        std::iter::from_fn(|| units.next(&mut front, false))
            .filter_map(|unit| unit.picture)
            .collect()
    }

    /// Display position of each picture, from sequence and order count.
    fn display_order(pictures: &[PictureStart]) -> Vec<usize> {
        let mut period = 0;
        let mut keys: Vec<(u32, i64, usize)> = Vec::new();
        for (i, p) in pictures.iter().enumerate() {
            let order = p.order.expect("slice header read");
            period += u32::from(order.starts_sequence);
            keys.push((period, order.count, i));
        }
        keys.sort_unstable();
        let mut position = vec![0; keys.len()];
        for (at, (.., i)) in keys.into_iter().enumerate() {
            position[i] = at;
        }
        position
    }

    #[test]
    fn fixture_streams_split_into_their_pictures() {
        for (codec, stream) in [(NalCodec::H264, H264), (NalCodec::Hevc, HEVC)] {
            let nals = annex_b_nals(stream);
            let units = split_access_units(codec, &nals);
            assert_eq!(units.len(), 12, "{codec:?}");
            // Nothing is lost or moved.
            assert_eq!(units.concat(), nals, "{codec:?}");
            let pictures = pictures(codec, stream);
            assert_eq!(pictures.len(), 12, "{codec:?}");
            assert!(pictures[0].random_access, "{codec:?}");
            let first = pictures[0].order.unwrap();
            assert!(first.starts_sequence && !first.skip, "{codec:?}");
            assert!(first.depth_is_exact && first.depth >= 1, "{codec:?}");
            // B-pictures: decode order is not display order, and every
            // display position is taken once.
            let order = display_order(&pictures);
            assert_ne!(order, (0..12).collect::<Vec<_>>(), "{codec:?}");
            let mut seen = order.clone();
            seen.sort_unstable();
            assert_eq!(seen, (0..12).collect::<Vec<_>>(), "{codec:?}");
            assert_eq!(order[0], 0, "{codec:?}");
        }
    }

    /// A sequence whose SPS carries a multilayer, 3D or screen content
    /// coding extension has the pictures, order counts and description
    /// of the same sequence without it.
    #[test]
    fn hevc_sps_extensions_keep_pictures_and_order_counts() {
        let plain = pictures(NalCodec::Hevc, HEVC);
        for extension in SpsExtension::ALL {
            let stream = stream_with_sps_extension(HEVC, extension);
            let nals = annex_b_nals(&stream);
            assert_eq!(
                split_access_units(NalCodec::Hevc, &nals).len(),
                12,
                "{extension:?}"
            );
            assert_eq!(pictures(NalCodec::Hevc, &stream), plain, "{extension:?}");
            let ps = ParamSets::from_extradata(NalCodec::Hevc, &stream).expect("in-band sets");
            assert_eq!(
                sps_facts(NalCodec::Hevc, &ps.sets[1][0]).ok(),
                sps_facts(NalCodec::Hevc, annex_b_nals(HEVC)[1]).ok(),
                "{extension:?}"
            );
            assert!(sps_facts(NalCodec::Hevc, &ps.sets[1][0]).is_ok());
        }
    }

    /// Pictures whose slice headers cannot be read (their parameter
    /// sets never came) are still told apart, by the first bit of each
    /// slice; only their order is unknown.
    #[test]
    fn pictures_without_parameter_sets_are_told_apart() {
        for (codec, stream) in [(NalCodec::H264, H264), (NalCodec::Hevc, HEVC)] {
            let mut nals = annex_b_nals(stream);
            nals.retain(|nal| codec.parameter_set_kind(nal).is_none());
            let mut front = Front::new(codec);
            let mut units = Units::new(nals);
            let found: Vec<PictureStart> = std::iter::from_fn(|| units.next(&mut front, false))
                .filter_map(|unit| unit.picture)
                .collect();
            assert_eq!(found.len(), 12, "{codec:?}");
            assert!(found.iter().all(|p| p.order.is_none()), "{codec:?}");
            assert!(found[0].random_access, "{codec:?}");
        }
    }

    /// The tests of earlier releases, kept on `NalCodec`.
    #[test]
    fn picture_and_access_unit_starts_by_nal_unit() {
        assert!(NalCodec::H264.starts_picture(&[0x65, 0x88]));
        assert!(!NalCodec::H264.starts_picture(&[0x65, 0x48]));
        assert!(!NalCodec::H264.starts_picture(&[0x65]));
        assert!(NalCodec::Hevc.starts_picture(&[19 << 1, 1, 0x80]));
        assert!(!NalCodec::Hevc.starts_picture(&[19 << 1, 1, 0x40]));
        assert!(NalCodec::Vvc.starts_picture(&[0, 19 << 3 | 1]));
        for t in [6, 7, 8, 9, 14, 18] {
            assert!(NalCodec::H264.starts_access_unit(t), "{t}");
        }
        for t in [1, 5, 10, 12, 19] {
            assert!(!NalCodec::H264.starts_access_unit(t), "{t}");
        }
        for t in [32, 33, 34, 35, 39, 41, 44] {
            assert!(NalCodec::Hevc.starts_access_unit(t), "{t}");
        }
        for t in [1, 19, 36, 38, 40] {
            assert!(!NalCodec::Hevc.starts_access_unit(t), "{t}");
        }
        for t in [12, 14, 15, 16, 17, 19, 20, 23] {
            assert!(NalCodec::Vvc.starts_access_unit(t), "{t}");
        }
        for t in [0, 7, 18, 21, 24] {
            assert!(!NalCodec::Vvc.starts_access_unit(t), "{t}");
        }
    }

    /// One access unit a packet gives the same answers as the whole
    /// stream in one.
    #[test]
    fn per_packet_and_bulk_walks_agree() {
        for (codec, stream) in [(NalCodec::H264, H264), (NalCodec::Hevc, HEVC)] {
            let nals = annex_b_nals(stream);
            let bulk = pictures(codec, stream);
            let mut front = Front::new(codec);
            let mut one_by_one = Vec::new();
            for unit in split_access_units(codec, &nals) {
                let mut units = Units::new(unit);
                let unit = units.next(&mut front, false).expect("one unit");
                assert!(units.next(&mut front, false).is_none());
                one_by_one.extend(unit.picture);
            }
            assert_eq!(one_by_one, bulk, "{codec:?}");
        }
    }

    #[test]
    fn sequence_parameter_set_facts() {
        for (codec, stream) in [(NalCodec::H264, H264), (NalCodec::Hevc, HEVC)] {
            let ps = ParamSets::from_extradata(codec, stream).expect("in-band sets");
            let facts = sps_facts(codec, &ps.sets[1][0]).expect("sps");
            assert_eq!(facts.label, Some(PixelFormat::Yuv420P), "{codec:?}");
            // 48x32 is not a whole number of coding blocks: cropping.
            assert_eq!(facts.size, Some((48, 32)), "{codec:?}");
            assert!(!facts.field_coding, "{codec:?}");
            // A set cut short is an error, not a guess.
            assert!(sps_facts(codec, &ps.sets[1][0][..2]).is_err(), "{codec:?}");
        }
    }

    #[test]
    fn annex_b_and_length_prefixed_framing() {
        let ps = ParamSets::from_extradata(NalCodec::H264, H264).unwrap();
        let (sps, pps) = (&ps.sets[1][0][..], &ps.sets[2][0][..]);
        let mut annexb = vec![0, 0, 0, 1];
        annexb.extend_from_slice(sps);
        annexb.extend_from_slice(&[0, 0, 1]);
        annexb.extend_from_slice(pps);
        annexb.extend_from_slice(&[0x00]); // trailing_zero_8bits before a start code
        annexb.extend_from_slice(&[0, 0, 0, 1, 0x65, 0x88, 0x80]);
        let nals = annex_b_nals(&annexb);
        assert_eq!(nals, vec![sps, pps, &[0x65, 0x88, 0x80][..]]);
        assert!(starts_with_start_code(&annexb));

        let mut lp = Vec::new();
        for n in [sps, pps] {
            lp.extend_from_slice(&(n.len() as u32).to_be_bytes());
            lp.extend_from_slice(n);
        }
        assert!(!starts_with_start_code(&lp));
        assert_eq!(packet_nals(&lp, None), vec![sps, pps]);
        assert_eq!(packet_nals(&lp, Some(4)), vec![sps, pps]);
        assert_eq!(
            packet_nals(&[0, 2, 0xAA, 0xBB, 0, 1, 0xCC], Some(2)).len(),
            2
        );
        // A length that overruns the packet (a sample cut short): the
        // units that arrived whole are kept, nothing is made up.
        lp.extend_from_slice(&[0, 0, 0, 9, 1, 2]);
        assert_eq!(packet_nals(&lp, None), vec![sps, pps]);
        assert_eq!(packet_nals(&lp, Some(4)), vec![sps, pps]);
        assert!(packet_nals(&[0, 0, 0, 9, 1, 2], None).is_empty());
        assert!(packet_nals(&[0, 0, 0, 9, 1, 2], Some(4)).is_empty());

        // A 290-byte sample: its length prefix 00 00 01 22 looks like a
        // start code, yet with a known length size it is read as one NAL.
        let mut sample = vec![0, 0, 1, 0x22];
        sample.extend(std::iter::repeat_n(0x41u8, 0x122));
        assert_eq!(packet_nals(&sample, Some(4)).len(), 1);
        assert_eq!(packet_nals(&sample, Some(4))[0].len(), 0x122);
        // Annex B data under a known length size (in-band parameter sets
        // in a stream that mixes framings) still reads as Annex B.
        assert_eq!(packet_nals(&annexb, Some(4)).len(), 3);
        assert_eq!(packet_nals(&annexb, None).len(), 3);
    }

    #[test]
    fn configuration_records() {
        let ps = ParamSets::from_extradata(NalCodec::H264, H264).expect("annex b");
        assert_eq!(ps.length_size, None);
        assert!(ps.is_complete() && ps.sets[0].is_empty());
        // The stream repeats its sets; each is kept once.
        assert_eq!((ps.sets[1].len(), ps.sets[2].len()), (1, 1));
        let (sps, pps) = (&ps.sets[1][0], &ps.sets[2][0]);

        let mut avcc = vec![1, sps[1], sps[2], sps[3], 0xFF, 0xE1];
        avcc.extend_from_slice(&(sps.len() as u16).to_be_bytes());
        avcc.extend_from_slice(sps);
        avcc.push(1);
        avcc.extend_from_slice(&(pps.len() as u16).to_be_bytes());
        avcc.extend_from_slice(pps);
        let record = ParamSets::from_extradata(NalCodec::H264, &avcc).expect("avcC");
        assert_eq!(record.length_size, Some(4));
        assert_eq!(record.sets, ps.sets);
        assert!(ParamSets::from_extradata(NalCodec::H264, &avcc[..10]).is_none());
        assert!(ParamSets::from_extradata(NalCodec::H264, &[]).is_none());

        // Hostile extradata: more distinct sets than there are ids.
        let mut flood = Vec::new();
        for i in 0..2000u16 {
            flood.extend_from_slice(&[0, 0, 1, 0x67, 0x42, 0, 0x1E]);
            flood.extend_from_slice(&i.to_be_bytes());
            flood.extend_from_slice(&[0xFF, 0, 0, 1, 0x68, 0xCE]);
            flood.extend_from_slice(&i.to_be_bytes());
            flood.push(0xFF);
        }
        let ps = ParamSets::from_extradata(NalCodec::H264, &flood).expect("sets");
        assert_eq!((ps.sets[1].len(), ps.sets[2].len()), (32, 256));

        let ps = ParamSets::from_extradata(NalCodec::Hevc, HEVC).expect("annex b");
        assert!(ps.sets.iter().all(|kind| kind.len() == 1));
        let mut hvcc = vec![0u8; 22];
        (hvcc[0], hvcc[21]) = (1, 0x0D); // lengthSizeMinusOne = 1
        hvcc.push(3);
        for (t, set) in [32u8, 33, 34].into_iter().zip(&ps.sets) {
            hvcc.push(0x80 | t);
            hvcc.extend_from_slice(&1u16.to_be_bytes());
            hvcc.extend_from_slice(&(set[0].len() as u16).to_be_bytes());
            hvcc.extend_from_slice(&set[0]);
        }
        let record = ParamSets::from_extradata(NalCodec::Hevc, &hvcc).expect("hvcC");
        assert_eq!(record.length_size, Some(2));
        assert_eq!(record.sets, ps.sets);
        // A set of a layer above the base layer is not for this decoder.
        let at = 23 + 5;
        hvcc[at + 1] |= 1 << 3; // nuh_layer_id 1 on the VPS
        let record = ParamSets::from_extradata(NalCodec::Hevc, &hvcc).expect("hvcC");
        assert!(record.sets[0].is_empty());

        // vvcC: built from parameter sets, read back bare and behind the
        // version / flags word of its box.
        let (vps, sps, pps): (&[u8], &[u8], &[u8]) = (&[0, 0x71, 1], &[0, 0x79, 2], &[0, 0x81, 3]);
        let vvcc = build_vvcc(&[pps, sps, vps]).expect("record");
        assert_eq!(vvcc[..2], [0xFE, 3]);
        let record = ParamSets::from_extradata(NalCodec::Vvc, &vvcc).expect("vvcC");
        assert_eq!(record.length_size, Some(4));
        assert_eq!(
            record.sets,
            [vec![vps.to_vec()], vec![sps.to_vec()], vec![pps.to_vec()]]
        );
        assert_eq!(record.vvcc.as_deref(), Some(&vvcc[..]));
        let boxed = [&[0; 4], &vvcc[..]].concat();
        assert_eq!(
            ParamSets::from_extradata(NalCodec::Vvc, &boxed),
            Some(record)
        );
        assert!(ParamSets::from_extradata(NalCodec::Vvc, &vvcc[..vvcc.len() - 1]).is_none());
    }

    #[test]
    fn fields_of_one_frame() {
        let field = |bottom, reference, frame_num| CodedField {
            bottom,
            reference,
            frame_num,
            starts_sequence: false,
        };
        let top = field(false, true, 4);
        assert!(top.is_completed_by(&field(true, true, 4)));
        assert!(top.is_completed_by(&field(true, false, 4)));
        assert!(field(true, false, 5).is_completed_by(&field(false, false, 5)));
        // Same parity, another frame, or a reference field after a
        // non-reference one: a frame of its own.
        assert!(!top.is_completed_by(&field(false, true, 4)));
        assert!(!top.is_completed_by(&field(true, true, 5)));
        assert!(!field(false, false, 5).is_completed_by(&field(true, true, 5)));
        // An IDR frame is an IDR field and a P or I field, never the
        // other way round.
        let idr = CodedField {
            starts_sequence: true,
            ..field(false, true, 0)
        };
        assert!(idr.is_completed_by(&field(true, true, 0)));
        assert!(!field(true, true, 0).is_completed_by(&idr));
    }
}

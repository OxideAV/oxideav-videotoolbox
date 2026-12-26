//! VTDecompressionSession-backed H.264, HEVC and VVC decoders.
//!
//! # Design
//!
//! The decoders share one NAL-stream core ([`NalVtDecoder`]):
//!
//! * **Parameter sets** come from the container's configuration record
//!   in `CodecParameters::extradata` (`avcC` per ISO/IEC 14496-15 §5.3.3,
//!   `hvcC` per §8.3.3, `vvcC` per §11.2.4, or Annex-B-framed parameter
//!   sets) *and* from the stream itself. The `CMVideoFormatDescription`
//!   is built from them with
//!   `CMVideoFormatDescriptionCreateFromH264ParameterSets` /
//!   `…HEVCParameterSets`, or around a `vvcC` atom for VVC, and the
//!   session is re-created when the active parameter sets change
//!   mid-stream.
//! * **Framing** is detected per packet: a packet that starts with an
//!   Annex-B start code is split on start codes (and, when it carries
//!   several coded pictures, into access units on the §7.4.1.2.3 /
//!   §7.4.2.4.4 boundaries); any other packet is length-prefixed with the
//!   configuration record's `lengthSizeMinusOne + 1` (4 when no record
//!   was seen). Each access unit is re-framed with 4-byte lengths and
//!   handed to VideoToolbox as one `CMSampleBuffer`. The two access
//!   units of an H.264 frame coded as a field pair share one: a sample
//!   buffer holds frames, and one image buffer is due per frame. The
//!   first field waits for the picture after it, or for `flush`.
//! * **Output order.** VideoToolbox returns pictures in decode order
//!   (measured: `kVTDecodeFrame_EnableTemporalProcessing` defers the
//!   callbacks but never re-orders them). Each access unit is submitted
//!   with a sequence stamp, its picture order count is derived from the
//!   slice header ([`crate::nalparse`]), and decoded pictures wait in a
//!   buffer sorted by order count until the stream's reorder depth is
//!   exceeded, the container's decode timeline (`dts`) proves they are
//!   due, a new coded video sequence starts, or `flush` — the
//!   `VTDecompressionSessionWaitForAsynchronousFrames` barrier — drains
//!   everything.
//! * **Labels.** The output label is negotiated once (see
//!   [`crate::pixbuf`]): the container's declared pixel format when
//!   VideoToolbox can emit it, otherwise the layout the SPS describes
//!   (chroma format × bit depth). VideoToolbox is asked for exactly that
//!   layout and the frames are converted into it, so
//!   [`Decoder::output_pixel_format`] and the planes always agree. A
//!   new SPS describing a different layout (an 8-bit → 10-bit switch)
//!   re-negotiates the label when the session is re-created.
//! * **Output description.** [`Decoder::output_params`] answers the
//!   picture size after cropping (ITU-T H.264 §7.4.2.1.1 frame cropping,
//!   H.265 §7.4.3.2.1 conformance window, read with `oxideav-bitstream`)
//!   and the label from the first parameter sets, before the first frame.
//!   Each decoded picture carries the geometry VideoToolbox delivered it
//!   in, and the first picture of a different shape is preceded by one
//!   [`Frame::StreamParams`] event and one
//!   [`Decoder::output_params_generation`] bump — after every queued
//!   picture of the old shape, also across `flush` drains and `reset`.

use std::collections::{HashMap, VecDeque};
use std::ffi::c_void;
use std::sync::{Arc, Mutex};

use oxideav_bitstream::h264::stream::H264Parser;
use oxideav_core::{
    CodecId, CodecParameters, ColorRange, ColorSignal, Decoder, Error, Frame, Packet, PixelFormat,
    Result, VideoFrame,
};

use crate::blob;
use crate::encoder::{
    HardwareMode, build_hw_spec_dict, cm_format_error, parse_hardware_mode, vt_decode_error,
    vt_error, vt_session_error,
};
use crate::nalparse::{
    BitReader, H264PocState, H264Pps, H264Sps, HevcPocState, HevcPps, HevcSps, VvcPocState, VvcSps,
    h264_slice_info, has_mmco5, hevc_slice_info, vvc_picture_info, vvc_pps_ids,
};
use crate::pixbuf;
use crate::shape::{Shape, ShapeTracker};
use crate::sys::{
    self, CMSampleTimingInfo, CMTime, K_CV_PIXEL_BUFFER_LOCK_FLAGS_READ_ONLY, K_OS_STATUS_NO_ERROR,
};

// ─────────────────────────── NAL unit framing ─────────────────────────────────

/// Split an Annex B byte stream (ITU-T H.264 / H.265 Annex B) into its
/// NAL units (start codes stripped, trailing zero bytes trimmed).
#[doc(hidden)]
pub fn annex_b_nals(buf: &[u8]) -> Vec<&[u8]> {
    let mut result = Vec::new();
    let mut pos = 0usize;
    let len = buf.len();

    while pos < len {
        // Find start code.
        let mut sc_len = 0usize;
        while pos + 3 <= len {
            if buf[pos] == 0 && buf[pos + 1] == 0 {
                if pos + 4 <= len && buf[pos + 2] == 0 && buf[pos + 3] == 1 {
                    sc_len = 4;
                    break;
                } else if buf[pos + 2] == 1 {
                    sc_len = 3;
                    break;
                }
            }
            pos += 1;
        }

        if sc_len == 0 {
            break;
        }
        pos += sc_len;
        let nal_start = pos;

        // Find end (next start code or end of buf).
        let mut nal_end = len;
        while pos + 3 <= len {
            let three = buf[pos] == 0 && buf[pos + 1] == 0 && buf[pos + 2] == 1;
            let four = buf[pos] == 0
                && buf[pos + 1] == 0
                && buf[pos + 2] == 0
                && pos + 4 <= len
                && buf[pos + 3] == 1;
            if three || four {
                nal_end = pos;
                // Strip trailing zeros.
                while nal_end > nal_start && buf[nal_end - 1] == 0 {
                    nal_end -= 1;
                }
                break;
            }
            pos += 1;
        }

        if nal_end > nal_start {
            result.push(&buf[nal_start..nal_end]);
        }
        // Don't advance pos past nal_end — the outer loop will rescan.
        pos = nal_end;
    }

    result
}

/// `true` when `buf` starts with an Annex B start code (3- or 4-byte).
#[doc(hidden)]
pub fn starts_with_start_code(buf: &[u8]) -> bool {
    buf.starts_with(&[0, 0, 1]) || buf.starts_with(&[0, 0, 0, 1])
}

/// Split a length-prefixed sample (ISO/IEC 14496-15 §5.3.4.2 / §8.3.2,
/// `length_size` ∈ {1, 2, 4} bytes, big-endian) into its NAL units. A
/// length that overruns the buffer ends the walk (the units before it
/// are still returned).
#[doc(hidden)]
pub fn length_prefixed_nals(buf: &[u8], length_size: usize) -> Vec<&[u8]> {
    length_prefixed_walk(buf, length_size).0
}

/// The NAL units of a length-prefixed walk and whether the walk consumed
/// `buf` exactly (every length in bounds, no trailing bytes).
fn length_prefixed_walk(buf: &[u8], length_size: usize) -> (Vec<&[u8]>, bool) {
    let mut out = Vec::new();
    let mut pos = 0usize;
    while pos + length_size <= buf.len() {
        let mut len = 0usize;
        for &b in &buf[pos..pos + length_size] {
            len = (len << 8) | b as usize;
        }
        pos += length_size;
        if len == 0 || pos + len > buf.len() {
            return (out, false);
        }
        out.push(&buf[pos..pos + len]);
        pos += len;
    }
    let exact = pos == buf.len() && !out.is_empty();
    (out, exact)
}

/// NAL units of one packet in whichever framing it uses. A length prefix
/// can look like a start code (`00 00 01 xx` is a 4-byte length of
/// 256–511 bytes), so when a configuration record declared the sample
/// length size the length-prefixed reading wins whenever it consumes
/// the packet exactly; without a record a start code means Annex B and
/// anything else is read with 4-byte lengths.
#[doc(hidden)]
pub fn packet_nals(buf: &[u8], length_size: Option<usize>) -> Vec<&[u8]> {
    match length_size {
        Some(ls) => {
            let (nals, exact) = length_prefixed_walk(buf, ls);
            if exact { nals } else { annex_b_nals(buf) }
        }
        None if starts_with_start_code(buf) => annex_b_nals(buf),
        None => length_prefixed_nals(buf, 4),
    }
}

/// Which of the NAL-stream codecs a [`NalVtDecoder`] drives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum NalCodec {
    H264,
    Hevc,
    Vvc,
}

impl NalCodec {
    fn id(self) -> &'static str {
        match self {
            NalCodec::H264 => "h264",
            NalCodec::Hevc => "h265",
            NalCodec::Vvc => "h266",
        }
    }

    /// NAL unit type of `nal` (`None` for a header too short to carry one).
    pub fn nal_type(self, nal: &[u8]) -> Option<u8> {
        match self {
            NalCodec::H264 => nal.first().map(|b| b & 0x1F),
            NalCodec::Hevc => (nal.len() >= 2).then(|| (nal[0] >> 1) & 0x3F),
            NalCodec::Vvc => nal.get(1).map(|b| b >> 3),
        }
    }

    /// `true` for a VCL (coded slice) NAL unit type.
    pub fn is_vcl(self, nal_type: u8) -> bool {
        match self {
            NalCodec::H264 => (1..=5).contains(&nal_type),
            NalCodec::Hevc => nal_type <= 31,
            NalCodec::Vvc => nal_type <= 11,
        }
    }

    /// Parameter-set slot of a NAL unit type: 0 = VPS, 1 = SPS, 2 = PPS.
    fn param_set_slot(self, nal_type: u8) -> Option<usize> {
        match (self, nal_type) {
            (NalCodec::H264, 7) => Some(1),
            (NalCodec::H264, 8) => Some(2),
            (NalCodec::Hevc, 32) => Some(0),
            (NalCodec::Hevc, 33) => Some(1),
            (NalCodec::Hevc, 34) => Some(2),
            (NalCodec::Vvc, 14) => Some(0),
            (NalCodec::Vvc, 15) => Some(1),
            (NalCodec::Vvc, 16) => Some(2),
            _ => None,
        }
    }

    /// Identifier of a parameter-set NAL unit within its slot.
    fn param_set_id(self, slot: usize, nal: &[u8]) -> Option<u32> {
        match (self, slot) {
            (NalCodec::H264, 1) => H264Sps::parse(nal).map(|s| s.id),
            (NalCodec::H264, _) => H264Pps::parse(nal).map(|p| p.id),
            // vps_video_parameter_set_id: the first four payload bits.
            (NalCodec::Hevc, 0) => nal.get(2).map(|b| u32::from(b >> 4)),
            // So are the VPS and SPS ids of H.266.
            (NalCodec::Vvc, 0 | 1) => nal.get(2).map(|b| u32::from(b >> 4)),
            (NalCodec::Vvc, _) => vvc_pps_ids(nal).map(|(id, _)| id),
            (NalCodec::Hevc, 1) => HevcSps::parse(nal).map(|s| s.id),
            (NalCodec::Hevc, _) => HevcPps::parse(nal).map(|p| p.id),
        }
    }

    /// `true` for a NAL unit of the base layer. HEVC streams can carry a
    /// second view or an alpha plane in higher layers (`nuh_layer_id`),
    /// with their own parameter sets under the same ids; a session
    /// decodes the base layer alone.
    fn is_base_layer(self, nal: &[u8]) -> bool {
        match self {
            NalCodec::H264 => true,
            NalCodec::Hevc => nal.len() < 2 || (nal[0] & 1 == 0 && nal[1] >> 3 == 0),
            NalCodec::Vvc => nal.first().is_none_or(|b| b & 0x3F == 0),
        }
    }

    /// `true` when decoding can start at this access unit: an IDR
    /// picture or a recovery point SEI message (H.264 §D.2.8), an H.265
    /// IRAP picture, an H.266 IRAP or GDR picture.
    fn is_random_access(self, unit: &[&[u8]]) -> bool {
        unit.iter().any(|nal| match (self, self.nal_type(nal)) {
            (NalCodec::H264, Some(5)) => true,
            (NalCodec::H264, Some(6)) => has_recovery_point(&nal[1..]),
            (NalCodec::Hevc, Some(t)) => (16..=23).contains(&t),
            (NalCodec::Vvc, Some(t)) => (7..=11).contains(&t),
            _ => false,
        })
    }

    /// `true` when a VCL NAL unit starts a new coded picture: H.264
    /// §7.4.1.2.4 (`first_mb_in_slice == 0`, the first `ue(v)` of the
    /// slice header, i.e. the first bit after the NAL header is 1);
    /// H.265 §7.4.2.4.4 (`first_slice_segment_in_pic_flag`, the first
    /// bit after the two-byte NAL header); H.266 §7.4.2.4.3
    /// (`sh_picture_header_in_slice_header_flag`, the same bit: such a
    /// slice is a whole picture, any other follows a `PH_NUT` unit).
    pub fn starts_picture(self, nal: &[u8]) -> bool {
        match self {
            NalCodec::H264 => nal.len() >= 2 && nal[1] & 0x80 != 0,
            NalCodec::Hevc | NalCodec::Vvc => nal.len() >= 3 && nal[2] & 0x80 != 0,
        }
    }

    /// `true` for the non-VCL NAL unit types that may only precede the
    /// first VCL NAL unit of an access unit (H.264 §7.4.1.2.3: AUD, SPS,
    /// PPS, SEI, prefix / subset-SPS / DPS types 14–18; H.265 §7.4.2.4.4:
    /// VPS, SPS, PPS, AUD, prefix SEI, reserved 41–44; H.266
    /// §7.4.2.4.3: OPI, DCI, VPS, SPS, PPS, prefix APS, PH, AUD, prefix
    /// SEI, reserved 26, unspecified 28–29).
    pub fn starts_access_unit(self, nal_type: u8) -> bool {
        match self {
            NalCodec::H264 => matches!(nal_type, 6..=9 | 14..=18),
            NalCodec::Hevc => matches!(nal_type, 32..=35 | 39 | 41..=44),
            NalCodec::Vvc => matches!(nal_type, 12..=17 | 19 | 20 | 23 | 26 | 28 | 29),
        }
    }
}

/// Whether an H.264 SEI payload (§7.3.2.3.1) holds a recovery point
/// message (`payloadType` 6).
fn has_recovery_point(payload: &[u8]) -> bool {
    let mut r = BitReader::new(payload);
    let mut number = || -> Option<(u32, u32)> {
        // payloadType, then payloadSize: runs of 0xFF plus a last byte.
        let mut out = [0u32; 2];
        for n in &mut out {
            loop {
                let byte = r.bits(8)?;
                *n += byte;
                if byte != 0xFF {
                    break;
                }
            }
        }
        r.skip(out[1] as usize * 8)?;
        Some((out[0], out[1]))
    };
    std::iter::from_fn(&mut number).any(|(kind, _)| kind == 6)
}

/// Group the NAL units of one packet into access units (one coded
/// picture each, with its leading non-VCL units). Parameter sets are
/// *not* removed — the caller files them and strips them.
#[doc(hidden)]
pub fn split_access_units<'a>(codec: NalCodec, nals: &[&'a [u8]]) -> Vec<Vec<&'a [u8]>> {
    let mut units: Vec<Vec<&'a [u8]>> = Vec::new();
    let mut current: Vec<&'a [u8]> = Vec::new();
    let mut seen_vcl = false;
    for &nal in nals {
        let Some(t) = codec.nal_type(nal) else {
            continue;
        };
        let boundary = seen_vcl
            && (codec.starts_access_unit(t) || (codec.is_vcl(t) && codec.starts_picture(nal)));
        if boundary {
            units.push(std::mem::take(&mut current));
            seen_vcl = false;
        }
        if codec.is_vcl(t) {
            seen_vcl = true;
        }
        current.push(nal);
    }
    if !current.is_empty() {
        units.push(current);
    }
    units
}

// ─────────────────────────── Configuration records ───────────────────────────

/// Parameter sets and sample NAL length size read from a codec
/// configuration record (`avcC` / `hvcC`) or from Annex-B extradata.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
#[doc(hidden)]
pub struct ParamSets {
    /// `[VPS, SPS, PPS]` NAL units (VPS stays empty for H.264).
    pub sets: [Vec<Vec<u8>>; 3],
    /// `lengthSizeMinusOne + 1` of the record, when one was parsed.
    pub length_size: Option<usize>,
    /// The container's `vvcC` record, for as long as `sets` is what it
    /// says: it also states profile, tier and level.
    pub vvcc: Option<Vec<u8>>,
}

impl ParamSets {
    fn is_complete(&self) -> bool {
        !self.sets[1].is_empty() && !self.sets[2].is_empty()
    }

    /// File a parameter-set NAL unit: it replaces the one with the same
    /// id, or joins the others. Pictures may switch between the sets a
    /// stream has sent at any time, so all of them stay.
    fn file(&mut self, codec: NalCodec, slot: usize, nal: &[u8]) {
        let set = &mut self.sets[slot];
        if set.iter().any(|n| n == nal) {
            return;
        }
        self.vvcc = None;
        let Some(id) = codec.param_set_id(slot, nal) else {
            // Unreadable: take it for the whole story.
            *set = vec![nal.to_vec()];
            return;
        };
        match set
            .iter_mut()
            .find(|n| codec.param_set_id(slot, n) == Some(id))
        {
            Some(old) => *old = nal.to_vec(),
            None => set.push(nal.to_vec()),
        }
    }

    /// Put the SPS a picture refers to first: that is the one CoreMedia
    /// takes the picture size from.
    fn activate_sps(&mut self, codec: NalCodec, id: u32) {
        let set = &mut self.sets[1];
        if set.len() > 1
            && let Some(at) = set
                .iter()
                .position(|n| codec.param_set_id(1, n) == Some(id))
        {
            set[..=at].rotate_right(1);
        }
    }

    /// Parse `extradata`: an `avcC` record (ISO/IEC 14496-15 §5.3.3.1.2),
    /// an `hvcC` record (§8.3.3.1.2), a `vvcC` record (§11.2.4.2, with
    /// or without the version / flags word of its box), or
    /// Annex-B-framed parameter sets.
    /// Returns `None` when nothing usable was found.
    pub fn from_extradata(codec: NalCodec, extradata: &[u8]) -> Option<Self> {
        if extradata.is_empty() {
            return None;
        }
        if starts_with_start_code(extradata) {
            let mut ps = ParamSets::default();
            for nal in annex_b_nals(extradata) {
                if let Some(slot) = codec.nal_type(nal).and_then(|t| codec.param_set_slot(t)) {
                    ps.sets[slot].push(nal.to_vec());
                }
            }
            return ps.is_complete().then_some(ps);
        }
        match codec {
            NalCodec::H264 => parse_avcc(extradata),
            NalCodec::Hevc => parse_hvcc(extradata),
            NalCodec::Vvc => parse_vvcc(extradata),
        }
    }
}

fn read_u16(buf: &[u8], pos: usize) -> Option<usize> {
    Some(u16::from_be_bytes([*buf.get(pos)?, *buf.get(pos + 1)?]) as usize)
}

/// `AVCDecoderConfigurationRecord`: configurationVersion(1) = 1,
/// profile / compatibility / level (3), `0b111111` + lengthSizeMinusOne
/// (1), `0b111` + numOfSequenceParameterSets (1), then each SPS as
/// (u16 length, bytes), numOfPictureParameterSets (1), each PPS likewise.
fn parse_avcc(buf: &[u8]) -> Option<ParamSets> {
    if buf.len() < 7 || buf[0] != 1 {
        return None;
    }
    let mut ps = ParamSets {
        length_size: Some((buf[4] & 0x03) as usize + 1),
        ..Default::default()
    };
    let mut pos = 6;
    let num_sps = (buf[5] & 0x1F) as usize;
    for _ in 0..num_sps {
        let len = read_u16(buf, pos)?;
        pos += 2;
        ps.sets[1].push(buf.get(pos..pos + len)?.to_vec());
        pos += len;
    }
    let num_pps = *buf.get(pos)? as usize;
    pos += 1;
    for _ in 0..num_pps {
        let len = read_u16(buf, pos)?;
        pos += 2;
        ps.sets[2].push(buf.get(pos..pos + len)?.to_vec());
        pos += len;
    }
    ps.is_complete().then_some(ps)
}

/// `HEVCDecoderConfigurationRecord`: a 22-byte fixed header
/// (configurationVersion = 1 … `lengthSizeMinusOne` in the low two bits
/// of byte 21), numOfArrays (1), then per array: array_completeness /
/// NAL_unit_type (1), numNalus (2), each NAL as (u16 length, bytes).
fn parse_hvcc(buf: &[u8]) -> Option<ParamSets> {
    if buf.len() < 23 || buf[0] != 1 {
        return None;
    }
    let mut ps = ParamSets {
        length_size: Some((buf[21] & 0x03) as usize + 1),
        ..Default::default()
    };
    let num_arrays = buf[22] as usize;
    let mut pos = 23;
    for _ in 0..num_arrays {
        let nal_type = *buf.get(pos)? & 0x3F;
        let count = read_u16(buf, pos + 1)?;
        pos += 3;
        for _ in 0..count {
            let len = read_u16(buf, pos)?;
            pos += 2;
            let nal = buf.get(pos..pos + len)?;
            pos += len;
            if let Some(slot) = NalCodec::Hevc.param_set_slot(nal_type)
                && NalCodec::Hevc.is_base_layer(nal)
            {
                ps.sets[slot].push(nal.to_vec());
            }
        }
    }
    ps.is_complete().then_some(ps)
}

/// `VvcDecoderConfigurationRecord`: `0b11111` + LengthSizeMinusOne (2
/// bits) + ptl_present_flag, the profile / tier / level block when that
/// is set, num_of_arrays (1), then per array: array_completeness /
/// NAL_unit_type (1), num_nalus (2, absent for DCI and OPI, which come
/// alone), each NAL as (u16 length, bytes).
fn parse_vvcc(buf: &[u8]) -> Option<ParamSets> {
    let record = buf.strip_prefix(&[0, 0, 0, 0]).unwrap_or(buf);
    let first = *record.first()?;
    if first >> 3 != 0b1_1111 {
        return None;
    }
    let mut ps = ParamSets {
        length_size: Some(usize::from(first >> 1 & 3) + 1),
        vvcc: Some(record.to_vec()),
        ..Default::default()
    };
    let mut pos = 1;
    if first & 1 != 0 {
        // ols_idx (9), num_sublayers (3), constant_frame_rate (2),
        // chroma_format_idc (2), bit_depth_minus8 (3), reserved (5).
        let num_sublayers = *record.get(pos + 1)? >> 4 & 7;
        pos += 3;
        // VvcPTLRecord: reserved (2) + num_bytes_constraint_info (6),
        // profile + tier (1), level (1), the constraint bytes, one flag
        // per sublayer below the highest (1), the levels those announce,
        // ptl_num_sub_profiles (1) and as many u32.
        pos += 3 + usize::from(*record.get(pos)? & 0x3F);
        if num_sublayers > 1 {
            pos += 1 + record.get(pos)?.count_ones() as usize;
        }
        pos += 1 + 4 * usize::from(*record.get(pos)?);
        pos += 6; // max_picture_width, max_picture_height, avg_frame_rate
    }
    let num_arrays = *record.get(pos)?;
    pos += 1;
    for _ in 0..num_arrays {
        let nal_type = *record.get(pos)? & 0x1F;
        pos += 1;
        let count = if matches!(nal_type, 12 | 13) {
            1
        } else {
            pos += 2;
            read_u16(record, pos - 2)?
        };
        for _ in 0..count {
            let len = read_u16(record, pos)?;
            pos += 2;
            let nal = record.get(pos..pos + len)?;
            pos += len;
            if let Some(slot) = NalCodec::Vvc.param_set_slot(nal_type)
                && NalCodec::Vvc.is_base_layer(nal)
            {
                ps.sets[slot].push(nal.to_vec());
            }
        }
    }
    ps.is_complete().then_some(ps)
}

// ─────────────────────────── Callback state ───────────────────────────────────

/// A decoded picture as the output callback files it: the frame, the
/// label VideoToolbox delivered it in, the buffer's `(width, height)`
/// and the sequence stamp it was submitted with.
type Delivered = (VideoFrame, PixelFormat, (u32, u32), Option<i64>);

struct CallbackState {
    /// Decoded pictures with the label VideoToolbox delivered them in,
    /// the buffer's `(width, height)` and the sequence stamp they were
    /// submitted with.
    frames: VecDeque<Delivered>,
    /// Typed at the point of failure, so the status's meaning is not
    /// lost on the way out of the callback.
    error: Option<Error>,
    /// Status saying the session is gone (see `sys::is_session_lost`).
    lost: Option<i32>,
}

impl CallbackState {
    fn new() -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self {
            frames: VecDeque::new(),
            error: None,
            lost: None,
        }))
    }
}

/// Timescale of the sequence stamp each access unit is submitted with
/// (the value is the submission index; the picture comes back carrying
/// it, which is how the decoded picture is matched to its metadata).
const SEQ_TIMESCALE: i32 = 1;

unsafe extern "C" fn decomp_callback(
    output_callback_ref_con: *mut c_void,
    _source_frame_ref_con: *mut c_void,
    status: i32,
    _info_flags: u32,
    image_buffer: sys::CVImageBufferRef,
    presentation_time_stamp: CMTime,
    _presentation_duration: CMTime,
) {
    let state_ptr = output_callback_ref_con as *const Mutex<CallbackState>;
    let state = unsafe { &*state_ptr };
    let mut guard = match state.lock() {
        Ok(g) => g,
        Err(_) => return,
    };

    if sys::is_session_lost(status) {
        guard.lost = Some(status);
        return;
    }
    if status != K_OS_STATUS_NO_ERROR {
        guard.error = Some(vt_decode_error("VT decode callback", status));
        return;
    }
    if image_buffer.is_null() {
        return;
    }

    let vt = match sys::vtable() {
        Ok(v) => v,
        Err(e) => {
            guard.error = Some(Error::unsupported(format!("vtable in callback: {e}")));
            return;
        }
    };

    let ret = unsafe { (vt.cv_pb_lock)(image_buffer, K_CV_PIXEL_BUFFER_LOCK_FLAGS_READ_ONLY) };
    if ret != 0 {
        guard.error = Some(vt_decode_error("CVPixelBufferLockBaseAddress", ret));
        return;
    }
    let frame = unsafe { pixbuf::pixel_buffer_to_frame(vt, image_buffer) };
    unsafe { (vt.cv_pb_unlock)(image_buffer, K_CV_PIXEL_BUFFER_LOCK_FLAGS_READ_ONLY) };

    match frame {
        Ok((f, label, dims)) => {
            // The CMTime handed back is the sequence stamp the sample was
            // submitted with.
            let seq = (presentation_time_stamp.is_valid()
                && presentation_time_stamp.timescale == SEQ_TIMESCALE)
                .then_some(presentation_time_stamp.value);
            guard.frames.push_back((f, label, dims, seq));
        }
        // A picture in a layout the bridge cannot hand on: this decoder
        // cannot serve the stream.
        Err(e) => guard.error = Some(Error::unsupported(e)),
    }
}

// ─────────────────────────── Session creation ─────────────────────────────────

/// Create the decompression session for `fmt_desc`, asking for the
/// negotiated output pixel format (`request`).
///
/// `hw_mode` (from `options["hardware"]`) selects the optional
/// video-decoder-specification dictionary
/// (`kVTVideoDecoderSpecification_{Require,Enable}HardwareAcceleratedVideoDecoder`
/// per `VTDecompressionProperties.h`); `None` keeps VT's default policy.
fn create_vt_session(
    vt: &sys::Vtable,
    fmt_desc: sys::CMVideoFormatDescriptionRef,
    request: u32,
    state: &Arc<Mutex<CallbackState>>,
    hw_mode: Option<HardwareMode>,
) -> Result<sys::VTDecompressionSessionRef> {
    let pixel_fmt_num = unsafe { sys::cf_number_i32(vt, request as i32) };
    // Keyed by the framework's own `kCVPixelBufferPixelFormatTypeKey`
    // constant (a CFString built from the symbol's *name* never matches
    // and the request is silently ignored).
    let dest_attrs = unsafe {
        sys::cf_dict1(
            vt,
            vt.cv_pixel_format_type_key,
            pixel_fmt_num as sys::CFTypeRef,
        )
    };

    let state_raw = Arc::as_ptr(state) as *mut c_void;
    let record = sys::VTDecompressionOutputCallbackRecord {
        decomp_output_callback: decomp_callback,
        decomp_output_ref_con: state_raw,
    };

    let hw_spec = match hw_mode {
        Some(mode) => unsafe { build_hw_spec_dict(vt, mode, false) },
        None => std::ptr::null_mut(),
    };

    let mut session = std::ptr::null_mut();
    let status = unsafe {
        (vt.vt_decomp_create)(
            std::ptr::null_mut(),
            fmt_desc,
            hw_spec,
            dest_attrs,
            &record,
            &mut session,
        )
    };

    if !hw_spec.is_null() {
        unsafe { (vt.cf_release)(hw_spec) };
    }
    unsafe { (vt.cf_release)(dest_attrs) };
    unsafe { (vt.cf_release)(pixel_fmt_num) };

    if status != K_OS_STATUS_NO_ERROR {
        Err(vt_session_error("VTDecompressionSessionCreate", status))
    } else {
        Ok(session)
    }
}

/// Submit one access unit (NAL units re-framed with 4-byte lengths) to a
/// VT session. `fmt_desc` must be the format description the session was
/// created with, or one it accepted since. `stamp` is the CMTime the
/// frame comes back with. Returns the decode call's own status.
fn submit_access_unit(
    vt: &sys::Vtable,
    session: sys::VTDecompressionSessionRef,
    fmt_desc: sys::CMVideoFormatDescriptionRef,
    nal_units: &[&[u8]],
    stamp: CMTime,
) -> Result<sys::OSStatus> {
    // The length-prefixed payload (4-byte big-endian length per NAL,
    // matching the `NALUnitHeaderLength` of 4 the format description was
    // created with), written straight into the malloc'd block CoreMedia
    // takes over: the default block allocator frees it.
    let avcc_len: usize = nal_units.iter().map(|nal| 4 + nal.len()).sum();
    // SAFETY: `ptr` holds `avcc_len` bytes, exactly the sum of the pieces
    // copied, which cannot overlap a fresh allocation.
    let data_copy = unsafe {
        let ptr = libc_malloc(avcc_len);
        if ptr.is_null() {
            return Err(Error::resource_exhausted(
                "malloc for CMBlockBuffer data failed",
            ));
        }
        let mut at = ptr as *mut u8;
        for nal in nal_units {
            let len = (nal.len() as u32).to_be_bytes();
            std::ptr::copy_nonoverlapping(len.as_ptr(), at, 4);
            std::ptr::copy_nonoverlapping(nal.as_ptr(), at.add(4), nal.len());
            at = at.add(4 + nal.len());
        }
        ptr
    };

    let mut block_buf: sys::CMBlockBufferRef = std::ptr::null_mut();
    let status = unsafe {
        (vt.cm_block_create_with_mem)(
            std::ptr::null_mut(), // structure allocator = kCFAllocatorDefault
            data_copy,
            avcc_len,
            std::ptr::null_mut(), // block allocator = kCFAllocatorDefault = will free data_copy
            std::ptr::null(),     // custom block source
            0,                    // offset
            avcc_len,
            0, // flags
            &mut block_buf,
        )
    };

    if status != K_OS_STATUS_NO_ERROR {
        // Free our copy since CF won't.
        unsafe { libc_free(data_copy) };
        return Err(vt_error("CMBlockBufferCreateWithMemoryBlock", status));
    }

    let timing = CMSampleTimingInfo {
        duration: CMTime::make(1, 30),
        presentation_time_stamp: stamp,
        decode_time_stamp: CMTime::invalid(),
    };

    let mut sample_buf: sys::CMSampleBufferRef = std::ptr::null_mut();
    let status = unsafe {
        (vt.cm_sample_create_ready)(
            std::ptr::null_mut(),
            block_buf,
            fmt_desc, // must match the session's format description
            1,        // num samples
            1,        // num timing entries
            &timing,
            1,
            &avcc_len,
            &mut sample_buf,
        )
    };

    unsafe { (vt.cf_release)(block_buf) };

    if status != K_OS_STATUS_NO_ERROR {
        return Err(vt_error("CMSampleBufferCreateReady", status));
    }

    // No decode flags: the picture is delivered (in decode order) before
    // this call returns; display ordering is the decoder's own job.
    let dec_status = unsafe {
        (vt.vt_decomp_decode)(
            session,
            sample_buf,
            0,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
        )
    };

    unsafe { (vt.cf_release)(sample_buf) };

    Ok(dec_status)
}

// Minimal libc shim — just malloc/free.
unsafe fn libc_malloc(size: usize) -> *mut c_void {
    unsafe extern "C" {
        fn malloc(size: usize) -> *mut c_void;
    }
    unsafe { malloc(size) }
}

unsafe fn libc_free(ptr: *mut c_void) {
    unsafe extern "C" {
        fn free(ptr: *mut c_void);
    }
    unsafe { free(ptr) }
}

// ─────────────────────────── Output re-ordering ──────────────────────────────

/// What the decoder knows about a submitted access unit while VideoToolbox
/// holds it.
#[derive(Clone, Copy, Debug)]
struct Submitted {
    /// Coded-video-sequence number (bumped where the order count starts
    /// over: IDR, MMCO 5, an IRAP that starts a sequence) — pictures of
    /// an earlier sequence always come out first.
    period: u64,
    /// Picture order count within the sequence (`None`: the slice header
    /// could not be read — the picture is emitted in decode order).
    poc: Option<i64>,
    /// The packet's presentation timestamp, handed back on the frame.
    pts: Option<i64>,
}

/// A decoded picture waiting for its turn in display order.
struct Held {
    period: u64,
    poc: i64,
    seq: i64,
    frame: VideoFrame,
    shape: Shape,
}

/// One field of a frame coded as two pictures (H.264 `field_pic_flag`).
#[derive(Clone, Copy, Debug)]
struct CodedField {
    bottom: bool,
    reference: bool,
    frame_num: u32,
    /// IDR pictures and those with MMCO 5 only come as first fields.
    starts_sequence: bool,
}

impl CodedField {
    /// Whether `next`, the following picture in decoding order, is the
    /// other field of this one's frame: opposite parity and the same
    /// `frame_num` (H.264 §3.30, §3.31). A reference field followed by a
    /// non-reference one is accepted too: a new frame would have another
    /// `frame_num` (§7.4.3).
    fn is_completed_by(&self, next: &CodedField) -> bool {
        self.bottom != next.bottom
            && self.frame_num == next.frame_num
            && (self.reference || !next.reference)
            && !next.starts_sequence
    }
}

/// A first field on hold until the next picture tells whether it is the
/// other field of the same frame.
struct FirstField {
    field: CodedField,
    nals: Vec<Vec<u8>>,
    info: Submitted,
    random_access: bool,
}

/// What a picture's slice header says about its place in display order.
struct PictureOrder {
    /// Picture order count within the coded video sequence.
    count: i64,
    /// The picture starts a new coded video sequence.
    starts_sequence: bool,
    /// The picture is one field of a frame.
    field: Option<CodedField>,
    /// Reorder depth of its SPS, and whether the stream states it (as
    /// opposed to the upper bound of the level).
    depth: usize,
    depth_is_exact: bool,
}

/// Parsed parameter sets and order-count history of one codec.
enum OrderState {
    H264 {
        sps: HashMap<u32, H264Sps>,
        pps: HashMap<u32, H264Pps>,
        poc: H264PocState,
        /// The same sets for the reader of whole slice headers.
        headers: Box<H264Parser>,
    },
    Hevc {
        sps: HashMap<u32, HevcSps>,
        pps: HashMap<u32, HevcPps>,
        poc: HevcPocState,
    },
    Vvc {
        sps: HashMap<u32, VvcSps>,
        /// SPS id by PPS id.
        pps: HashMap<u32, u32>,
        poc: VvcPocState,
    },
}

impl OrderState {
    fn new(codec: NalCodec) -> Self {
        match codec {
            NalCodec::H264 => OrderState::H264 {
                sps: HashMap::new(),
                pps: HashMap::new(),
                poc: H264PocState::default(),
                headers: Box::default(),
            },
            NalCodec::Hevc => OrderState::Hevc {
                sps: HashMap::new(),
                pps: HashMap::new(),
                poc: HevcPocState::new(),
            },
            NalCodec::Vvc => OrderState::Vvc {
                sps: HashMap::new(),
                pps: HashMap::new(),
                poc: VvcPocState::new(),
            },
        }
    }

    /// File a parameter-set NAL unit (`slot` 1 = SPS, 2 = PPS).
    fn file(&mut self, slot: usize, nal: &[u8]) {
        match self {
            OrderState::H264 {
                sps, pps, headers, ..
            } => {
                // A set it refuses only hides MMCO 5 in slices using it.
                let _ = headers.process_nal(nal);
                match slot {
                    1 => {
                        if let Some(s) = H264Sps::parse(nal) {
                            sps.insert(s.id, s);
                        }
                    }
                    2 => {
                        if let Some(p) = H264Pps::parse(nal) {
                            pps.insert(p.id, p);
                        }
                    }
                    _ => {}
                }
            }
            OrderState::Hevc { sps, pps, .. } => match slot {
                1 => {
                    if let Some(s) = HevcSps::parse(nal) {
                        sps.insert(s.id, s);
                    }
                }
                2 => {
                    if let Some(p) = HevcPps::parse(nal) {
                        pps.insert(p.id, p);
                    }
                }
                _ => {}
            },
            OrderState::Vvc { sps, pps, .. } => match slot {
                1 => {
                    if let Some(s) = VvcSps::parse(nal) {
                        sps.insert(s.id, s);
                    }
                }
                2 => pps.extend(vvc_pps_ids(nal)),
                _ => {}
            },
        }
    }

    /// The id of the SPS the picture starting with `vcl` refers to.
    /// `header` is the NAL unit with its picture header (H.266), or
    /// `vcl` itself.
    fn sps_id(&self, vcl: &[u8], header: &[u8]) -> Option<u32> {
        match self {
            OrderState::H264 { sps, pps, .. } => h264_slice_info(vcl, sps, pps).map(|i| i.sps_id),
            OrderState::Hevc { sps, pps, .. } => hevc_slice_info(vcl, sps, pps).map(|i| i.sps_id),
            OrderState::Vvc { sps, pps, .. } => {
                vvc_picture_info(vcl, header, sps, pps).map(|i| i.sps_id)
            }
        }
    }

    /// Place of the picture whose first VCL NAL unit is `vcl` (`header`
    /// as for [`Self::sps_id`]). `None` when the slice header cannot be
    /// read.
    fn picture(&mut self, vcl: &[u8], header: &[u8]) -> Option<PictureOrder> {
        match self {
            OrderState::H264 {
                sps,
                pps,
                poc,
                headers,
            } => {
                let mut info = h264_slice_info(vcl, sps, pps)?;
                info.mmco5 = has_mmco5(headers, vcl);
                let s = sps.get(&info.sps_id)?;
                // Every earlier picture is output before either
                // (§C.4.4).
                let starts_sequence = info.idr || info.mmco5;
                Some(PictureOrder {
                    count: poc.next(s, &info),
                    starts_sequence,
                    field: info.field_pic.then_some(CodedField {
                        bottom: info.bottom_field,
                        reference: info.reference,
                        // §7.4.3: inferred to be 0 after MMCO 5.
                        frame_num: if info.mmco5 { 0 } else { info.frame_num },
                        starts_sequence,
                    }),
                    depth: s.reorder_depth(),
                    depth_is_exact: s.reorder_depth_is_exact(),
                })
            }
            OrderState::Hevc { sps, pps, poc } => {
                let info = hevc_slice_info(vcl, sps, pps)?;
                let s = sps.get(&info.sps_id)?;
                let (count, starts_sequence) = poc.next(s, &info);
                Some(PictureOrder {
                    count,
                    starts_sequence,
                    // H.265 fields are pictures of their own (§D.3.3).
                    field: None,
                    depth: s.reorder_depth(),
                    depth_is_exact: true,
                })
            }
            OrderState::Vvc { sps, pps, poc } => {
                let info = vvc_picture_info(vcl, header, sps, pps)?;
                let s = sps.get(&info.sps_id)?;
                let (count, starts_sequence) = poc.next(s, &info);
                Some(PictureOrder {
                    count,
                    starts_sequence,
                    field: None,
                    depth: s.reorder_depth(),
                    depth_is_exact: s.max_num_reorder_pics.is_some(),
                })
            }
        }
    }

    /// `true` for a picture that is not to be output because what it
    /// refers to is missing: a RASL picture (H.265 types 8 / 9, H.266
    /// type 3) of an IRAP picture decoding started at (§8.3.3).
    fn is_skipped(&self, nal_type: u8) -> bool {
        match self {
            OrderState::H264 { .. } => false,
            OrderState::Hevc { poc, .. } => matches!(nal_type, 8 | 9) && poc.skip_rasl,
            OrderState::Vvc { poc, .. } => nal_type == 3 && poc.skip_rasl,
        }
    }

    /// An end-of-sequence / end-of-bitstream NAL unit: the next IRAP
    /// starts a new sequence (H.265 `NoRaslOutputFlag`).
    fn end_of_sequence(&mut self) {
        match self {
            OrderState::H264 { .. } => {}
            OrderState::Hevc { poc, .. } => poc.sequence_start_pending = true,
            OrderState::Vvc { poc, .. } => poc.sequence_start_pending = true,
        }
    }

    /// The layout the most recently filed SPS describes.
    fn sps_label(&self, nal: &[u8]) -> Option<PixelFormat> {
        match self {
            OrderState::H264 { .. } => H264Sps::parse(nal)?.pixel_format(),
            OrderState::Hevc { .. } => HevcSps::parse(nal)?.pixel_format(),
            OrderState::Vvc { .. } => VvcSps::parse(nal)?.pixel_format(),
        }
    }
}

/// Whether an H.264 SPS NAL unit (header included) allows fields and
/// field macroblocks (`frame_mbs_only_flag` 0, §7.4.2.1.1).
fn may_be_interlaced(sps: &[u8]) -> bool {
    H264Sps::parse(sps).is_some_and(|s| !s.frame_mbs_only)
}

/// Colour signal an SPS NAL unit (header included) states in its VUI
/// (H.264 §E.2.1, H.265 §E.3.1, H.274 §7.2); unspecified when it has
/// none.
fn sps_color(codec: NalCodec, nal: &[u8]) -> ColorSignal {
    match codec {
        NalCodec::H264 => H264Sps::parse(nal).map(|s| s.color),
        NalCodec::Vvc => VvcSps::parse(nal).map(|s| s.color),
        NalCodec::Hevc => oxideav_bitstream::hevc::parse_sps_nal(nal)
            .ok()
            .and_then(|s| s.vui)
            .filter(|v| v.video_signal_type_present_flag)
            .map(|v| {
                let (p, t, m) = if v.colour_description_present_flag {
                    (
                        v.colour_primaries,
                        v.transfer_characteristics,
                        v.matrix_coeffs,
                    )
                } else {
                    (2, 2, 2)
                };
                ColorSignal::from_code_points(p, t, m, v.video_full_range_flag)
            }),
    }
    .unwrap_or_default()
}

/// Output picture size an SPS NAL unit (header included) describes:
/// the coded size minus the H.264 frame-cropping rectangle
/// (§7.4.2.1.1, eq. 7-19 … 7-22) or the H.265 / H.266 conformance
/// window (§7.4.3.2.1, §7.4.3.4). `None` when the SPS does not parse.
#[doc(hidden)]
pub fn sps_output_size(codec: NalCodec, nal: &[u8]) -> Option<(u32, u32)> {
    let (w, h) = match codec {
        NalCodec::H264 => {
            let s = oxideav_bitstream::h264::parse_sps_nal(nal).ok()?;
            (s.display_width(), s.display_height())
        }
        NalCodec::Hevc => {
            let s = oxideav_bitstream::hevc::parse_sps_nal(nal).ok()?;
            (s.display_width(), s.display_height())
        }
        NalCodec::Vvc => VvcSps::parse(nal)?.size,
    };
    (w > 0 && h > 0).then_some((w, h))
}

/// `vvcC` box body (version / flags word, then the record) for `params`:
/// the container's record, or one built from the parameter sets. Either
/// way it announces the 4-byte lengths samples are re-framed with.
fn vvcc_atom(params: &ParamSets) -> Vec<u8> {
    const LENGTH_SIZE_MINUS_ONE: u8 = 3 << 1;
    let mut record = params.vvcc.clone().unwrap_or_else(|| {
        let annex_b: Vec<u8> = params
            .sets
            .iter()
            .flatten()
            .flat_map(|nal| [&[0, 0, 1], &nal[..]].concat())
            .collect();
        blob::build_vvc_decoder_config_record(&annex_b)
    });
    if let Some(first) = record.first_mut() {
        *first |= LENGTH_SIZE_MINUS_ONE;
    }
    record.splice(..0, [0; 4]);
    record
}

/// Check the sequence parameter sets of `ps` against the stream syntax
/// (`oxideav-bitstream`), without calling the OS.
///
/// A set that is truncated or carries an out-of-range syntax element is
/// `InvalidData`. A set the parser declines only because it uses a tool
/// the parser does not model is passed on — VideoToolbox is the judge of
/// what it can decode.
#[doc(hidden)]
pub fn validate_param_sets(codec: NalCodec, ps: &ParamSets) -> Result<()> {
    use oxideav_bitstream::BitstreamError;
    for sps in &ps.sets[1] {
        let verdict = match codec {
            NalCodec::H264 => oxideav_bitstream::h264::parse_sps_nal(sps).map(|_| ()),
            NalCodec::Hevc => oxideav_bitstream::hevc::parse_sps_nal(sps).map(|_| ()),
            NalCodec::Vvc => oxideav_bitstream::h266::parse_sps(sps).map(|_| ()),
        };
        match verdict {
            Ok(()) | Err(BitstreamError::Unsupported(_)) => {}
            Err(e) => {
                return Err(Error::invalid(format!(
                    "videotoolbox: {} sequence parameter set: {e}",
                    codec.id()
                )));
            }
        }
    }
    Ok(())
}

// ─────────────────────────── Shared NAL-stream decoder ───────────────────────

/// The H.264 / HEVC / VVC decoder core (see the module docs).
pub struct NalVtDecoder {
    codec: NalCodec,
    codec_id: CodecId,
    session: sys::VTDecompressionSessionRef,
    /// Retained format description — used to create CMSampleBuffers.
    fmt_desc: sys::CMVideoFormatDescriptionRef,
    state: Arc<Mutex<CallbackState>>,
    /// Active parameter sets (from extradata, then the stream).
    params: ParamSets,
    /// Parameter sets the live session was created from.
    session_params: ParamSets,
    /// Label of the delivered frames, once negotiated.
    target: Option<PixelFormat>,
    /// Container-declared label (takes precedence over the SPS layout
    /// while the stream keeps the layout it started with).
    declared: Option<PixelFormat>,
    /// SPS layout of the first negotiation (`Some(None)`: negotiated
    /// without a readable layout).
    first_layout: Option<Option<PixelFormat>>,
    /// SPS layout `target` was negotiated for.
    target_layout: Option<PixelFormat>,
    /// Colour signal of the active SPS. Its range picks between the
    /// video- and full-range flavours of the requested pixel format, so
    /// the samples come out as coded, not rescaled.
    color: ColorSignal,
    /// `kCVPixelFormatType_*` requested for `target`.
    request: Option<u32>,
    /// Order-count bookkeeping.
    order: OrderState,
    /// Submitted access units VideoToolbox has not returned yet, by stamp.
    pending: HashMap<i64, Submitted>,
    /// A field whose frame may not be complete yet.
    first_field: Option<FirstField>,
    /// Decoded pictures waiting for display order, sorted by
    /// `(period, poc, seq)`.
    held: Vec<Held>,
    /// Current coded-video-sequence number.
    period: u64,
    /// Reorder depth of the active SPS, and whether the stream states it.
    depth: usize,
    depth_is_exact: bool,
    /// A session was lost: pictures up to the next random-access point
    /// refer to ones only it had, and are passed over.
    resync: bool,
    /// Latest packet `dts`, once the container has shown a real decode
    /// timeline (`dts < pts` on some packet) — a held picture whose
    /// `pts` is at or before it is due.
    latest_dts: Option<i64>,
    dts_timeline: bool,
    next_seq: i64,
    output_queue: VecDeque<(VideoFrame, Shape)>,
    flushed: bool,
    /// Hardware-acceleration policy from `options["hardware"]`.
    hw_mode: Option<HardwareMode>,
    /// Stream-level output description and its change generation.
    shape: ShapeTracker,
}

unsafe impl Send for NalVtDecoder {}

impl NalVtDecoder {
    /// Construct for `codec`. Fails with `Unsupported` when the framework
    /// cannot be loaded or the container declares a pixel format
    /// VideoToolbox cannot deliver (the registry then falls back to the
    /// pure-Rust decoder).
    pub fn make(codec: NalCodec, params: &CodecParameters) -> Result<Box<dyn Decoder>> {
        sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        let declared = params.pixel_format;
        if let Some(pf) = declared
            && pixbuf::request_for_label(pf, false).is_none()
        {
            return Err(Error::unsupported(format!(
                "videotoolbox: cannot deliver {} frames as {pf:?}",
                codec.id()
            )));
        }
        let mut dec = NalVtDecoder {
            codec,
            codec_id: params.codec_id.clone(),
            session: std::ptr::null_mut(),
            fmt_desc: std::ptr::null_mut(),
            state: CallbackState::new(),
            params: ParamSets::default(),
            session_params: ParamSets::default(),
            target: None,
            declared,
            first_layout: None,
            target_layout: None,
            color: ColorSignal::unspecified(),
            request: None,
            order: OrderState::new(codec),
            pending: HashMap::new(),
            first_field: None,
            held: Vec::new(),
            period: 0,
            depth: 16,
            depth_is_exact: false,
            resync: false,
            latest_dts: None,
            dts_timeline: false,
            next_seq: 0,
            output_queue: VecDeque::new(),
            flushed: false,
            hw_mode: params.options.get("hardware").and_then(parse_hardware_mode),
            shape: ShapeTracker::new(params.codec_id.clone()),
        };
        if let Some(ps) = ParamSets::from_extradata(codec, &params.extradata) {
            for (slot, set) in ps.sets.iter().enumerate() {
                for nal in set {
                    dec.order.file(slot, nal);
                }
            }
            dec.params = ps;
            // With a configuration record the session can be built now,
            // so `output_params` is known before the first packet.
            dec.ensure_session()?;
        }
        Ok(Box::new(dec))
    }

    /// Negotiate the output label: the container's declaration (while the
    /// stream keeps the layout it started with), else the layout the
    /// active SPS describes, else 8-bit 4:2:0. Re-negotiated only when
    /// the SPS changes its layout or range.
    fn negotiate_target(&mut self) -> Result<()> {
        let sps = self.params.sets[1].first();
        let sps_label = sps.and_then(|sps| self.order.sps_label(sps));
        let color = sps.map_or(self.color, |sps| sps_color(self.codec, sps));
        let same_range = color.range == self.color.range;
        self.color = color;
        if self.target.is_some()
            && same_range
            && (sps_label == self.target_layout || sps_label.is_none())
        {
            return Ok(());
        }
        let first = *self.first_layout.get_or_insert(sps_label);
        let declared = self
            .declared
            .filter(|_| sps_label.is_none() || sps_label == first);
        let label = declared.or(sps_label).unwrap_or(PixelFormat::Yuv420P);
        let full_range = color.range == ColorRange::Full
            || label.implied_color_range() == Some(ColorRange::Full);
        let (request, _) = pixbuf::request_for_label(label, full_range).ok_or_else(|| {
            Error::unsupported(format!(
                "videotoolbox: cannot deliver {} frames as {label:?} (stream layout)",
                self.codec.id()
            ))
        })?;
        self.target = Some(label);
        self.target_layout = sps_label;
        self.request = Some(request);
        Ok(())
    }

    /// State the output description the active parameter sets predict
    /// (only effective until the first frame has been returned).
    fn predict_shape(&mut self) {
        let size = self.params.sets[1]
            .first()
            .and_then(|sps| sps_output_size(self.codec, sps));
        self.shape.predict(
            size.map(|s| s.0),
            size.map(|s| s.1),
            self.target,
            self.color,
        );
    }

    /// The format description of the active parameter sets (owned by the
    /// caller).
    fn create_format_description(
        &self,
        vt: &sys::Vtable,
    ) -> Result<sys::CMVideoFormatDescriptionRef> {
        let all: Vec<&Vec<u8>> = self.params.sets.iter().flatten().collect();
        let param_ptrs: Vec<*const u8> = all.iter().map(|v| v.as_ptr()).collect();
        let param_sizes: Vec<usize> = all.iter().map(|v| v.len()).collect();

        let mut fmt_desc: sys::CMVideoFormatDescriptionRef = std::ptr::null_mut();
        let (call, st) = match self.codec {
            NalCodec::H264 => (
                "CMVideoFormatDescriptionCreateFromH264ParameterSets",
                unsafe {
                    (vt.cm_fmt_from_h264_params)(
                        std::ptr::null_mut(),
                        param_ptrs.len(),
                        param_ptrs.as_ptr(),
                        param_sizes.as_ptr(),
                        4,
                        &mut fmt_desc,
                    )
                },
            ),
            NalCodec::Hevc => (
                "CMVideoFormatDescriptionCreateFromHEVCParameterSets",
                unsafe {
                    (vt.cm_fmt_from_hevc_params)(
                        std::ptr::null_mut(),
                        param_ptrs.len(),
                        param_ptrs.as_ptr(),
                        param_sizes.as_ptr(),
                        4,
                        std::ptr::null_mut(),
                        &mut fmt_desc,
                    )
                },
            ),
            // CoreMedia has no VVC counterpart of the two above.
            NalCodec::Vvc => {
                let (width, height) = self.params.sets[1]
                    .first()
                    .and_then(|sps| sps_output_size(NalCodec::Vvc, sps))
                    .ok_or_else(|| Error::invalid("videotoolbox: unreadable VVC SPS"))?;
                let atom = vvcc_atom(&self.params);
                return blob::create_video_format_description(
                    vt,
                    blob::K_CM_VIDEO_CODEC_TYPE_VVC,
                    (width, height),
                    Some(("vvcC", &atom)),
                );
            }
        };
        if st != K_OS_STATUS_NO_ERROR {
            return Err(match cm_format_error(call, st) {
                // The sets passed the syntax check, so a "bad
                // description" answer here is this system declining
                // them, not proof the stream is broken: another decoder
                // gets to try.
                Error::InvalidData(msg) => Error::unsupported(format!(
                    "{msg} (parameter sets are syntactically valid; \
                     VideoToolbox does not take them)"
                )),
                e => e,
            });
        }
        Ok(fmt_desc)
    }

    /// Whether to open the session on the video chip or not at all.
    ///
    /// What the chip refuses, VideoToolbox decodes in software of its own
    /// without saying so. For interlaced H.264 (`frame_mbs_only_flag` 0)
    /// that is the case on Apple silicon, and those pictures are not
    /// exact (see the README), while the pure-Rust decoder's are. So such
    /// a stream is for the chip or for the next implementation. Only
    /// before anything was decoded, as the pipeline cannot change decoder
    /// later. `options["hardware"]` wins over this.
    fn chip_or_nothing(&self) -> bool {
        self.codec == NalCodec::H264
            && self.hw_mode.is_none()
            && self.next_seq == 0
            && self.params.sets[1]
                .first()
                .is_some_and(|sps| may_be_interlaced(sps))
    }

    /// Have a session that decodes with the active parameter sets.
    fn ensure_session(&mut self) -> Result<()> {
        if !self.params.is_complete() {
            return Ok(());
        }
        let live = !self.session.is_null();
        if live && self.session_params.sets == self.params.sets {
            return Ok(());
        }
        // Refuse sets the stream syntax itself rules out before the OS
        // sees them (typed, and the same answer on every host).
        validate_param_sets(self.codec, &self.params)?;
        let vt = sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        let fmt_desc = self.create_format_description(vt)?;
        if live {
            // Pictures of the old sets leave under the old description.
            unsafe { (vt.vt_decomp_wait)(self.session) };
            self.pull_frames();
        }
        let request_before = self.request;
        if let Err(e) = self.negotiate_target() {
            unsafe { (vt.cf_release)(fmt_desc) };
            return Err(e);
        }
        if live {
            // The decoder can often take new sets in its stride. Keeping
            // the session matters beyond its cost: a PPS may arrive in
            // the middle of a sequence, and a new session would not have
            // the pictures the next one refers to.
            let accepted = self.request == request_before
                && unsafe { (vt.vt_decomp_can_accept)(self.session, fmt_desc) } != 0;
            if accepted {
                unsafe { (vt.cf_release)(self.fmt_desc) };
                self.fmt_desc = fmt_desc;
                self.session_params = self.params.clone();
                return Ok(());
            }
            self.teardown_session();
        }

        let request = self.request.unwrap_or(pixbuf::FOURCC_420V);
        let chip_or_nothing = self.chip_or_nothing();
        let hw_mode = if chip_or_nothing {
            Some(HardwareMode::Require)
        } else {
            self.hw_mode
        };
        let session = match create_vt_session(vt, fmt_desc, request, &self.state, hw_mode) {
            Ok(s) => s,
            Err(e) => {
                unsafe { (vt.cf_release)(fmt_desc) };
                return Err(if chip_or_nothing {
                    // An M1 Max answers kVTVideoDecoderMalfunctionErr.
                    Error::unsupported(format!(
                        "videotoolbox: no hardware decoder takes this interlaced H.264 stream ({e})"
                    ))
                } else {
                    e
                });
            }
        };

        // The session retains fmt_desc; keep the creation reference as
        // our own (released in `teardown_session` / `Drop`).
        self.session = session;
        self.fmt_desc = fmt_desc;
        self.session_params = self.params.clone();
        self.predict_shape();

        Ok(())
    }

    /// Decode one access unit on the live session. Returns the status of
    /// the call, or the one its callback got when that says the session
    /// is lost; other callback errors stay with [`Self::take_error`].
    fn decode_unit(&mut self, nals: &[&[u8]], info: Submitted) -> Result<sys::OSStatus> {
        let vt = sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        let seq = self.next_seq;
        self.next_seq += 1;
        self.pending.insert(seq, info);
        // Forget stamps VideoToolbox never answered (dropped pictures).
        if self.pending.len() > 64 {
            let floor = seq - 64;
            self.pending.retain(|&k, _| k > floor);
        }
        let status = submit_access_unit(
            vt,
            self.session,
            self.fmt_desc,
            nals,
            CMTime::make(seq, SEQ_TIMESCALE),
        )?;
        let lost = self.state.lock().ok().and_then(|mut g| g.lost.take());
        Ok(lost.unwrap_or(status))
    }

    /// Decode one frame (or an unpaired field), replacing a session the
    /// system took away.
    fn decode_picture(
        &mut self,
        nals: &[&[u8]],
        info: Submitted,
        random_access: bool,
    ) -> Result<()> {
        // (Re)build the session on first use and on parameter-set change.
        self.ensure_session()?;
        if self.session.is_null() {
            // VCL data before any parameter set: nothing to decode with.
            return Ok(());
        }
        let mut status = self.decode_unit(nals, info)?;
        if sys::is_session_lost(status) {
            // The system took the session away (sleep, a decoder
            // service restart). A picture decoding can start at gets
            // a new one right now; any other waits for the next that
            // does, and this error tells why there is a gap.
            self.teardown_session();
            self.resync = true;
            if random_access {
                self.ensure_session()?;
                status = self.decode_unit(nals, info)?;
            }
        }
        if status != K_OS_STATUS_NO_ERROR {
            if sys::is_session_lost(status) {
                self.teardown_session();
            }
            self.pull_frames();
            return Err(vt_decode_error(
                "VTDecompressionSessionDecodeFrame",
                status,
            ));
        }
        self.resync = false;
        Ok(())
    }

    /// Decode the first field on hold by itself: the other field of its
    /// frame is not coming.
    fn decode_first_field(&mut self) -> Result<()> {
        let Some(first) = self.first_field.take() else {
            return Ok(());
        };
        let nals: Vec<&[u8]> = first.nals.iter().map(Vec::as_slice).collect();
        self.decode_picture(&nals, first.info, first.random_access)
    }

    /// Invalidate and release the live session. Decoding is synchronous,
    /// so its pictures are already with the callback state.
    fn teardown_session(&mut self) {
        if self.session.is_null() {
            return;
        }
        if let Ok(vt) = sys::vtable() {
            unsafe {
                // The callback writes to `self.state` through a plain
                // pointer: let the last one return first. Apple does not
                // say whether invalidating waits for them.
                (vt.vt_decomp_wait)(self.session);
                // Per VTDecompressionSession.h: invalidate to tear it
                // down, then CFRelease the object reference (a session
                // is a CF object; invalidating alone leaks it).
                (vt.vt_decomp_invalidate)(self.session);
                (vt.cf_release)(self.session);
                if !self.fmt_desc.is_null() {
                    (vt.cf_release)(self.fmt_desc);
                }
            }
        }
        self.session = std::ptr::null_mut();
        self.fmt_desc = std::ptr::null_mut();
    }

    /// Move the callback's pictures into the hold buffer (converted into
    /// the negotiated target label, matched to their submission
    /// metadata), then release whatever is due in display order.
    fn pull_frames(&mut self) {
        let mut arrived: Vec<Delivered> = Vec::new();
        if let Ok(mut g) = self.state.lock() {
            arrived.extend(g.frames.drain(..));
        }
        for (f, native, (width, height), seq) in arrived {
            let target = self.target.unwrap_or(native);
            let Some(mut frame) = pixbuf::deliver_as(f, native, target) else {
                if let Ok(mut g) = self.state.lock() {
                    g.error = Some(Error::unsupported(format!(
                        "VideoToolbox delivered {native:?} frames but the stream is labelled {target:?}"
                    )));
                }
                continue;
            };
            let shape = Shape {
                width,
                height,
                pixel_format: target,
                color: self.color,
            };
            let seq = seq.unwrap_or(-1);
            let meta = self.pending.remove(&seq).unwrap_or(Submitted {
                period: self.period,
                poc: None,
                pts: None,
            });
            frame.pts = meta.pts;
            match meta.poc {
                Some(poc) => {
                    let at = self
                        .held
                        .partition_point(|h| (h.period, h.poc, h.seq) <= (meta.period, poc, seq));
                    self.held.insert(
                        at,
                        Held {
                            period: meta.period,
                            poc,
                            seq,
                            frame,
                            shape,
                        },
                    );
                }
                // Unreadable slice header: decode order, ahead of nothing.
                None => {
                    self.release(usize::MAX);
                    self.output_queue.push_back((frame, shape));
                }
            }
        }
        self.release_due();
    }

    /// Release held pictures that are due: those of an earlier coded
    /// video sequence, those beyond the reorder depth, and those the
    /// container's decode timeline proves due: presented at or before
    /// the latest decode time. That last rule cuts the delay when the
    /// depth is only the bound of the level; it is not used when the
    /// stream states its depth, because it relies on `pts >= dts`, which
    /// files with signed composition offsets do not keep.
    fn release_due(&mut self) {
        while self.held.first().is_some_and(|h| h.period < self.period) {
            self.release(1);
        }
        if self.held.len() > self.depth {
            let n = self.held.len() - self.depth;
            self.release(n);
        }
        if let (true, false, Some(dts)) = (self.dts_timeline, self.depth_is_exact, self.latest_dts)
        {
            while self
                .held
                .first()
                .and_then(|h| h.frame.pts)
                .is_some_and(|pts| pts <= dts)
            {
                self.release(1);
            }
        }
    }

    /// Release up to `n` held pictures (the lowest order counts first).
    fn release(&mut self, n: usize) {
        let n = n.min(self.held.len());
        for h in self.held.drain(..n) {
            self.output_queue.push_back((h.frame, h.shape));
        }
    }

    /// Error recorded by the output callback since the last check
    /// (taken, so one bad access unit does not latch the session).
    fn take_error(&self) -> Option<Error> {
        self.state.lock().ok().and_then(|mut g| g.error.take())
    }
}

impl Drop for NalVtDecoder {
    fn drop(&mut self) {
        self.teardown_session();
    }
}

impl Decoder for NalVtDecoder {
    fn codec_id(&self) -> &CodecId {
        &self.codec_id
    }

    fn send_packet(&mut self, packet: &Packet) -> Result<()> {
        self.flushed = false;

        if let Some(e) = self.take_error() {
            return Err(e);
        }

        if let (Some(pts), Some(dts)) = (packet.pts, packet.dts) {
            if dts < pts {
                self.dts_timeline = true;
            }
            self.latest_dts = Some(dts);
        }

        let mut nals = packet_nals(&packet.data, self.params.length_size);
        nals.retain(|nal| self.codec.is_base_layer(nal));
        let units = split_access_units(self.codec, &nals);

        let mut unpaired = Ok(());
        for (idx, unit) in units.iter().enumerate() {
            let mut vcl: Vec<&[u8]> = Vec::with_capacity(unit.len());
            let mut first_vcl: Option<(u8, &[u8])> = None;
            let mut picture_header: Option<&[u8]> = None;
            let mut ends_sequence = false;
            for &nal in unit {
                let Some(t) = self.codec.nal_type(nal) else {
                    continue;
                };
                match self.codec.param_set_slot(t) {
                    Some(slot) => {
                        // A new SPS comes with a new sequence, not
                        // between the fields of a frame.
                        if slot == 1 && !self.params.sets[1].iter().any(|n| n == nal) {
                            unpaired = unpaired.and(self.decode_first_field());
                        }
                        self.params.file(self.codec, slot, nal);
                        self.order.file(slot, nal);
                    }
                    None => {
                        match (self.codec, t) {
                            // It comes last in its access unit and is
                            // about the picture after that.
                            (NalCodec::Hevc, 36 | 37) | (NalCodec::Vvc, 21 | 22) => {
                                if first_vcl.is_some() {
                                    ends_sequence = true;
                                } else {
                                    self.order.end_of_sequence();
                                }
                            }
                            (NalCodec::Vvc, 19) => picture_header = Some(nal),
                            _ => {}
                        }
                        if self.codec.is_vcl(t) && first_vcl.is_none() {
                            first_vcl = Some((t, nal));
                        }
                        vcl.push(nal);
                    }
                }
            }
            let Some((first_type, first_vcl)) = first_vcl else {
                // No coded picture here (parameter sets / SEI / AUD only).
                continue;
            };
            let header = picture_header.unwrap_or(first_vcl);
            let random_access = self.codec.is_random_access(unit);
            if self.resync && random_access {
                // Decoding starts over here, as at the head of a stream.
                self.order.end_of_sequence();
            }

            // Order count and sequence bookkeeping, for skipped pictures
            // too: later ones count from them.
            if let Some(id) = self.order.sps_id(first_vcl, header) {
                self.params.activate_sps(self.codec, id);
            }
            let order = self.order.picture(first_vcl, header);
            let field = order.as_ref().and_then(|p| p.field);
            let poc = order.map(|p| {
                if p.starts_sequence {
                    self.period += 1;
                }
                (self.depth, self.depth_is_exact) = (p.depth, p.depth_is_exact);
                p.count
            });
            if ends_sequence {
                self.order.end_of_sequence();
            }

            // A frame coded as two fields is still one frame for
            // VideoToolbox: both pictures go in one sample, and one image
            // buffer comes back.
            if let Some(first) = &self.first_field
                && field.is_some_and(|f| first.field.is_completed_by(&f))
                && let Some(mut first) = self.first_field.take()
            {
                // §8.2.1: the lower of the two field counts.
                first.info.poc = first.info.poc.zip(poc).map(|(a, b)| a.min(b));
                let mut nals: Vec<&[u8]> = first.nals.iter().map(Vec::as_slice).collect();
                // One sample, so no access unit delimiter half way.
                vcl.retain(|nal| self.codec.nal_type(nal) != Some(9));
                nals.append(&mut vcl);
                self.decode_picture(&nals, first.info, first.random_access)?;
                continue;
            }
            // Its error must not cost the current picture.
            unpaired = unpaired.and(self.decode_first_field());

            if (self.resync && !random_access) || self.order.is_skipped(first_type) {
                continue;
            }
            let info = Submitted {
                period: self.period,
                poc,
                // Only the first access unit of a packet carries the
                // packet's PTS; further pictures in the same packet
                // (Annex-B streams handed over in bulk) have none.
                pts: if idx == 0 { packet.pts } else { None },
            };
            if let Some(field) = field {
                self.first_field = Some(FirstField {
                    field,
                    nals: vcl.iter().map(|n| n.to_vec()).collect(),
                    info,
                    random_access,
                });
                continue;
            }
            self.decode_picture(&vcl, info, random_access)?;
        }

        self.pull_frames();
        unpaired
    }

    fn receive_frame(&mut self) -> Result<Frame> {
        if let Some(&(_, shape)) = self.output_queue.front() {
            if self.shape.announce(shape)
                && let Some(p) = self.shape.params()
            {
                return Ok(Frame::StreamParams(Box::new(p)));
            }
            if let Some((f, _)) = self.output_queue.pop_front() {
                return Ok(Frame::Video(f));
            }
        }
        if let Some(e) = self.take_error() {
            return Err(e);
        }
        Err(if self.flushed {
            Error::Eof
        } else {
            Error::NeedMore
        })
    }

    fn flush(&mut self) -> Result<()> {
        let last_field = self.decode_first_field();
        if !self.session.is_null()
            && let Ok(vt) = sys::vtable()
        {
            // Barrier: waits for every outstanding callback.
            unsafe { (vt.vt_decomp_wait)(self.session) };
        }
        self.pull_frames();
        self.release(usize::MAX);
        self.flushed = true;
        if let Some(e) = self.take_error() {
            return Err(e);
        }
        last_field
    }

    fn reset(&mut self) -> Result<()> {
        // Drop in-flight and queued output; keep the parameter sets and
        // the session (the next packet decodes from a fresh random-access
        // point).
        if !self.session.is_null()
            && let Ok(vt) = sys::vtable()
        {
            unsafe { (vt.vt_decomp_wait)(self.session) };
        }
        if let Ok(mut g) = self.state.lock() {
            g.frames.clear();
            g.error = None;
        }
        self.pending.clear();
        self.first_field = None;
        self.held.clear();
        self.output_queue.clear();
        self.period += 1;
        self.latest_dts = None;
        self.order = OrderState::new(self.codec);
        for (slot, set) in self.params.sets.clone().iter().enumerate() {
            for nal in set {
                self.order.file(slot, nal);
            }
        }
        self.flushed = false;
        Ok(())
    }

    fn output_pixel_format(&self) -> Option<PixelFormat> {
        self.output_params().and_then(|p| p.pixel_format)
    }

    fn output_params(&self) -> Option<CodecParameters> {
        self.shape.params()
    }

    fn output_params_generation(&self) -> u64 {
        self.shape.generation()
    }
}

// ─────────────────────────── Historical factories ────────────────────────────

/// H.264 decoder factory (kept as a type for the historical API; the
/// implementation is [`NalVtDecoder`]).
pub struct H264VtDecoder;

impl H264VtDecoder {
    pub fn make(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
        NalVtDecoder::make(NalCodec::H264, params)
    }
}

/// VVC (H.266) decoder factory.
pub(crate) fn make_vvc(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
    if params.width.unwrap_or(0) == 0 || params.height.unwrap_or(0) == 0 {
        return Err(Error::invalid(
            "VVC decoder requires width/height in CodecParameters",
        ));
    }
    NalVtDecoder::make(NalCodec::Vvc, params)
}

/// HEVC decoder factory (kept as a type for the historical API; the
/// implementation is [`NalVtDecoder`]).
pub struct HevcVtDecoder;

impl HevcVtDecoder {
    pub fn make(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
        NalVtDecoder::make(NalCodec::Hevc, params)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SPS_H264: &[u8] = &[0x67, 0x64, 0x00, 0x0A, 0xAC, 0xD9, 0x47];
    const PPS_H264: &[u8] = &[0x68, 0xEB, 0xE3, 0xCB, 0x22, 0xC0];

    /// 64x96 with fields allowed, and a progressive 4:2:0 High stream.
    #[test]
    fn interlaced_h264_is_recognised() {
        let paff = &[0x67, 0x4D, 0x00, 0x0A, 0x96, 0x56, 0x23, 0x24];
        assert!(may_be_interlaced(paff));
        assert!(!may_be_interlaced(SPS_H264));
        assert!(!may_be_interlaced(&[0x67]));
    }

    #[test]
    fn annex_b_and_length_prefixed_framing() {
        let mut annexb = vec![0, 0, 0, 1];
        annexb.extend_from_slice(SPS_H264);
        annexb.extend_from_slice(&[0, 0, 1]);
        annexb.extend_from_slice(PPS_H264);
        annexb.extend_from_slice(&[0x00]); // trailing_zero_8bits before a start code
        annexb.extend_from_slice(&[0, 0, 0, 1, 0x65, 0x88, 0x80, 0x00]);
        let nals = annex_b_nals(&annexb);
        assert_eq!(nals.len(), 3);
        assert_eq!(nals[0], SPS_H264);
        assert_eq!(
            nals[1], PPS_H264,
            "trailing zero before a start code trimmed"
        );
        assert_eq!(
            nals[2],
            &[0x65, 0x88, 0x80, 0x00][..],
            "final NAL kept verbatim"
        );
        assert!(starts_with_start_code(&annexb));

        let mut lp = Vec::new();
        for n in [SPS_H264, PPS_H264] {
            lp.extend_from_slice(&(n.len() as u32).to_be_bytes());
            lp.extend_from_slice(n);
        }
        lp.extend_from_slice(&[0, 0, 0, 9, 1, 2]); // overrun: dropped
        let nals = length_prefixed_nals(&lp, 4);
        assert_eq!(nals, vec![SPS_H264, PPS_H264]);
        assert!(!starts_with_start_code(&lp));
        assert_eq!(
            length_prefixed_nals(&[0, 2, 0xAA, 0xBB, 0, 1, 0xCC], 2).len(),
            2
        );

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
        assert_eq!(packet_nals(&lp, None).len(), 2);
    }

    #[test]
    fn access_unit_split_on_first_mb_and_leading_non_vcl() {
        let idr0: &[u8] = &[0x65, 0x88, 0x84]; // first_mb_in_slice = 0
        let idr_slice2: &[u8] = &[0x65, 0x40, 0x00]; // first_mb_in_slice != 0
        let sei: &[u8] = &[0x06, 0x05, 0x01];
        let p0: &[u8] = &[0x41, 0x9A, 0x00];
        let units = split_access_units(
            NalCodec::H264,
            &[SPS_H264, PPS_H264, idr0, idr_slice2, sei, p0, p0],
        );
        assert_eq!(units.len(), 3);
        assert_eq!(units[0], vec![SPS_H264, PPS_H264, idr0, idr_slice2]);
        assert_eq!(units[1], vec![sei, p0]);
        assert_eq!(units[2], vec![p0]);

        // HEVC: first_slice_segment_in_pic_flag is bit 0 of byte 2.
        let vps: &[u8] = &[0x40, 0x01, 0x0C];
        let idr: &[u8] = &[0x26, 0x01, 0xAF];
        let trail_first: &[u8] = &[0x02, 0x01, 0xD0];
        let trail_more: &[u8] = &[0x02, 0x01, 0x50];
        let units = split_access_units(
            NalCodec::Hevc,
            &[vps, idr, trail_first, trail_more, trail_first],
        );
        assert_eq!(units.len(), 3);
        assert_eq!(units[1], vec![trail_first, trail_more]);

        // VVC: a picture is a PH unit and its slices, or one slice that
        // carries the picture header; what precedes it goes with it.
        let nal = |t: u8, first: u8| vec![0, t << 3 | 1, first];
        let (sps, aps, ph) = (nal(15, 1), nal(17, 1), nal(19, 0x80));
        let (slice, whole, suffix) = (nal(0, 0x40), nal(0, 0x80), nal(24, 1));
        let stream = [
            &sps, &ph, &slice, &slice, &suffix, &aps, &ph, &slice, &whole, &whole,
        ];
        let stream: Vec<&[u8]> = stream.iter().map(|n| &n[..]).collect();
        let units = split_access_units(NalCodec::Vvc, &stream);
        assert_eq!(
            units.iter().map(Vec::len).collect::<Vec<_>>(),
            [5, 3, 1, 1],
            "{units:?}"
        );
    }

    /// Sets of different ids live side by side, one with a known id
    /// replaces its predecessor, and the active SPS moves to the front.
    #[test]
    fn parameter_sets_are_filed_by_id() {
        // PPS_H264 starts with pps_id ue(0) = "1", sps_id ue(0) = "1";
        // 0b0101_1010 starts with pps_id 1 = "010", sps_id 0 = "1".
        const PPS_1: &[u8] = &[0x68, 0x5A, 0x3C, 0xB2];
        const PPS_1_NEW: &[u8] = &[0x68, 0x5B, 0x3C, 0xB2];
        let mut ps = ParamSets::default();
        for nal in [PPS_H264, PPS_1, PPS_H264, PPS_1_NEW] {
            ps.file(NalCodec::H264, 2, nal);
        }
        assert_eq!(ps.sets[2], [PPS_H264, PPS_1_NEW]);

        // HEVC VPS ids are the top four payload bits.
        let vps = |id: u8| vec![0x40, 0x01, id << 4 | 0x0C];
        for id in [0, 1, 1, 2] {
            ps.file(NalCodec::Hevc, 0, &vps(id));
        }
        assert_eq!(ps.sets[0], [vps(0), vps(1), vps(2)]);

        ps.file(NalCodec::H264, 1, SPS_H264);
        ps.activate_sps(NalCodec::H264, 7);
        assert_eq!(ps.sets[1].len(), 1);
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

    #[test]
    fn random_access_units_and_layers() {
        let h264 = |unit: &[&[u8]]| NalCodec::H264.is_random_access(unit);
        let p: &[u8] = &[0x41, 0x9A];
        // user_data_unregistered (5, two bytes), then recovery_point (6).
        let recovery: &[u8] = &[0x06, 0x05, 0x02, 0xAA, 0xBB, 0x06, 0x01, 0xC4, 0x80];
        assert!(h264(&[&[0x65, 0x88]]));
        assert!(h264(&[recovery, p]));
        assert!(!h264(&[&recovery[..5], p]));
        assert!(!h264(&[p]));
        // A size that overruns the message ends the walk.
        assert!(!has_recovery_point(&[0x05, 0xFF, 0xFF]));

        let hevc = |t: u8| NalCodec::Hevc.is_random_access(&[&[t << 1, 1, 0x80]]);
        assert!(hevc(19) && hevc(21) && !hevc(1) && !hevc(8));

        assert!(NalCodec::Hevc.is_base_layer(&[0x02, 0x01]));
        assert!(!NalCodec::Hevc.is_base_layer(&[0x02, 0x09])); // layer 1
        assert!(!NalCodec::Hevc.is_base_layer(&[0x03, 0x01])); // layer 32
    }

    #[test]
    fn avcc_and_hvcc_records_parse() {
        let mut avcc = vec![1, 0x64, 0x00, 0x0A, 0xFF, 0xE1];
        avcc.extend_from_slice(&(SPS_H264.len() as u16).to_be_bytes());
        avcc.extend_from_slice(SPS_H264);
        avcc.push(1);
        avcc.extend_from_slice(&(PPS_H264.len() as u16).to_be_bytes());
        avcc.extend_from_slice(PPS_H264);
        let ps = ParamSets::from_extradata(NalCodec::H264, &avcc).expect("avcC");
        assert_eq!(ps.length_size, Some(4));
        assert_eq!(ps.sets[1], vec![SPS_H264.to_vec()]);
        assert_eq!(ps.sets[2], vec![PPS_H264.to_vec()]);
        assert!(ParamSets::from_extradata(NalCodec::H264, &avcc[..10]).is_none());

        let vps: &[u8] = &[0x40, 0x01, 0x0C, 0x01];
        let sps: &[u8] = &[0x42, 0x01, 0x01, 0x01];
        let pps: &[u8] = &[0x44, 0x01, 0xC0];
        let mut hvcc = vec![1u8; 22];
        hvcc[21] = 0x0F; // lengthSizeMinusOne = 3
        hvcc.push(3);
        for (t, n) in [(32u8, vps), (33, sps), (34, pps)] {
            hvcc.push(0x80 | t);
            hvcc.extend_from_slice(&1u16.to_be_bytes());
            hvcc.extend_from_slice(&(n.len() as u16).to_be_bytes());
            hvcc.extend_from_slice(n);
        }
        let ps = ParamSets::from_extradata(NalCodec::Hevc, &hvcc).expect("hvcC");
        assert_eq!(ps.length_size, Some(4));
        assert_eq!(
            ps.sets,
            [vec![vps.to_vec()], vec![sps.to_vec()], vec![pps.to_vec()]]
        );

        // vvcC: with a profile / tier / level block (one constraint
        // byte, one sublayer level, one sub-profile), 2-byte lengths, an
        // OPI array (which has no count), an APS the sets leave out, and
        // the version / flags word of the box or not.
        let mut vvcc = vec![0b1111_1011, 0x00, 0b0010_0101, 0x1F, 0x01, 0x02, 0x33, 0x00];
        vvcc.extend([0x80, 0x22, 1, 0, 0, 0, 7, 0, 64, 0, 48, 0, 0, 5]);
        vvcc.extend([0x0C, 0, 2, 0x00, 0x61]);
        let (vps, sps, pps): (&[u8], &[u8], &[u8]) = (&[0, 0x71, 1], &[0, 0x79, 2], &[0, 0x81, 3]);
        for (t, n) in [(14u8, vps), (15, sps), (16, pps), (17, &[0, 0x89, 4])] {
            vvcc.extend([0x80 | t, 0, 1, 0, n.len() as u8]);
            vvcc.extend_from_slice(n);
        }
        let ps = ParamSets::from_extradata(NalCodec::Vvc, &vvcc).expect("vvcC");
        assert_eq!(ps.length_size, Some(2));
        assert_eq!(
            ps.sets,
            [vec![vps.to_vec()], vec![sps.to_vec()], vec![pps.to_vec()]]
        );
        let boxed = [&[0; 4], &vvcc[..]].concat();
        assert_eq!(
            ParamSets::from_extradata(NalCodec::Vvc, &boxed),
            Some(ps.clone())
        );
        assert!(ParamSets::from_extradata(NalCodec::Vvc, &vvcc[..40]).is_none());
        // The record goes to CoreMedia as it came, but for the lengths.
        let mut atom = boxed;
        atom[4] = 0xFF;
        assert_eq!(vvcc_atom(&ps), atom);
        // A set it does not have makes it stale.
        let mut ps = ps;
        ps.file(NalCodec::Vvc, 2, &[0, 0x81, 0xF3]);
        assert_eq!(vvcc_atom(&ps)[..6], [0, 0, 0, 0, 0xFE, 3]);

        // Annex-B extradata is accepted too; empty is None.
        let mut annexb = vec![0, 0, 0, 1];
        annexb.extend_from_slice(SPS_H264);
        annexb.extend_from_slice(&[0, 0, 0, 1]);
        annexb.extend_from_slice(PPS_H264);
        let ps = ParamSets::from_extradata(NalCodec::H264, &annexb).expect("annex b");
        assert_eq!(ps.length_size, None);
        assert!(ps.is_complete());
        assert!(ParamSets::from_extradata(NalCodec::H264, &[]).is_none());
    }
}

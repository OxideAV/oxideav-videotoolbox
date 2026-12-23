//! Just enough H.264 / H.265 / H.266 header parsing to put VideoToolbox's output
//! back into display order.
//!
//! VideoToolbox hands decoded pictures back in *decode* order (measured
//! on the M-series media engine: `kVTDecodeFrame_EnableTemporalProcessing`
//! only defers the callbacks, it never re-orders them, whatever the
//! presentation stamps say). The pure-Rust decoders emit display order,
//! so the bridge derives each picture's order count from its slice
//! header — ITU-T H.264 §8.2.1 (all three `pic_order_cnt_type`s) and
//! ITU-T H.265 / H.266 §8.3.1 — and holds pictures in a bounded buffer sized by
//! the stream's own reorder depth (H.264 VUI `max_num_reorder_frames`,
//! else the level's `MaxDpbFrames` per Table A-1; H.265
//! `sps_max_num_reorder_pics`; H.266 `dpb_max_num_reorder_pics`).
//!
//! Only the syntax elements on the way to those values are read: SPS
//! §7.3.2.1.1 (with the scaling lists and VUI walked over), PPS §7.3.2.2
//! up to `bottom_field_pic_order_in_frame_present_flag`, slice header
//! §7.3.3 up to the order-count fields, and the H.265 twins §7.3.2.2.1 /
//! §7.3.2.3.1 / §7.3.6.1.
//!
//! `memory_management_control_operation` 5, which restarts the order
//! count like an IDR picture does, sits past the reference-list syntax:
//! [`has_mmco5`] reads that far with the `oxideav-bitstream` parser.

use std::collections::HashMap;

use oxideav_bitstream::h264::stream::{H264Event, H264Parser};
use oxideav_core::{ColorSignal, PixelFormat};

/// Exp-Golomb bit reader over an RBSP (emulation-prevention bytes removed).
pub struct BitReader {
    data: Vec<u8>,
    pos: usize,
}

impl BitReader {
    /// Reader over the start of a slice NAL unit's payload. The fields
    /// read here sit in the first few dozen bytes; the slice data after
    /// them can run to megabytes.
    fn slice_header(nal_payload: &[u8]) -> Self {
        const HEAD: usize = 128;
        Self::new(&nal_payload[..nal_payload.len().min(HEAD)])
    }

    /// Reader over the payload that follows a NAL unit header.
    pub fn new(nal_payload: &[u8]) -> Self {
        // Remove emulation_prevention_three_byte (§7.4.1 / H.265 §7.4.2).
        let mut data = Vec::with_capacity(nal_payload.len());
        let mut zeros = 0usize;
        for &b in nal_payload {
            if zeros >= 2 && b == 3 {
                zeros = 0;
                continue;
            }
            data.push(b);
            zeros = if b == 0 { zeros + 1 } else { 0 };
        }
        Self { data, pos: 0 }
    }

    pub fn bit(&mut self) -> Option<u32> {
        let byte = *self.data.get(self.pos / 8)?;
        let bit = (byte >> (7 - (self.pos % 8))) & 1;
        self.pos += 1;
        Some(bit as u32)
    }

    pub fn flag(&mut self) -> Option<bool> {
        self.bit().map(|b| b == 1)
    }

    pub fn bits(&mut self, n: usize) -> Option<u32> {
        let mut v = 0u32;
        for _ in 0..n {
            v = (v << 1) | self.bit()?;
        }
        Some(v)
    }

    pub fn skip(&mut self, n: usize) -> Option<()> {
        if self.pos + n > self.data.len() * 8 {
            return None;
        }
        self.pos += n;
        Some(())
    }

    /// `ue(v)` (§9.1).
    pub fn ue(&mut self) -> Option<u32> {
        let mut zeros = 0usize;
        while self.bit()? == 0 {
            zeros += 1;
            if zeros > 31 {
                return None;
            }
        }
        let suffix = self.bits(zeros)?;
        Some((1u32 << zeros) - 1 + suffix)
    }

    /// `ue(v)` of an element the standard bounds by `max`; `None` past
    /// it, so no corrupt parameter set gets to overflow a later sum or
    /// shift.
    fn ue_up_to(&mut self, max: u32) -> Option<u32> {
        self.ue().filter(|&v| v <= max)
    }

    /// `se(v)` (§9.1.1, Table 9-3): codeNum k ↦ (−1)^(k+1) ⌈k/2⌉.
    pub fn se(&mut self) -> Option<i32> {
        let k = self.ue()? as i64;
        let v = (k + 1) / 2;
        Some(if k % 2 == 1 { v } else { -v } as i32)
    }
}

// ─────────────────────────── H.264 ────────────────────────────────────────────

/// The H.264 sequence parameter set fields this crate uses.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct H264Sps {
    pub id: u32,
    pub profile_idc: u32,
    pub level_idc: u32,
    pub chroma_format_idc: u32,
    pub bit_depth: u32,
    pub separate_colour_plane: bool,
    pub log2_max_frame_num: u32,
    pub pic_order_cnt_type: u32,
    pub log2_max_pic_order_cnt_lsb: u32,
    pub delta_pic_order_always_zero: bool,
    pub offset_for_non_ref_pic: i32,
    pub offset_for_top_to_bottom_field: i32,
    pub offset_for_ref_frame: Vec<i32>,
    pub max_num_ref_frames: u32,
    pub pic_width_in_mbs: u32,
    pub frame_height_in_mbs: u32,
    pub frame_mbs_only: bool,
    /// VUI `max_num_reorder_frames` when `bitstream_restriction_flag`.
    pub max_num_reorder_frames: Option<u32>,
    /// VUI `video_signal_type`; unspecified when absent.
    pub color: ColorSignal,
}

impl H264Sps {
    /// Parse an SPS NAL unit (header byte included), §7.3.2.1.1.
    pub fn parse(nal: &[u8]) -> Option<Self> {
        let mut r = BitReader::new(nal.get(1..)?);
        let profile_idc = r.bits(8)?;
        r.skip(8)?; // constraint_set0..5 + reserved_zero_2bits
        let level_idc = r.bits(8)?;
        let id = r.ue()?;
        let (mut chroma_format_idc, mut bit_depth, mut separate_colour_plane) = (1, 8, false);
        if matches!(
            profile_idc,
            100 | 110 | 122 | 244 | 44 | 83 | 86 | 118 | 128 | 138 | 139 | 134 | 135
        ) {
            chroma_format_idc = r.ue()?;
            if chroma_format_idc == 3 {
                separate_colour_plane = r.flag()?;
            }
            bit_depth = r.ue_up_to(6)? + 8;
            r.ue()?; // bit_depth_chroma_minus8
            r.skip(1)?; // qpprime_y_zero_transform_bypass_flag
            if r.flag()? {
                // seq_scaling_matrix_present_flag
                let lists = if chroma_format_idc != 3 { 8 } else { 12 };
                for i in 0..lists {
                    if r.flag()? {
                        skip_scaling_list(&mut r, if i < 6 { 16 } else { 64 })?;
                    }
                }
            }
        }
        let log2_max_frame_num = r.ue_up_to(12)? + 4;
        let pic_order_cnt_type = r.ue()?;
        let mut log2_max_pic_order_cnt_lsb = 0;
        let mut delta_pic_order_always_zero = false;
        let mut offset_for_non_ref_pic = 0;
        let mut offset_for_top_to_bottom_field = 0;
        let mut offset_for_ref_frame = Vec::new();
        if pic_order_cnt_type == 0 {
            log2_max_pic_order_cnt_lsb = r.ue_up_to(12)? + 4;
        } else if pic_order_cnt_type == 1 {
            delta_pic_order_always_zero = r.flag()?;
            offset_for_non_ref_pic = r.se()?;
            offset_for_top_to_bottom_field = r.se()?;
            let n = r.ue()?;
            if n > 255 {
                return None;
            }
            for _ in 0..n {
                offset_for_ref_frame.push(r.se()?);
            }
        }
        let max_num_ref_frames = r.ue()?;
        r.skip(1)?; // gaps_in_frame_num_value_allowed_flag
        // Far above what any level allows (§A.3.1).
        const MAX_MBS_PER_SIDE: u32 = 1 << 14;
        let pic_width_in_mbs = r.ue_up_to(MAX_MBS_PER_SIDE)? + 1;
        let pic_height_in_map_units = r.ue_up_to(MAX_MBS_PER_SIDE)? + 1;
        let frame_mbs_only = r.flag()?;
        if !frame_mbs_only {
            r.skip(1)?; // mb_adaptive_frame_field_flag
        }
        r.skip(1)?; // direct_8x8_inference_flag
        if r.flag()? {
            // frame_cropping_flag
            for _ in 0..4 {
                r.ue()?;
            }
        }
        let mut color = ColorSignal::unspecified();
        let mut max_num_reorder_frames = None;
        if r.flag()? {
            // vui_parameters_present_flag — walked only as far as needed;
            // a truncated VUI just leaves the depth unknown.
            max_num_reorder_frames = parse_vui(&mut r, &mut color);
        }
        Some(H264Sps {
            id,
            profile_idc,
            level_idc,
            chroma_format_idc,
            bit_depth,
            separate_colour_plane,
            log2_max_frame_num,
            pic_order_cnt_type,
            log2_max_pic_order_cnt_lsb,
            delta_pic_order_always_zero,
            offset_for_non_ref_pic,
            offset_for_top_to_bottom_field,
            offset_for_ref_frame,
            max_num_ref_frames,
            pic_width_in_mbs,
            frame_height_in_mbs: pic_height_in_map_units * if frame_mbs_only { 1 } else { 2 },
            frame_mbs_only,
            max_num_reorder_frames,
            color,
        })
    }

    /// Planar label of the coded layout (`None` for depths the core enum
    /// does not name).
    pub fn pixel_format(&self) -> Option<PixelFormat> {
        layout_label(self.chroma_format_idc, self.bit_depth)
    }

    /// Pictures that may precede a picture in decode order yet follow it
    /// in output order: VUI `max_num_reorder_frames` when signalled,
    /// otherwise 0 for `pic_order_cnt_type == 2` (output order is decode
    /// order, §8.2.1.3) and the level's `MaxDpbFrames` (Table A-1
    /// `MaxDpbMbs` over the frame size, at most 16) for the rest.
    pub fn reorder_depth(&self) -> usize {
        if let Some(n) = self.max_num_reorder_frames {
            return n.min(16) as usize;
        }
        if self.pic_order_cnt_type == 2 {
            return 0;
        }
        let frame_mbs = (self.pic_width_in_mbs * self.frame_height_in_mbs).max(1);
        (max_dpb_mbs(self.level_idc) / frame_mbs).clamp(1, 16) as usize
    }

    /// Whether [`reorder_depth`](Self::reorder_depth) is what the stream
    /// states, rather than the upper bound of its level.
    pub fn reorder_depth_is_exact(&self) -> bool {
        self.max_num_reorder_frames.is_some() || self.pic_order_cnt_type == 2
    }
}

/// §7.3.2.1.1.1 `scaling_list( )`: walk the `delta_scale` entries.
fn skip_scaling_list(r: &mut BitReader, size: usize) -> Option<()> {
    let mut last = 8i32;
    let mut next = 8i32;
    for _ in 0..size {
        if next != 0 {
            let delta = r.se().filter(|d| (-128..=127).contains(d))?;
            next = (last + delta + 256) % 256;
        }
        last = if next == 0 { last } else { next };
    }
    Some(())
}

/// Annex E `vui_parameters( )` as far as `max_num_reorder_frames`,
/// filing the `video_signal_type` on the way.
fn parse_vui(r: &mut BitReader, color: &mut ColorSignal) -> Option<u32> {
    if r.flag()? {
        // aspect_ratio_info_present_flag
        if r.bits(8)? == 255 {
            r.skip(32)?; // sar_width + sar_height
        }
    }
    if r.flag()? {
        r.skip(1)?; // overscan_appropriate_flag
    }
    if r.flag()? {
        // video_signal_type_present_flag
        r.skip(3)?; // video_format
        let full_range = r.flag()?;
        let mut points = [2; 3];
        if r.flag()? {
            // colour_description_present_flag
            for p in &mut points {
                *p = r.bits(8)? as u8;
            }
        }
        let [primaries, transfer, matrix] = points;
        *color = ColorSignal::from_code_points(primaries, transfer, matrix, full_range);
    }
    if r.flag()? {
        // chroma_loc_info_present_flag
        r.ue()?;
        r.ue()?;
    }
    if r.flag()? {
        // timing_info_present_flag
        r.skip(65)?;
    }
    let nal_hrd = r.flag()?;
    if nal_hrd {
        skip_hrd(r)?;
    }
    let vcl_hrd = r.flag()?;
    if vcl_hrd {
        skip_hrd(r)?;
    }
    if nal_hrd || vcl_hrd {
        r.skip(1)?; // low_delay_hrd_flag
    }
    r.skip(1)?; // pic_struct_present_flag
    if !r.flag()? {
        // bitstream_restriction_flag
        return None;
    }
    r.skip(1)?; // motion_vectors_over_pic_boundaries_flag
    for _ in 0..4 {
        r.ue()?;
    }
    r.ue() // max_num_reorder_frames
}

/// Annex E.1.2 `hrd_parameters( )`.
fn skip_hrd(r: &mut BitReader) -> Option<()> {
    let cpb_cnt = r.ue()? + 1;
    if cpb_cnt > 32 {
        return None;
    }
    r.skip(8)?; // bit_rate_scale + cpb_size_scale
    for _ in 0..cpb_cnt {
        r.ue()?;
        r.ue()?;
        r.skip(1)?;
    }
    r.skip(20)
}

/// Table A-1 `MaxDpbMbs` by `level_idc` (level 1b shares `level_idc`
/// 11 with constraint_set3 or uses 9; both map to 396 here).
fn max_dpb_mbs(level_idc: u32) -> u32 {
    match level_idc {
        9 | 10 => 396,
        11 => 900,
        12 | 13 | 20 => 2376,
        21 => 4752,
        22 | 30 => 8100,
        31 => 18000,
        32 => 20480,
        40 | 41 => 32768,
        42 => 34816,
        50 => 110_400,
        51 | 52 => 184_320,
        _ => 696_320, // 6, 6.1, 6.2 and anything newer
    }
}

/// The H.264 picture parameter set fields this crate uses (§7.3.2.2).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct H264Pps {
    pub id: u32,
    pub sps_id: u32,
    pub bottom_field_pic_order_in_frame_present: bool,
}

impl H264Pps {
    pub fn parse(nal: &[u8]) -> Option<Self> {
        let mut r = BitReader::new(nal.get(1..)?);
        let id = r.ue()?;
        let sps_id = r.ue()?;
        r.skip(1)?; // entropy_coding_mode_flag
        let bottom_field_pic_order_in_frame_present = r.flag()?;
        Some(H264Pps {
            id,
            sps_id,
            bottom_field_pic_order_in_frame_present,
        })
    }
}

/// Order-count-relevant fields of one H.264 coded picture.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct H264PictureInfo {
    pub idr: bool,
    pub reference: bool,
    pub frame_num: u32,
    pub field_pic: bool,
    pub bottom_field: bool,
    pub pic_order_cnt_lsb: u32,
    pub delta_pic_order_cnt_bottom: i32,
    pub delta_pic_order_cnt: [i32; 2],
    pub sps_id: u32,
    /// The picture carries `memory_management_control_operation` 5: once
    /// decoded it counts as the start of a sequence. The caller fills
    /// this in, see [`has_mmco5`].
    pub mmco5: bool,
}

/// Whether the slice in `nal` (header byte included) carries
/// `memory_management_control_operation` 5 (§7.4.3.3): every earlier
/// picture stops being a reference and the order count starts over at
/// this one (§8.2.1). `parser` holds the stream's parameter sets. A
/// header it cannot read is taken not to.
pub fn has_mmco5(parser: &mut H264Parser, nal: &[u8]) -> bool {
    // The lists and weights before the marking commands take at most a
    // few hundred bytes.
    const HEAD: usize = 1024;
    // Only a reference picture has marking commands, and an IDR picture
    // restarts the count anyway.
    if !nal.first().is_some_and(|b| b & 0x60 != 0 && b & 0x1F == 1) {
        return false;
    }
    matches!(
        parser.process_nal(&nal[..nal.len().min(HEAD)]),
        Ok(H264Event::Slice(s)) if s.header.has_mmco5()
    )
}

/// Parse the slice header of `nal` (a VCL NAL unit, header byte included)
/// up to the order-count fields (§7.3.3).
pub fn h264_slice_info(
    nal: &[u8],
    sps_by_id: &HashMap<u32, H264Sps>,
    pps_by_id: &HashMap<u32, H264Pps>,
) -> Option<H264PictureInfo> {
    let nal_ref_idc = (nal.first()? >> 5) & 3;
    let nal_unit_type = nal[0] & 0x1F;
    let idr = nal_unit_type == 5;
    let mut r = BitReader::slice_header(&nal[1..]);
    r.ue()?; // first_mb_in_slice
    r.ue()?; // slice_type
    let pps = pps_by_id.get(&r.ue()?)?;
    let sps = sps_by_id.get(&pps.sps_id)?;
    if sps.separate_colour_plane {
        r.skip(2)?; // colour_plane_id
    }
    let frame_num = r.bits(sps.log2_max_frame_num as usize)?;
    let (mut field_pic, mut bottom_field) = (false, false);
    if !sps.frame_mbs_only {
        field_pic = r.flag()?;
        if field_pic {
            bottom_field = r.flag()?;
        }
    }
    if idr {
        r.ue()?; // idr_pic_id
    }
    let mut pic_order_cnt_lsb = 0;
    let mut delta_pic_order_cnt_bottom = 0;
    let mut delta_pic_order_cnt = [0i32; 2];
    if sps.pic_order_cnt_type == 0 {
        pic_order_cnt_lsb = r.bits(sps.log2_max_pic_order_cnt_lsb as usize)?;
        if pps.bottom_field_pic_order_in_frame_present && !field_pic {
            delta_pic_order_cnt_bottom = r.se()?;
        }
    } else if sps.pic_order_cnt_type == 1 && !sps.delta_pic_order_always_zero {
        delta_pic_order_cnt[0] = r.se()?;
        if pps.bottom_field_pic_order_in_frame_present && !field_pic {
            delta_pic_order_cnt[1] = r.se()?;
        }
    }
    Some(H264PictureInfo {
        idr,
        reference: nal_ref_idc != 0,
        frame_num,
        field_pic,
        bottom_field,
        pic_order_cnt_lsb,
        delta_pic_order_cnt_bottom,
        delta_pic_order_cnt,
        sps_id: sps.id,
        mmco5: false,
    })
}

/// §8.2.1 picture-order-count state across a coded video sequence.
#[derive(Clone, Debug, Default)]
pub struct H264PocState {
    prev_pic_order_cnt_msb: i64,
    prev_pic_order_cnt_lsb: i64,
    prev_frame_num_offset: i64,
    prev_frame_num: i64,
}

impl H264PocState {
    /// `PicOrderCnt( )` of the picture (`Min( TopFieldOrderCnt,
    /// BottomFieldOrderCnt )` for a frame, the field's own count for a
    /// field), updating the state for the next picture. A picture with
    /// `memory_management_control_operation` 5 counts 0, as if the
    /// sequence started there.
    pub fn next(&mut self, sps: &H264Sps, p: &H264PictureInfo) -> i64 {
        let (top, bottom) = match sps.pic_order_cnt_type {
            0 => {
                let max_lsb = 1i64 << sps.log2_max_pic_order_cnt_lsb;
                let (prev_msb, prev_lsb) = if p.idr {
                    (0, 0)
                } else {
                    (self.prev_pic_order_cnt_msb, self.prev_pic_order_cnt_lsb)
                };
                let lsb = p.pic_order_cnt_lsb as i64;
                let msb = if lsb < prev_lsb && prev_lsb - lsb >= max_lsb / 2 {
                    prev_msb + max_lsb
                } else if lsb > prev_lsb && lsb - prev_lsb > max_lsb / 2 {
                    prev_msb - max_lsb
                } else {
                    prev_msb
                };
                let top = msb + lsb;
                let bottom = if !p.field_pic {
                    top + p.delta_pic_order_cnt_bottom as i64
                } else {
                    msb + lsb
                };
                if p.reference {
                    self.prev_pic_order_cnt_msb = msb;
                    self.prev_pic_order_cnt_lsb = lsb;
                }
                (top, bottom)
            }
            1 => {
                let frame_num_offset = self.frame_num_offset(sps, p);
                let cycle = sps.offset_for_ref_frame.len() as i64;
                let mut abs_frame_num = if cycle != 0 {
                    frame_num_offset + p.frame_num as i64
                } else {
                    0
                };
                if !p.reference && abs_frame_num > 0 {
                    abs_frame_num -= 1;
                }
                let mut expected = 0i64;
                if abs_frame_num > 0 {
                    let cycle_cnt = (abs_frame_num - 1) / cycle;
                    let in_cycle = ((abs_frame_num - 1) % cycle) as usize;
                    let expected_delta: i64 =
                        sps.offset_for_ref_frame.iter().map(|&o| o as i64).sum();
                    expected = cycle_cnt * expected_delta;
                    for &o in &sps.offset_for_ref_frame[..=in_cycle] {
                        expected += o as i64;
                    }
                }
                if !p.reference {
                    expected += sps.offset_for_non_ref_pic as i64;
                }
                let d0 = p.delta_pic_order_cnt[0] as i64;
                let (top, bottom) = if !p.field_pic {
                    let top = expected + d0;
                    (
                        top,
                        top + sps.offset_for_top_to_bottom_field as i64
                            + p.delta_pic_order_cnt[1] as i64,
                    )
                } else if !p.bottom_field {
                    (expected + d0, expected + d0)
                } else {
                    let b = expected + sps.offset_for_top_to_bottom_field as i64 + d0;
                    (b, b)
                };
                self.prev_frame_num_offset = frame_num_offset;
                self.prev_frame_num = p.frame_num as i64;
                (top, bottom)
            }
            _ => {
                let frame_num_offset = self.frame_num_offset(sps, p);
                let temp = if p.idr {
                    0
                } else if !p.reference {
                    2 * (frame_num_offset + p.frame_num as i64) - 1
                } else {
                    2 * (frame_num_offset + p.frame_num as i64)
                };
                self.prev_frame_num_offset = frame_num_offset;
                self.prev_frame_num = p.frame_num as i64;
                (temp, temp)
            }
        };
        let count = if !p.field_pic {
            top.min(bottom)
        } else if p.bottom_field {
            bottom
        } else {
            top
        };
        if !p.mmco5 {
            return count;
        }
        // §8.2.1: its own count is subtracted from both field counts,
        // and what follows counts from there.
        *self = Self {
            prev_pic_order_cnt_lsb: if p.bottom_field { 0 } else { top - count },
            ..Self::default()
        };
        0
    }

    /// §8.2.1.2 / §8.2.1.3 `FrameNumOffset`.
    fn frame_num_offset(&self, sps: &H264Sps, p: &H264PictureInfo) -> i64 {
        if p.idr {
            0
        } else if self.prev_frame_num > p.frame_num as i64 {
            self.prev_frame_num_offset + (1i64 << sps.log2_max_frame_num)
        } else {
            self.prev_frame_num_offset
        }
    }
}

// ─────────────────────────── H.265 ────────────────────────────────────────────

/// The H.265 sequence parameter set fields this crate uses.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HevcSps {
    pub id: u32,
    pub chroma_format_idc: u32,
    pub bit_depth: u32,
    pub separate_colour_plane: bool,
    pub log2_max_pic_order_cnt_lsb: u32,
    /// `sps_max_num_reorder_pics[ sps_max_sub_layers_minus1 ]`.
    pub max_num_reorder_pics: u32,
}

impl HevcSps {
    /// Parse an SPS NAL unit (two header bytes included), §7.3.2.2.1,
    /// walking the §7.3.3 `profile_tier_level( 1, sps_max_sub_layers_minus1 )`
    /// structure first (96 general bits, two flag bits per sub-layer
    /// padded to 16 bits, then 88 / 8 bits per sub-layer with a present
    /// profile / level).
    pub fn parse(nal: &[u8]) -> Option<Self> {
        let mut r = BitReader::new(nal.get(2..)?);
        r.skip(4)?; // sps_video_parameter_set_id
        let max_sub_layers_minus1 = r.bits(3)? as usize;
        r.skip(1)?; // sps_temporal_id_nesting_flag
        r.skip(96)?; // general profile / tier / level
        let mut profile_present = [false; 8];
        let mut level_present = [false; 8];
        for i in 0..max_sub_layers_minus1 {
            profile_present[i] = r.flag()?;
            level_present[i] = r.flag()?;
        }
        if max_sub_layers_minus1 > 0 {
            r.skip(2 * (8 - max_sub_layers_minus1))?;
        }
        for i in 0..max_sub_layers_minus1 {
            if profile_present[i] {
                r.skip(88)?;
            }
            if level_present[i] {
                r.skip(8)?;
            }
        }
        let id = r.ue()?;
        let chroma_format_idc = r.ue()?;
        let mut separate_colour_plane = false;
        if chroma_format_idc == 3 {
            separate_colour_plane = r.flag()?;
        }
        r.ue()?; // pic_width_in_luma_samples
        r.ue()?; // pic_height_in_luma_samples
        if r.flag()? {
            for _ in 0..4 {
                r.ue()?; // conf_win_*_offset
            }
        }
        let bit_depth = r.ue_up_to(8)? + 8;
        r.ue()?; // bit_depth_chroma_minus8
        let log2_max_pic_order_cnt_lsb = r.ue_up_to(12)? + 4;
        let ordering_info_present = r.flag()?;
        let first = if ordering_info_present {
            0
        } else {
            max_sub_layers_minus1
        };
        let mut max_num_reorder_pics = 0;
        for _ in first..=max_sub_layers_minus1 {
            r.ue()?; // sps_max_dec_pic_buffering_minus1
            max_num_reorder_pics = r.ue()?;
            r.ue()?; // sps_max_latency_increase_plus1
        }
        Some(HevcSps {
            id,
            chroma_format_idc,
            bit_depth,
            separate_colour_plane,
            log2_max_pic_order_cnt_lsb,
            max_num_reorder_pics,
        })
    }

    pub fn pixel_format(&self) -> Option<PixelFormat> {
        layout_label(self.chroma_format_idc, self.bit_depth)
    }

    pub fn reorder_depth(&self) -> usize {
        self.max_num_reorder_pics.min(16) as usize
    }
}

/// The H.265 picture parameter set fields this crate uses (§7.3.2.3.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HevcPps {
    pub id: u32,
    pub sps_id: u32,
    pub dependent_slice_segments_enabled: bool,
    pub output_flag_present: bool,
    pub num_extra_slice_header_bits: u32,
}

impl HevcPps {
    pub fn parse(nal: &[u8]) -> Option<Self> {
        let mut r = BitReader::new(nal.get(2..)?);
        Some(HevcPps {
            id: r.ue()?,
            sps_id: r.ue()?,
            dependent_slice_segments_enabled: r.flag()?,
            output_flag_present: r.flag()?,
            num_extra_slice_header_bits: r.bits(3)?,
        })
    }
}

/// Order-count-relevant fields of one H.265 coded picture.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HevcPictureInfo {
    pub nal_unit_type: u8,
    pub temporal_id: u32,
    pub pic_order_cnt_lsb: u32,
    pub sps_id: u32,
}

impl HevcPictureInfo {
    /// IRAP picture (§3: BLA / IDR / CRA / reserved 22–23).
    pub fn is_irap(&self) -> bool {
        (16..=23).contains(&self.nal_unit_type)
    }

    /// `true` for the sub-layer non-reference, RADL and RASL pictures
    /// that never become `prevTid0Pic` (§8.3.1).
    fn excluded_from_prev_tid0(&self) -> bool {
        let t = self.nal_unit_type;
        (t <= 14 && t.is_multiple_of(2)) || (6..=9).contains(&t)
    }
}

/// Parse the first slice segment header of `nal` (a VCL NAL unit, two
/// header bytes included) up to `slice_pic_order_cnt_lsb` (§7.3.6.1).
/// `None` for a dependent / non-first slice segment or on any parse
/// failure.
pub fn hevc_slice_info(
    nal: &[u8],
    sps_by_id: &HashMap<u32, HevcSps>,
    pps_by_id: &HashMap<u32, HevcPps>,
) -> Option<HevcPictureInfo> {
    let nal_unit_type = (nal.first()? >> 1) & 0x3F;
    let temporal_id = (nal.get(1)? & 0x07).checked_sub(1)? as u32;
    let mut r = BitReader::slice_header(&nal[2..]);
    if !r.flag()? {
        return None; // not the first slice segment of the picture
    }
    if (16..=23).contains(&nal_unit_type) {
        r.skip(1)?; // no_output_of_prior_pics_flag
    }
    let pps = pps_by_id.get(&r.ue()?)?;
    let sps = sps_by_id.get(&pps.sps_id)?;
    r.skip(pps.num_extra_slice_header_bits as usize)?;
    r.ue()?; // slice_type
    if pps.output_flag_present {
        r.skip(1)?; // pic_output_flag
    }
    if sps.separate_colour_plane {
        r.skip(2)?; // colour_plane_id
    }
    let pic_order_cnt_lsb = if matches!(nal_unit_type, 19 | 20) {
        0
    } else {
        r.bits(sps.log2_max_pic_order_cnt_lsb as usize)?
    };
    Some(HevcPictureInfo {
        nal_unit_type,
        temporal_id,
        pic_order_cnt_lsb,
        sps_id: sps.id,
    })
}

/// §8.3.1 picture-order-count state across a coded video sequence.
#[derive(Clone, Debug, Default)]
pub struct HevcPocState {
    prev_tid0_lsb: i64,
    prev_tid0_msb: i64,
    /// The next IRAP picture starts a new sequence (`NoRaslOutputFlag`
    /// = 1): first picture, after an end-of-sequence NAL unit, or any
    /// IDR / BLA.
    pub sequence_start_pending: bool,
    /// The last IRAP picture started a sequence: the RASL pictures that
    /// follow it refer to pictures before it, which are not there.
    pub skip_rasl: bool,
}

impl HevcPocState {
    pub fn new() -> Self {
        Self {
            sequence_start_pending: true,
            ..Default::default()
        }
    }

    /// `PicOrderCntVal` of the picture, updating the state. Returns the
    /// count and whether the picture started a new coded video sequence.
    pub fn next(&mut self, sps: &HevcSps, p: &HevcPictureInfo) -> (i64, bool) {
        let max_lsb = 1i64 << sps.log2_max_pic_order_cnt_lsb;
        let lsb = p.pic_order_cnt_lsb as i64;
        let starts_sequence =
            p.is_irap() && (self.sequence_start_pending || matches!(p.nal_unit_type, 16..=20));
        let msb = if starts_sequence {
            0
        } else {
            let (prev_lsb, prev_msb) = (self.prev_tid0_lsb, self.prev_tid0_msb);
            if lsb < prev_lsb && prev_lsb - lsb >= max_lsb / 2 {
                prev_msb + max_lsb
            } else if lsb > prev_lsb && lsb - prev_lsb > max_lsb / 2 {
                prev_msb - max_lsb
            } else {
                prev_msb
            }
        };
        if p.temporal_id == 0 && !p.excluded_from_prev_tid0() {
            self.prev_tid0_lsb = lsb;
            self.prev_tid0_msb = msb;
        }
        if p.is_irap() {
            self.skip_rasl = starts_sequence;
        }
        self.sequence_start_pending = false;
        (msb + lsb, starts_sequence)
    }
}

// ─────────────────────────── H.266 ────────────────────────────────────────────

/// The H.266 sequence parameter set fields this crate uses.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VvcSps {
    pub id: u32,
    pub chroma_format_idc: u32,
    pub bit_depth: u32,
    pub log2_max_pic_order_cnt_lsb: u32,
    /// Bits of `ph_poc_msb_cycle_val`, when picture headers can have one.
    pub poc_msb_cycle_len: Option<u32>,
    /// `ph_extra_bit`s in every picture header.
    pub num_extra_ph_bits: u32,
    /// `dpb_max_num_reorder_pics` of the highest sublayer; `None` when
    /// the VPS holds the DPB parameters.
    pub max_num_reorder_pics: Option<u32>,
    /// Largest picture size, less the conformance window.
    pub size: (u32, u32),
    /// VUI colour description; unspecified when absent.
    pub color: ColorSignal,
}

impl VvcSps {
    /// Read an SPS NAL unit (two header bytes included), §7.3.2.4.
    pub fn parse(nal: &[u8]) -> Option<Self> {
        let s = oxideav_bitstream::h266::parse_sps(nal).ok()?;
        let (left, right, top, bottom) = s.sps_conf_win_offsets.unwrap_or_default();
        // The window counts chroma samples (SubWidthC, SubHeightC).
        let (sub_x, sub_y) = match s.sps_chroma_format_idc {
            1 => (2, 2),
            2 => (2, 1),
            _ => (1, 1),
        };
        let crop = |size: u32, a: u32, b: u32, unit: u32| {
            a.checked_add(b)
                .and_then(|n| n.checked_mul(unit))
                .and_then(|n| size.checked_sub(n))
        };
        Some(VvcSps {
            id: s.sps_seq_parameter_set_id.into(),
            chroma_format_idc: s.sps_chroma_format_idc.into(),
            bit_depth: s.bit_depth(),
            log2_max_pic_order_cnt_lsb: s.poc_lsb_width(),
            poc_msb_cycle_len: s.sps_poc_msb_cycle_len_minus1.map(|n| n + 1),
            num_extra_ph_bits: s
                .sps_extra_ph_bit_present_flags
                .iter()
                .map(|&f| u32::from(f))
                .sum(),
            max_num_reorder_pics: s
                .dpb_parameters
                .and_then(|d| d.entries.last().map(|e| e.dpb_max_num_reorder_pics)),
            size: (
                crop(s.sps_pic_width_max_in_luma_samples, left, right, sub_x)?,
                crop(s.sps_pic_height_max_in_luma_samples, top, bottom, sub_y)?,
            ),
            color: s
                .vui_payload
                .and_then(|v| parse_vvc_vui(&v))
                .unwrap_or_default(),
        })
    }

    pub fn pixel_format(&self) -> Option<PixelFormat> {
        layout_label(self.chroma_format_idc, self.bit_depth)
    }

    /// The stated depth, else the largest DPB there is (§A.4.2).
    pub fn reorder_depth(&self) -> usize {
        self.max_num_reorder_pics.unwrap_or(16).min(16) as usize
    }
}

/// Colour description of a `vui_parameters( )` payload (ITU-T H.274
/// §7.2), `None` when it has none.
fn parse_vvc_vui(payload: &[u8]) -> Option<ColorSignal> {
    // Emulation prevention is already undone.
    let mut r = BitReader {
        data: payload.to_vec(),
        pos: 0,
    };
    r.skip(4)?; // progressive, interlaced, non-packed, non-projected
    if r.flag()? {
        // vui_aspect_ratio_info_present_flag
        r.skip(1)?;
        if r.bits(8)? == 255 {
            r.skip(32)?; // vui_sar_width + vui_sar_height
        }
    }
    if r.flag()? {
        r.skip(1)?; // vui_overscan_appropriate_flag
    }
    if !r.flag()? {
        // vui_colour_description_present_flag
        return None;
    }
    let mut point = || r.bits(8).map(|v| v as u8);
    let (primaries, transfer, matrix) = (point()?, point()?, point()?);
    let full_range = r.flag()?;
    Some(ColorSignal::from_code_points(
        primaries, transfer, matrix, full_range,
    ))
}

/// Id and SPS id of an H.266 PPS NAL unit (two header bytes included):
/// `pps_pic_parameter_set_id` u(6), `pps_seq_parameter_set_id` u(4)
/// (§7.3.2.5).
pub fn vvc_pps_ids(nal: &[u8]) -> Option<(u32, u32)> {
    let mut r = BitReader::slice_header(nal.get(2..)?);
    Some((r.bits(6)?, r.bits(4)?))
}

/// Order-count-relevant fields of one H.266 coded picture.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VvcPictureInfo {
    pub nal_unit_type: u8,
    pub temporal_id: u32,
    /// `ph_non_ref_pic_flag`.
    pub non_reference: bool,
    pub pic_order_cnt_lsb: u32,
    /// `ph_poc_msb_cycle_val`, when present.
    pub poc_msb_cycle: Option<u32>,
    pub sps_id: u32,
}

impl VvcPictureInfo {
    /// IRAP picture (IDR / CRA / reserved 11, §3).
    fn is_irap(&self) -> bool {
        matches!(self.nal_unit_type, 7..=9 | 11)
    }
}

/// Read the start of a picture header (§7.3.2.8), up to the order count.
/// `vcl` is the first slice of the picture, `header` the NAL unit its
/// picture header is in: a `PH_NUT` one, or the slice itself.
pub fn vvc_picture_info(
    vcl: &[u8],
    header: &[u8],
    sps_by_id: &HashMap<u32, VvcSps>,
    sps_of_pps: &HashMap<u32, u32>,
) -> Option<VvcPictureInfo> {
    let nal_unit_type = vcl.get(1)? >> 3;
    let temporal_id = u32::from(vcl[1] & 7).checked_sub(1)?;
    let mut r = BitReader::slice_header(header.get(2..)?);
    if header[1] >> 3 < 12 && !r.flag()? {
        return None; // sh_picture_header_in_slice_header_flag
    }
    let gdr_or_irap = r.flag()?;
    let non_reference = r.flag()?;
    let gdr = gdr_or_irap && r.flag()?;
    if r.flag()? {
        // ph_inter_slice_allowed_flag
        r.skip(1)?; // ph_intra_slice_allowed_flag
    }
    let sps = sps_by_id.get(sps_of_pps.get(&r.ue()?)?)?;
    let pic_order_cnt_lsb = r.bits(sps.log2_max_pic_order_cnt_lsb as usize)?;
    if gdr {
        r.ue()?; // ph_recovery_poc_cnt
    }
    r.skip(sps.num_extra_ph_bits as usize)?;
    let poc_msb_cycle = match sps.poc_msb_cycle_len {
        Some(len) if r.flag()? => Some(r.bits(len as usize)?),
        _ => None,
    };
    Some(VvcPictureInfo {
        nal_unit_type,
        temporal_id,
        non_reference,
        pic_order_cnt_lsb,
        poc_msb_cycle,
        sps_id: sps.id,
    })
}

/// §8.3.1 picture-order-count state across a coded layer video sequence.
#[derive(Clone, Debug, Default)]
pub struct VvcPocState {
    prev_tid0_lsb: i64,
    prev_tid0_msb: i64,
    /// The next IRAP or GDR picture starts a new sequence
    /// (`NoOutputBeforeRecoveryFlag` = 1): the first of the stream, or
    /// after an end of sequence. An IDR picture always does.
    pub sequence_start_pending: bool,
    /// As for [`HevcPocState::skip_rasl`].
    pub skip_rasl: bool,
}

impl VvcPocState {
    pub fn new() -> Self {
        Self {
            sequence_start_pending: true,
            ..Default::default()
        }
    }

    /// `PicOrderCntVal` of the picture, updating the state. Returns the
    /// count and whether the picture started a new sequence.
    pub fn next(&mut self, sps: &VvcSps, p: &VvcPictureInfo) -> (i64, bool) {
        const RADL: u8 = 2;
        const RASL: u8 = 3;
        const GDR: u8 = 10;
        let max_lsb = 1i64 << sps.log2_max_pic_order_cnt_lsb;
        let lsb = i64::from(p.pic_order_cnt_lsb);
        let starts_sequence = matches!(p.nal_unit_type, 7 | 8)
            || ((p.is_irap() || p.nal_unit_type == GDR) && self.sequence_start_pending);
        let (prev_lsb, prev_msb) = (self.prev_tid0_lsb, self.prev_tid0_msb);
        let msb = if let Some(cycle) = p.poc_msb_cycle {
            i64::from(cycle) * max_lsb
        } else if starts_sequence {
            0
        } else if lsb < prev_lsb && prev_lsb - lsb >= max_lsb / 2 {
            prev_msb + max_lsb
        } else if lsb > prev_lsb && lsb - prev_lsb > max_lsb / 2 {
            prev_msb - max_lsb
        } else {
            prev_msb
        };
        if p.temporal_id == 0 && !p.non_reference && !matches!(p.nal_unit_type, RADL | RASL) {
            self.prev_tid0_lsb = lsb;
            self.prev_tid0_msb = msb;
        }
        if p.is_irap() {
            self.skip_rasl = starts_sequence;
        }
        self.sequence_start_pending = false;
        (msb + lsb, starts_sequence)
    }
}

/// Planar label of a (chroma_format_idc, bit depth) pair.
pub fn layout_label(chroma_format_idc: u32, bit_depth: u32) -> Option<PixelFormat> {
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

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a NAL payload from a bit string ("0"/"1" characters).
    fn bits(s: &str) -> Vec<u8> {
        let mut s = s.replace(' ', "");
        while !s.len().is_multiple_of(8) {
            s.push('0');
        }
        s.as_bytes()
            .chunks(8)
            .map(|c| u8::from_str_radix(std::str::from_utf8(c).unwrap(), 2).unwrap())
            .collect()
    }

    fn ue(v: u32) -> String {
        let code = v + 1;
        let len = 32 - code.leading_zeros();
        format!(
            "{}{:0width$b}",
            "0".repeat(len as usize - 1),
            code,
            width = len as usize
        )
    }

    fn se(v: i32) -> String {
        ue(if v > 0 {
            2 * v as u32 - 1
        } else {
            (-2 * v) as u32
        })
    }

    #[test]
    fn exp_golomb() {
        let mut r = BitReader::new(&bits(&format!("{}{}{}{}", ue(0), ue(5), se(-3), se(4))));
        assert_eq!(r.ue(), Some(0));
        assert_eq!(r.ue(), Some(5));
        assert_eq!(r.se(), Some(-3));
        assert_eq!(r.se(), Some(4));
        // Emulation prevention bytes vanish.
        let r = BitReader::new(&[0, 0, 3, 1]);
        assert_eq!(r.data, vec![0, 0, 1]);
    }

    /// The High-profile SPS of the 100x60 reproduction fixture (black-box encoder).
    const X264_SPS: &[u8] = &[
        0x67, 0x64, 0x00, 0x0A, 0xAC, 0xD9, 0x47, 0x27, 0x9E, 0xF0, 0x11, 0x00, 0x00, 0x03, 0x00,
        0x01, 0x00, 0x00, 0x03, 0x00, 0x32, 0x0F, 0x12, 0x25, 0x96,
    ];
    const X264_PPS: &[u8] = &[0x68, 0xEB, 0xE3, 0xCB, 0x22, 0xC0];

    #[test]
    fn fixture_sps_pps_parse() {
        let sps = H264Sps::parse(X264_SPS).expect("sps");
        assert_eq!(sps.profile_idc, 100);
        assert_eq!(sps.level_idc, 10);
        assert_eq!(sps.pixel_format(), Some(PixelFormat::Yuv420P));
        assert_eq!(sps.pic_order_cnt_type, 0);
        assert_eq!((sps.pic_width_in_mbs, sps.frame_height_in_mbs), (7, 4));
        assert!(sps.frame_mbs_only);
        // The fixture's encoder writes bitstream_restriction with max_num_reorder_frames = 2
        // for its default B-frame pyramid.
        assert_eq!(sps.max_num_reorder_frames, Some(2));
        assert_eq!(sps.reorder_depth(), 2);
        let pps = H264Pps::parse(X264_PPS).expect("pps");
        assert_eq!((pps.id, pps.sps_id), (0, 0));
    }

    /// `video_signal_type` in the VUI: full range, BT.709 / BT.709 /
    /// BT.709, with the reorder depth after it still found.
    #[test]
    fn vui_colour_signal() {
        let vui = "0 0".to_owned() // no aspect ratio, no overscan
            + "1 101 1 1 00000001 00000001 00000001"
            + "0 0 0 0 0" // no chroma_loc, timing, HRDs, pic_struct
            + "1 1" // bitstream_restriction, mvs over boundaries
            + &[0, 0, 0, 0, 3].map(ue).concat();
        let mut color = ColorSignal::unspecified();
        let depth = parse_vui(&mut BitReader::new(&bits(&vui)), &mut color);
        assert_eq!(depth, Some(3));
        assert_eq!(color, ColorSignal::from_code_points(1, 1, 1, true));
        // Absent: nothing is claimed.
        let mut color = ColorSignal::unspecified();
        parse_vui(&mut BitReader::new(&bits("0 0 0 0 0 0 0 0 0")), &mut color);
        assert_eq!(color, ColorSignal::unspecified());
    }

    #[test]
    fn rasl_pictures_are_skipped_only_where_decoding_starts() {
        let sps = HevcSps {
            id: 0,
            chroma_format_idc: 1,
            bit_depth: 8,
            separate_colour_plane: false,
            log2_max_pic_order_cnt_lsb: 8,
            max_num_reorder_pics: 2,
        };
        let pic = |nal_unit_type, pic_order_cnt_lsb| HevcPictureInfo {
            nal_unit_type,
            temporal_id: 0,
            pic_order_cnt_lsb,
            sps_id: 0,
        };
        let mut st = HevcPocState::new();
        st.next(&sps, &pic(21, 8)); // CRA at the head of the stream
        st.next(&sps, &pic(9, 6));
        assert!(st.skip_rasl);
        st.next(&sps, &pic(1, 12));
        st.next(&sps, &pic(21, 20)); // CRA in the middle of play
        assert!(!st.skip_rasl);
        st.sequence_start_pending = true; // end of sequence
        st.next(&sps, &pic(21, 8));
        assert!(st.skip_rasl);
    }

    /// Out-of-range elements end the parse instead of overflowing.
    #[test]
    fn corrupt_parameter_sets_are_refused() {
        // Profile 100, level 10, id 0, 4:2:0, then the element under test.
        let head = "01100100 00000000 00001010 1 010";
        let huge = &ue(u32::MAX - 1);
        for tail in [
            huge.clone(),                                                    // bit depth
            format!("1 1 0 1 1 {}", "0".repeat(31) + "1" + &"1".repeat(31)), // delta_scale
            format!("1 1 0 0 {huge}"),                                       // frame_num
            format!("1 1 0 0 1 1 {huge}"),                                   // order count
            format!("1 1 0 0 1 1 1 1 0 {huge}"),                             // width
            format!("1 1 0 0 1 1 1 1 0 1 {huge}"),                           // height
        ] {
            let mut nal = vec![0x67];
            nal.extend(bits(&format!("{head}{tail}{}", "0".repeat(64))));
            assert_eq!(H264Sps::parse(&nal), None, "{tail}");
        }
    }

    #[test]
    fn level_fallback_depth_and_poc_type_2() {
        let mut sps = H264Sps::parse(X264_SPS).unwrap();
        sps.max_num_reorder_frames = None;
        // Level 1.0: 396 MBs / 28 MBs per frame = 14.
        assert_eq!(sps.reorder_depth(), 14);
        sps.level_idc = 51;
        assert_eq!(sps.reorder_depth(), 16);
        sps.pic_order_cnt_type = 2;
        assert_eq!(sps.reorder_depth(), 0);
    }

    fn sps_map(sps: H264Sps) -> HashMap<u32, H264Sps> {
        HashMap::from([(sps.id, sps)])
    }

    #[test]
    fn h264_poc_type_0_orders_a_b_pyramid() {
        let sps = H264Sps::parse(X264_SPS).unwrap();
        let pps = H264Pps::parse(X264_PPS).unwrap();
        let (sm, pm) = (sps_map(sps.clone()), HashMap::from([(0, pps)]));
        // Slice header prefix: first_mb ue(0), slice_type ue, pps_id ue(0),
        // frame_num u(log2_max_frame_num), [idr_pic_id], poc_lsb.
        let slice = |nal_type: u8, ref_idc: u8, slice_type: u32, frame_num: u32, lsb: u32| {
            let mut s = format!("{}{}{}", ue(0), ue(slice_type), ue(0));
            s += &format!("{:0w$b}", frame_num, w = sps.log2_max_frame_num as usize);
            if nal_type == 5 {
                s += &ue(0);
            }
            s += &format!("{:0w$b}", lsb, w = sps.log2_max_pic_order_cnt_lsb as usize);
            let mut nal = vec![(ref_idc << 5) | nal_type];
            nal.extend(bits(&s));
            nal
        };
        let mut st = H264PocState::default();
        // Decode order I0 P4 B2 b1 b3 with lsb = 2 × display index.
        let seq = [
            (5u8, 3u8, 7u32, 0u32, 0u32),
            (1, 2, 5, 1, 8),
            (1, 2, 6, 2, 4),
            (1, 0, 6, 3, 2),
            (1, 0, 6, 3, 6),
        ];
        let pocs: Vec<i64> = seq
            .iter()
            .map(|&(t, r, s, f, l)| {
                let info = h264_slice_info(&slice(t, r, s, f, l), &sm, &pm).expect("slice");
                st.next(&sps, &info)
            })
            .collect();
        assert_eq!(pocs, vec![0, 8, 4, 2, 6]);
        // §8.2.1.1 wrap-around (MaxPicOrderCntLsb = 64 here). References
        // at lsb 20 / 40 / 60 stay within half the range of each other;
        // lsb 4 after 60 is a forward wrap (MSB + 64 → 68); lsb 62 after 4
        // is a jump of more than half the range, read as a step back
        // (MSB − 64 → 62).
        let max = 1u32 << sps.log2_max_pic_order_cnt_lsb;
        assert_eq!(max, 64);
        for (frame_num, lsb, want) in [
            (4, 20, 20),
            (5, 40, 40),
            (6, 60, 60),
            (7, 4, 68),
            (8, 62, 62),
        ] {
            let info = h264_slice_info(&slice(1, 2, 5, frame_num, lsb), &sm, &pm).unwrap();
            assert_eq!(st.next(&sps, &info), want, "lsb {lsb}");
        }
        // A new IDR resets the history.
        let info = h264_slice_info(&slice(5, 3, 7, 0, 0), &sm, &pm).unwrap();
        assert!(info.idr);
        assert_eq!(st.next(&sps, &info), 0);
    }

    /// MMCO 5 is found behind the list and weight syntax, and what
    /// follows counts from the picture that carries it.
    #[test]
    fn mmco5_restarts_the_order_count() {
        let sps = H264Sps::parse(X264_SPS).unwrap();
        let pps = H264Pps::parse(X264_PPS).unwrap();
        let (sm, pm) = (sps_map(sps.clone()), HashMap::from([(0, pps)]));
        let mut headers = H264Parser::new();
        headers.process_nal(X264_SPS).unwrap();
        headers.process_nal(X264_PPS).unwrap();
        let default_refs = headers.pps(0).unwrap().num_ref_idx_l0_default_active_minus1 + 1;
        // A P slice up to its deblocking syntax; `marking` is what
        // dec_ref_pic_marking( ) holds.
        let slice = |frame_num: u32, lsb: u32, marking: &str| {
            let mut s = format!("{}{}{}", ue(0), ue(5), ue(0));
            s += &format!("{:0w$b}", frame_num, w = sps.log2_max_frame_num as usize);
            s += &format!("{:0w$b}", lsb, w = sps.log2_max_pic_order_cnt_lsb as usize);
            s += "00"; // no list size override, no list modification
            s += &(ue(0) + &ue(0) + &"00".repeat(default_refs.into())); // no weights
            s += marking;
            s += &(ue(0) + &ue(0) + &ue(1)); // cabac_init, qp_delta, no deblocking
            let mut nal = vec![0x41];
            nal.extend(bits(&(s + "1")));
            nal
        };
        let mut st = H264PocState::default();
        let mut run = |nal: &[u8]| {
            let mut info = h264_slice_info(nal, &sm, &pm).expect("slice");
            info.mmco5 = has_mmco5(&mut headers, nal);
            (st.next(&sps, &info), info.mmco5)
        };
        let sliding = "0";
        // Mark picture 1 unused, then restart.
        let restart = "1".to_owned() + &ue(1) + &ue(0) + &ue(5) + &ue(0);
        assert_eq!(run(&slice(1, 20, sliding)), (20, false));
        assert_eq!(run(&slice(2, 40, &restart)), (0, true));
        // Without the restart this would be 64 + 4.
        assert_eq!(run(&slice(1, 4, sliding)), (4, false));
        // Types 1 and 2 count from a frame_num of 0.
        let mut sps = sps.clone();
        sps.pic_order_cnt_type = 2;
        let mut st = H264PocState::default();
        let mut info = h264_slice_info(&slice(9, 0, sliding), &sm, &pm).unwrap();
        assert_eq!(st.next(&sps, &info), 18);
        info.mmco5 = true;
        assert_eq!(st.next(&sps, &info), 0);
        (info.mmco5, info.frame_num) = (false, 1);
        assert_eq!(st.next(&sps, &info), 2);
    }

    #[test]
    fn h264_poc_type_2_is_decode_order() {
        let mut sps = H264Sps::parse(X264_SPS).unwrap();
        sps.pic_order_cnt_type = 2;
        let mut st = H264PocState::default();
        let pic = |idr: bool, reference: bool, frame_num: u32| H264PictureInfo {
            idr,
            reference,
            frame_num,
            field_pic: false,
            bottom_field: false,
            pic_order_cnt_lsb: 0,
            delta_pic_order_cnt_bottom: 0,
            delta_pic_order_cnt: [0, 0],
            sps_id: 0,
            mmco5: false,
        };
        assert_eq!(st.next(&sps, &pic(true, true, 0)), 0);
        assert_eq!(st.next(&sps, &pic(false, true, 1)), 2);
        assert_eq!(st.next(&sps, &pic(false, false, 2)), 3);
        assert_eq!(st.next(&sps, &pic(false, true, 2)), 4);
        // frame_num wrap adds MaxFrameNum to the offset.
        let max = 1u32 << sps.log2_max_frame_num;
        assert_eq!(
            st.next(&sps, &pic(false, true, max - 1)),
            2 * (max as i64 - 1)
        );
        assert_eq!(st.next(&sps, &pic(false, true, 0)), 2 * max as i64);
    }

    #[test]
    fn h264_poc_type_1_cycle() {
        let mut sps = H264Sps::parse(X264_SPS).unwrap();
        sps.pic_order_cnt_type = 1;
        sps.offset_for_ref_frame = vec![2];
        sps.offset_for_non_ref_pic = -1;
        let mut st = H264PocState::default();
        let pic = |idr: bool, reference: bool, frame_num: u32| H264PictureInfo {
            idr,
            reference,
            frame_num,
            field_pic: false,
            bottom_field: false,
            pic_order_cnt_lsb: 0,
            delta_pic_order_cnt_bottom: 0,
            delta_pic_order_cnt: [0, 0],
            sps_id: 0,
            mmco5: false,
        };
        assert_eq!(st.next(&sps, &pic(true, true, 0)), 0);
        assert_eq!(st.next(&sps, &pic(false, true, 1)), 2);
        assert_eq!(st.next(&sps, &pic(false, true, 2)), 4);
        // Non-reference picture between frames 2 and 3 (same frame_num 3): 6 - 1.
        assert_eq!(st.next(&sps, &pic(false, false, 3)), 3);
    }

    #[test]
    fn vvc_picture_header_and_order_count() {
        let sps = VvcSps {
            id: 3,
            chroma_format_idc: 1,
            bit_depth: 10,
            log2_max_pic_order_cnt_lsb: 4,
            poc_msb_cycle_len: Some(2),
            num_extra_ph_bits: 1,
            max_num_reorder_pics: Some(2),
            size: (64, 48),
            color: ColorSignal::unspecified(),
        };
        let sm = HashMap::from([(3, sps.clone())]);
        // PPS 5 refers to SPS 3.
        let mut pps = vec![0, 16 << 3 | 1];
        pps.extend(bits("000101 0011 0"));
        assert_eq!(vvc_pps_ids(&pps), Some((5, 3)));
        let pm = HashMap::from([(5, 3)]);
        // `structure` is picture_header_structure( ) up to the count, in
        // a PH unit or behind the flag of a slice header.
        let picture = |t: u8, tid: u8, structure: &str, in_slice: bool| {
            let mut slice = vec![0, t << 3 | (tid + 1)];
            let mut ph = vec![0, 19 << 3 | (tid + 1)];
            ph.extend(bits(structure));
            slice.extend(bits(&if in_slice {
                "1".to_owned() + structure
            } else {
                "0".to_owned()
            }));
            let header = if in_slice { &slice } else { &ph };
            vvc_picture_info(&slice, header, &sm, &pm)
        };
        let idr = "1 0 0 0".to_owned() + &ue(5) + "0000" + "0" + "0";
        let inter = |non_ref: u8, lsb: u32, cycle: &str| {
            format!("0 {non_ref} 1 1 {}{lsb:04b}0{cycle}", ue(5))
        };
        let mut st = VvcPocState::new();
        for in_slice in [false, true] {
            let mut run = |t, tid, structure: &str| {
                let info = picture(t, tid, structure, in_slice).expect("header");
                assert_eq!(info.sps_id, 3);
                st.next(&sps, &info)
            };
            assert_eq!(run(8, 0, &idr), (0, true));
            assert_eq!(run(0, 0, &inter(0, 7, "0")), (7, false));
            // No anchor for later counts: non-reference, or a higher sublayer.
            assert_eq!(run(0, 0, &inter(1, 15, "0")), (15, false));
            assert_eq!(run(0, 1, &inter(0, 15, "0")), (15, false));
            assert_eq!(run(0, 0, &inter(0, 14, "0")), (14, false));
            assert_eq!(run(0, 0, &inter(0, 2, "0")), (18, false)); // wrap
            assert_eq!(run(0, 0, &inter(0, 2, "1 11")), (50, false)); // stated
        }
        // A CRA in the middle of play keeps the count and its RASL
        // pictures; after an end of sequence it does neither.
        let cra = picture(9, 0, &idr, false).unwrap();
        assert_eq!(st.next(&sps, &cra), (48, false));
        assert!(!st.skip_rasl);
        st.sequence_start_pending = true;
        assert_eq!(st.next(&sps, &cra), (0, true));
        assert!(st.skip_rasl);
        // A slice that is not the start of its picture has no header.
        assert!(picture(0, 0, "", true).is_none());
    }

    #[test]
    fn vvc_colour_description() {
        // No aspect ratio, overscan info, BT.2020 PQ, full range.
        let payload = bits("1 0 0 0 0 1 1 1 00001001 00010000 00001001 1 0");
        assert_eq!(
            parse_vvc_vui(&payload),
            Some(ColorSignal::from_code_points(9, 16, 9, true))
        );
        assert_eq!(parse_vvc_vui(&bits("1 0 0 0 0 0 0 0")), None);
    }

    #[test]
    fn hevc_sps_pps_slice_and_poc() {
        // Synthetic Main-profile SPS (see the syntax walk in `HevcSps::parse`).
        let mut s = String::new();
        s += "0000"; // vps id
        s += "000"; // max_sub_layers_minus1
        s += "1"; // temporal id nesting
        s += &"0".repeat(96); // profile_tier_level(1, 0)
        s += &ue(0); // sps_id
        s += &ue(1); // chroma_format_idc
        s += &ue(64); // width
        s += &ue(64); // height
        s += "0"; // conformance_window_flag
        s += &ue(2); // bit_depth_luma_minus8
        s += &ue(2); // bit_depth_chroma_minus8
        s += &ue(4); // log2_max_pic_order_cnt_lsb_minus4 → 8 bits
        s += "1"; // sps_sub_layer_ordering_info_present_flag
        s += &ue(4); // max_dec_pic_buffering_minus1
        s += &ue(3); // max_num_reorder_pics
        s += &ue(0); // max_latency_increase_plus1
        let mut nal = vec![0x42, 0x01];
        nal.extend(bits(&s));
        let sps = HevcSps::parse(&nal).expect("sps");
        assert_eq!(sps.pixel_format(), Some(PixelFormat::Yuv420P10Le));
        assert_eq!(sps.log2_max_pic_order_cnt_lsb, 8);
        assert_eq!(sps.reorder_depth(), 3);

        let mut pps = vec![0x44, 0x01];
        pps.extend(bits(&format!("{}{}0 0 000", ue(0), ue(0))));
        let pps = HevcPps::parse(&pps).expect("pps");
        assert_eq!(pps.num_extra_slice_header_bits, 0);
        let (sm, pm) = (HashMap::from([(0, sps.clone())]), HashMap::from([(0, pps)]));

        let slice = |nal_type: u8, lsb: u32| {
            let mut s = String::from("1"); // first_slice_segment_in_pic_flag
            if (16..=23).contains(&nal_type) {
                s += "0"; // no_output_of_prior_pics_flag
            }
            s += &ue(0); // pps id
            s += &ue(1); // slice_type
            if !matches!(nal_type, 19 | 20) {
                s += &format!("{lsb:08b}");
            }
            let mut nal = vec![nal_type << 1, 1]; // layer 0, temporal id 0
            nal.extend(bits(&s));
            nal
        };
        let mut st = HevcPocState::new();
        let idr = hevc_slice_info(&slice(19, 0), &sm, &pm).unwrap();
        assert_eq!(st.next(&sps, &idr), (0, true));
        let trail = hevc_slice_info(&slice(1, 4), &sm, &pm).unwrap();
        assert_eq!(st.next(&sps, &trail), (4, false));
        let b = hevc_slice_info(&slice(0, 2), &sm, &pm).unwrap(); // TRAIL_N
        assert_eq!(st.next(&sps, &b), (2, false));
        // Wrap: lsb 250 after prev 4 → MSB − 256.
        let early = hevc_slice_info(&slice(1, 250), &sm, &pm).unwrap();
        assert_eq!(st.next(&sps, &early), (-6, false));
        // A CRA mid-stream keeps the history; one after a sequence start resets.
        let cra = hevc_slice_info(&slice(21, 8), &sm, &pm).unwrap();
        assert_eq!(st.next(&sps, &cra), (8, false));
        st.sequence_start_pending = true;
        assert_eq!(st.next(&sps, &cra), (8, true));
        // A non-first slice segment is skipped.
        let mut second = slice(1, 4);
        second[2] &= 0x7F;
        assert!(hevc_slice_info(&second, &sm, &pm).is_none());
    }
}

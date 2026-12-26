//! HEVC streams whose sequence parameter set announces a multilayer, 3D
//! or screen content coding extension (H.265 §7.3.2.2.1), made from a
//! plain stream: the extension flags and a payload with every tool off
//! are appended to the SPS, so the pictures are coded exactly as before
//! and only the parameter set differs.
//!
//! Shared by the integration tests and the unit tests of the stream
//! front end (`#[path]`), which is why it stands alone.

#![allow(dead_code)]

use oxideav_bitstream::hevc::stream::nal_units;
use oxideav_bitstream::nal::{ebsp_to_rbsp, rbsp_to_ebsp};

/// One of the SPS extensions the general syntax ends with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpsExtension {
    /// `sps_multilayer_extension()` (§F.7.3.2.2.4).
    Multilayer,
    /// `sps_3d_extension()` (§I.7.3.2.2.5).
    ThreeD,
    /// `sps_scc_extension()` (§7.3.2.2.3).
    Scc,
}

impl SpsExtension {
    pub const ALL: [SpsExtension; 3] = [
        SpsExtension::Multilayer,
        SpsExtension::ThreeD,
        SpsExtension::Scc,
    ];

    /// `sps_range_extension_flag`, `sps_multilayer_extension_flag`,
    /// `sps_3d_extension_flag`, `sps_scc_extension_flag`.
    fn flags(self) -> [u8; 4] {
        match self {
            SpsExtension::Multilayer => [0, 1, 0, 0],
            SpsExtension::ThreeD => [0, 0, 1, 0],
            SpsExtension::Scc => [0, 0, 0, 1],
        }
    }

    /// The extension's syntax structure with every tool off.
    fn payload(self) -> &'static [u8] {
        match self {
            // inter_view_mv_vert_constraint_flag
            SpsExtension::Multilayer => &[0],
            // d = 0: two flags, log2_ivmc_sub_pb_size_minus3 = ue(0),
            // four flags; d = 1: three flags,
            // log2_texmc_sub_pb_size_minus3 = ue(0), five flags.
            SpsExtension::ThreeD => &[0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0],
            // sps_curr_pic_ref_enabled_flag, palette_mode_enabled_flag,
            // motion_vector_resolution_control_idc u(2),
            // intra_boundary_filtering_disabled_flag
            SpsExtension::Scc => &[0, 0, 0, 0, 0],
        }
    }
}

/// `sps` (an SPS NAL unit without extensions, two-byte header first)
/// with `extension` announced and present.
pub fn sps_with_extension(sps: &[u8], extension: SpsExtension) -> Vec<u8> {
    let rbsp = ebsp_to_rbsp(&sps[2..]);
    let mut bits: Vec<u8> = rbsp
        .iter()
        .flat_map(|byte| (0..8).rev().map(move |i| (byte >> i) & 1))
        .collect();
    // rbsp_trailing_bits(): the last set bit and the zeros after it.
    let stop = bits.iter().rposition(|&b| b == 1).expect("stop bit");
    bits.truncate(stop);
    // What precedes it is sps_extension_present_flag.
    assert_eq!(bits.pop(), Some(0), "the SPS has no extension yet");
    bits.push(1);
    bits.extend(extension.flags());
    bits.extend([0; 4]); // sps_extension_4bits
    bits.extend(extension.payload());
    bits.push(1);
    bits.resize(bits.len().div_ceil(8) * 8, 0);
    let rbsp: Vec<u8> = bits
        .chunks(8)
        .map(|byte| byte.iter().fold(0, |acc, bit| acc << 1 | bit))
        .collect();
    let mut nal = sps[..2].to_vec();
    nal.extend(rbsp_to_ebsp(&rbsp));
    nal
}

/// The Annex B stream `annex_b` with `extension` in every SPS.
pub fn stream_with_sps_extension(annex_b: &[u8], extension: SpsExtension) -> Vec<u8> {
    let mut out = Vec::with_capacity(annex_b.len() + 16);
    for nal in nal_units(annex_b) {
        out.extend_from_slice(&[0, 0, 0, 1]);
        // SPS_NUT is 33 (Table 7-1).
        if (nal[0] >> 1) & 0x3F == 33 {
            out.extend(sps_with_extension(nal, extension));
        } else {
            out.extend_from_slice(nal);
        }
    }
    out
}

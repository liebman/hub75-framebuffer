//! Bitplane framebuffers for an 8-bit latched HUB75 interface.
//!
//! These framebuffers store colour data as separate bit-planes rather than
//! the threshold-based frames used by [`crate::latched::DmaFrameBuffer`].
//! Each plane holds one bit of every colour channel, giving `PLANES` planes
//! total (typically 8 for full 8-bit colour). Row addressing is carried by
//! four trailing `Address` bytes per row, identical to the non-bitplane
//! latched layout.
//!
//! Two layout variants are provided:
//!
//! - [`frame`] -- Plane-major: all rows for one bit-plane stored contiguously.
//!   The DMA chain sends each plane's data separately.
//! - [`row`] -- Row-major: all bit-planes for a single row stored contiguously.
//!   Optimized for row-by-row BCM where the inter-row gap appears only once
//!   per scan row instead of once per plane.
//!
//! Both variants share the same 8-bit `Entry`/`Address` formats and pin
//! mapping.
//!
//! # Hardware Requirements
//! Requires a parallel output peripheral capable of clocking 8 bits at a time,
//! plus an external latch circuit to hold the row address and gate the pixel
//! clock (same circuit as the non-bitplane latched variant).
//!
//! # HUB75 Signal Bit Mapping (8-bit words)
//! Two distinct 8-bit words are streamed to the panel:
//!
//! 1. **Address / Timing (`Address`)** -- row-select and latch control.
//! 2. **Pixel Data (`Entry`)** -- RGB bits for two sub-pixels plus OE/LAT
//!    shadow bits.
//!
//! ```text
//! Address word (row select & timing)
//! ┌──7─┬──6──┬─5─-┬─4─-┬─3-─┬─2-─┬─1-─┬─0-─┐
//! │ OE │ LAT │    │ E  │ D  │ C  │ B  │ A  │
//! └────┴─────┴───-┴───-┴───-┴───-┴───-┴───-┘
//! ```
//! ```text
//! Entry word (pixel data)
//! ┌──7─┬──6──┬─5──┬─4──┬─3──┬─2──┬─1──┬─0──┐
//! │ OE │ LAT │ B2 │ G2 │ R2 │ B1 │ G1 │ R1 │
//! └────┴─────┴────┴────┴────┴────┴────┴────┘
//! ```
//!
//! Bits 7-6 (OE/LAT) occupy the same positions in both words so the control
//! lines stay valid throughout the DMA stream.
//!
//! # Bitplane BCM Rendering
//! Each framebuffer is organised into `PLANES` bit-planes, one per colour
//! bit. To produce correct brightness via Binary Code Modulation, output each
//! plane's data (scan it) a number of times equal to its bit-weight (2^7 for
//! the MSB plane down to 2^0 for the LSB plane) — either with a DMA
//! descriptor chain or by reprogramming the DMA registers per segment from a
//! transfer-complete interrupt.
//!
//! Both layout variants store planes **LSB-first**: plane 0 carries bit 0
//! and is displayed once per scan, plane 7 carries bit 7 and is displayed
//! 128 times. Each BCM segment streams a contiguous *suffix* of planes,
//! repeated just enough times to bring each plane's total coverage to its
//! bit-weight — halving the number of DMA transfers per scan with identical
//! brightness. LSB-first ordering also means the first plane after an
//! address change displays stale data with minimal visual weight, avoiding
//! a separate primer segment. See the [`frame`] and [`row`] module
//! documentation for the exact scan order.
//!
//! See <https://www.batsocks.co.uk/readme/art_bcm_1.htm> for background on
//! BCM.
//!
//! # Memory Usage
//! Memory scales linearly with `PLANES`: unlike the threshold-based
//! [`crate::latched::DmaFrameBuffer`] whose frame count grows as
//! `2^BITS - 1`, these layouts use exactly `PLANES` planes regardless of
//! colour depth.
//!
//! - [`frame`]: `PLANES × NROWS × (COLS + 4 + INTER_ROW_BLANK)` bytes.
//! - [`row`]: `NROWS × (PLANES × (COLS + 4) + INTER_ROW_BLANK)` bytes.

use bitfield::bitfield;

pub mod frame;
pub mod row;

pub use frame::DmaFrameBuffer;

pub(crate) use crate::pinmap::{
    LATCHED_COLOR0_MASK, LATCHED_COLOR1_MASK, LATCHED_LATCH_BIT, LATCHED_OE_BIT, LATCHED_PINMAP,
};
pub(crate) use crate::{oe_span, oe_window_range, oe_window_width, OeWindow, INTER_ROW_BLANK};

#[cfg(not(feature = "invert-oe"))]
pub(crate) const OE_ACTIVE: u8 = LATCHED_OE_BIT;
#[cfg(not(feature = "invert-oe"))]
pub(crate) const OE_BLANK: u8 = 0;

#[cfg(feature = "invert-oe")]
pub(crate) const OE_ACTIVE: u8 = 0;
#[cfg(feature = "invert-oe")]
pub(crate) const OE_BLANK: u8 = LATCHED_OE_BIT;

// ---------------------------------------------------------------------------
// Address / Entry — the 8-bit words that ride on the HUB75 bus
// ---------------------------------------------------------------------------

bitfield! {
    #[derive(Clone, Copy, Default, PartialEq, Eq)]
    #[repr(transparent)]
    pub(crate) struct Address(u8);
    impl Debug;
    pub(crate) output_enable, set_output_enable: LATCHED_PINMAP.oe;
    pub(crate) latch, set_latch: LATCHED_PINMAP.latch;
    pub(crate) addr, set_addr: LATCHED_PINMAP.addr_msb(), LATCHED_PINMAP.addr_lsb;
}

impl Address {
    pub const fn new() -> Self {
        Self(0)
    }
}

bitfield! {
    #[derive(Clone, Copy, Default, PartialEq)]
    #[repr(transparent)]
    pub(crate) struct Entry(u8);
    impl Debug;
    pub(crate) output_enable, set_output_enable: LATCHED_PINMAP.oe;
    pub(crate) latch, set_latch: LATCHED_PINMAP.latch;
    pub(crate) blu2, set_blu2: LATCHED_PINMAP.blu1;
    pub(crate) grn2, set_grn2: LATCHED_PINMAP.grn1;
    pub(crate) red2, set_red2: LATCHED_PINMAP.red1;
    pub(crate) blu1, set_blu1: LATCHED_PINMAP.blu0;
    pub(crate) grn1, set_grn1: LATCHED_PINMAP.grn0;
    pub(crate) red1, set_red1: LATCHED_PINMAP.red0;
}

impl Entry {
    pub const fn new() -> Self {
        Self(0)
    }

    /// Drives the `OE` bit to the active/blank level, leaving the colour and
    /// latch bits untouched.
    ///
    /// This is the only place the runtime window touches a word, so the
    /// `invert-oe` polarity lives in exactly one expression.
    #[inline]
    pub(crate) const fn set_oe_active(&mut self, active: bool) {
        self.0 = (self.0 & !LATCHED_OE_BIT) | if active { OE_ACTIVE } else { OE_BLANK };
    }

    // The masks come from `crate::pinmap::LATCHED_PINMAP`.
    #[inline]
    fn set_color0_bits(&mut self, bits: u8) {
        self.0 = (self.0 & !LATCHED_COLOR0_MASK) | (bits & LATCHED_COLOR0_MASK);
    }

    #[inline]
    fn set_color1_bits(&mut self, bits: u8) {
        self.0 = (self.0 & !LATCHED_COLOR1_MASK) | ((bits << 3) & LATCHED_COLOR1_MASK);
    }
}

// ---------------------------------------------------------------------------
// Shared helper functions
// ---------------------------------------------------------------------------

#[inline]
pub(crate) const fn map_index(index: usize) -> usize {
    #[cfg(feature = "esp32-ordering")]
    {
        index ^ 2
    }
    #[cfg(not(feature = "esp32-ordering"))]
    {
        index
    }
}

pub(crate) const fn make_addr_table() -> [[Address; 4]; 32] {
    let mut tbl = [[Address::new(); 4]; 32];
    let mut addr = 0;
    while addr < 32 {
        tbl[addr][map_index(0)].0 = OE_BLANK | LATCHED_LATCH_BIT | addr as u8;
        tbl[addr][map_index(1)].0 = OE_BLANK | LATCHED_LATCH_BIT | addr as u8;
        tbl[addr][map_index(2)].0 = OE_BLANK | addr as u8;
        tbl[addr][map_index(3)].0 = OE_BLANK;
        addr += 1;
    }
    tbl
}

pub(crate) const ADDR_TABLE: [[Address; 4]; 32] = make_addr_table();

/// The `[start, end)` window lit for a latched **row-major** plane row.
///
/// The row-major layout keeps its latch in the four trailing address bytes, so
/// no column is reserved for it; only the blanking delays shrink the span.
/// [`OeWindow::Level`] is scaled against this plane's own span.
#[inline]
pub(crate) const fn oe_window_8_row<const COLS: usize>(
    setting: OeWindow,
    trail_blank: bool,
    lead_blank: bool,
    full: usize,
) -> (usize, usize) {
    let (lo, hi) = oe_span(COLS, trail_blank, lead_blank, false);
    oe_window_range(lo, hi, oe_window_width(setting, hi - lo, full))
}

/// The `[start, end)` window lit for a latched **plane-major** plane row.
///
/// Mirrors [`make_data_template`], which reserves the final column for the
/// latch entry even though the latch itself is clocked in by the address bytes.
#[inline]
pub(crate) const fn oe_window_8_frame<const COLS: usize>(setting: OeWindow) -> (usize, usize) {
    let (lo, hi) = oe_span(COLS, true, true, true);
    // Every plane shares this span, so it is also `OE_WINDOW_FULL`.
    oe_window_range(lo, hi, oe_window_width(setting, hi - lo, hi - lo))
}

/// Usable on-time of a latched plane-major pixel row, in pixel clocks.
#[inline]
pub(crate) const fn span_8_frame<const COLS: usize>() -> usize {
    let (lo, hi) = oe_span(COLS, true, true, true);
    hi - lo
}

/// Builds the plane-major pixel template with the runtime `OE` window folded in.
///
/// [`OeWindow::Level(255)`] builds the full-brightness template.
#[allow(clippy::absurd_extreme_comparisons)]
pub(crate) const fn make_data_template<const COLS: usize>(setting: OeWindow) -> [Entry; COLS] {
    let mut data = [Entry::new(); COLS];
    // Hoisted out of the loop: the window is constant for the whole row.
    let (start, end) = oe_window_8_frame::<COLS>(setting);
    let mut i = 0;
    while i < COLS {
        let mapped_i = map_index(i);
        data[mapped_i].0 = if i >= start && i < end {
            OE_ACTIVE
        } else {
            OE_BLANK
        };
        i += 1;
    }
    data
}

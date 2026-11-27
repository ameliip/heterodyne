//! Base types shared by every Heterodyne crate.

pub mod sigmf;
pub mod units;
pub mod wav;

/// Complex floating-point IQ sample. Convention: amplitude 1.0 = 0 dBFS.
pub type Cf32 = num_complex::Complex<f32>;

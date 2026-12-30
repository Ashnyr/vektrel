//! Firmware-specific errors.
//!
//! It looks like there are currently no domain-specific errors here...
//! Errors related to motion planning and validation are handled by the
//! corresponding library, while communication state and runtime conditions
//! are handled directly by the firmware components that own them.
use thiserror::Error;

#[derive(Error, Debug)]
pub enum Error {}

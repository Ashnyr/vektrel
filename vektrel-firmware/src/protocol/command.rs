//! Commands received from the host.
//!
//! This module defines the command types used by the firmware-side protocol.
//! The host serializes these commands and the firmware deserializes them before
//! dispatching them to the appropriate task.

use serde::Deserialize;

#[derive(Deserialize)]
pub struct Command {
    // The ID is echoed in the acknowledgement sent when the command is
    // processed, allowing the receiver to correlate the response with
    // the original command.
    pub id: u16,
    pub kind: CommandKind,
}

// IMPORTANT: The order of these variants is part of the protocol contract.
// Emblize encodes enum variants using their numeric index, so reordering or
// inserting variants changes the wire representation and breaks compatibility.
// Keep the order stable unless the protocol itself is intentionally changed.

// General set of commands accepted by the firmware.
#[derive(Deserialize)]
pub enum CommandKind {
    Handshake,
    HandshakeAcknowledgment,
    Stop,
    ReleaseStop,
    Start,
    EnablePositionReports,
    DisablePositionReports,

    Motion(MotionCommand),

    Diag(DiagKind),
    DiagReset(DiagKind),
}

// Commands specific to the motion system. These are processed by cnc.rs.
#[derive(Deserialize)]
pub enum MotionCommand {
    Segment { x: Option<f32>, y: Option<f32> },
    AbsoluteProgramming,
    IncrementalProgramming,
    Feedrate(u32),
    Home,
    ToolUp,
    ToolDown,
    DwellMillis(u32),

    // Flushes pending segments when no barrier follows; otherwise redundant.
    EndPath, 
}

// Requests for diagnostic data or diagnostic statistics.
#[derive(Deserialize)]
pub enum DiagKind {
    DecodedCommands,
    DroppedMessages,
    UnderrunCount,

    PlanTarget,

    // TODO: Consider replacing this with a general information/status request
    //   mechanism for querying firmware state and configuration.
    BlockBufferLen,
}

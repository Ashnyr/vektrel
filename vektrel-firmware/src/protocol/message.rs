//! Messages sent from the firmware through the protocol.
//!
//! Messages are grouped by their purpose: responses correspond to requests,
//! events report asynchronous state changes, acknowledgements complete
//! commands, logs carry diagnostic output, and diagnostic messages provide
//! requested runtime information.

use emblize::types::{Vec2, Vec4};
use heapless::String;
use serde::Serialize;

#[derive(Serialize)]
pub enum Message {
    Response(Response),
    Event(Event),
    Ack(u16),
    Log(Log),
    Diag(Diag),
}

// Responses to requests that expect an immediate result.
#[derive(Serialize)]
pub enum Response {
    SyncData(SyncData),
}

#[derive(Serialize)]
pub struct SyncData {
    // Field names are intentionally short because Emblize serializes them
    // directly as strings rather than numeric field identifiers (this may change).

    // Buffer slots
    pub bs: u16,

    // Feedrate
    pub fr: f32,

    // Acceleration
    pub ac: f32,

    // Boundary
    pub bo: Vec4<f32>,
}

// Asynchronous messages that may be emitted independently of a request.
#[derive(Serialize)]
pub enum Event {
    PositionReport(Vec2<f32>),
    HomeFinished,
    XLimitReached,
    YLimitReached,
    SegmentCompleted,
    PlannerEmpty,
}

// Acknowledgement for a previously received command.
#[derive(Serialize)]
pub struct Ack(pub u16);

// Human-readable log output.
#[derive(Serialize)]
pub enum Log {
    Info(String<64>),
    Warn(String<64>),
    Error(String<64>),
}

// Diagnostic data requested by the host.
#[derive(Serialize)]
pub enum Diag {
    DecodedCommands(u32),
    DroppedMessages(u32),
    MissedPrepCount(u32),

    PlanTarget { min: u32, max: u32, avg: f32 },

    BlockBufferLen(u16),
}

// Message variants stored in PROTOCOL_CH.
//
// Log messages are intentionally excluded because their string payloads require
// significantly more channel storage, while logs are not considered
// protocol-critical messages.
pub enum ProtocolMessage {
    Response(Response),
    Event(Event),
    Ack(Ack),
    Diag(Diag),
}

impl From<Response> for ProtocolMessage {
    fn from(value: Response) -> Self {
        ProtocolMessage::Response(value)
    }
}

impl From<Event> for ProtocolMessage {
    fn from(value: Event) -> Self {
        ProtocolMessage::Event(value)
    }
}

impl From<Ack> for ProtocolMessage {
    fn from(value: Ack) -> Self {
        ProtocolMessage::Ack(value)
    }
}

impl From<Diag> for ProtocolMessage {
    fn from(value: Diag) -> Self {
        ProtocolMessage::Diag(value)
    }
}

impl From<ProtocolMessage> for Message {
    fn from(value: ProtocolMessage) -> Self {
        match value {
            ProtocolMessage::Ack(a) => Message::Ack(a.0),
            ProtocolMessage::Event(e) => Message::Event(e),
            ProtocolMessage::Response(r) => Message::Response(r),
            ProtocolMessage::Diag(d) => Message::Diag(d),
        }
    }
}

impl From<Log> for Message {
    fn from(value: Log) -> Self {
        Message::Log(value)
    }
}

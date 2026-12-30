//! Communication link facade for the firmware protocol.
//!
//! Provides the public API for sending protocol messages, managing the link
//! state, and checking connection status. The link must be established through
//! a handshake before normal protocol traffic is considered valid.
//!
//! Link state and synchronization details are kept private. If communication
//! becomes desynchronized and can no longer be trusted, the link is marked
//! [`LinkState::Desynchronized`] via [`invalidate`], callers on the host
//! side are expected to notice traffic has stopped making sense and restart
//! the handshake rather than this module attempting to recover on its own.

use core::cell::RefCell;
use critical_section::Mutex;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};

use crate::{
    diagnostics::DROPPED_MESSAGES,
    protocol::{Log, ProtocolMessage},
};

static LINK: Mutex<RefCell<Link>> = Mutex::new(RefCell::new(Link::new()));

// Protocol traffic and log messages use separate channels.
//
// Logs have lower priority and carry larger payloads. Keeping them separate
// prevents the protocol channel from paying the storage cost of the log
// variant and allows protocol messages to be prioritized independently.
pub static PROTOCOL_CH: Channel<CriticalSectionRawMutex, ProtocolMessage, 16> = Channel::new();
pub static LOG_CH: Channel<CriticalSectionRawMutex, Log, 6> = Channel::new();

struct Link {
    state: LinkState,
}

impl Link {
    const fn new() -> Self {
        Self {
            state: LinkState::Disconnected,
        }
    }

    fn begin_handshake(&mut self) {
        self.state = LinkState::Handshaking;
    }

    fn finish_handshake(&mut self) {
        self.state = LinkState::Connected;
    }

    fn invalidate(&mut self) {
        self.state = LinkState::Desynchronized;
    }
}

#[derive(PartialEq, Eq)]
enum LinkState {
    Disconnected,
    Handshaking,
    Connected,
    Desynchronized,
}

pub fn begin_handshake() {
    critical_section::with(|cs| LINK.borrow_ref_mut(cs).begin_handshake())
}

pub fn finish_handshake() {
    critical_section::with(|cs| LINK.borrow_ref_mut(cs).finish_handshake())
}

/// Sends a protocol message, waiting if the channel is full.
///
/// Use this for messages that must not be dropped, such as acks and responses
/// the host is actively waiting on. Silently drops (and counts as
/// `DROPPED_MESSAGES`) if the link isn't `Connected`. Without a live host on
/// the other end, waiting here would just block forever. Use
/// `handshake_send` instead during the handshake itself.
pub async fn send(message: impl Into<ProtocolMessage>) {
    if !is_connected() {
        DROPPED_MESSAGES.inc();
        return;
    }
    PROTOCOL_CH.send(message.into()).await
}

/// Sends a protocol message without blocking, dropping it if the channel is
/// full or the link isn't `Connected`.
///
/// Use this from contexts that can't await, such as the ISR, for messages
/// where losing one occasionally is acceptable (e.g. limit-switch events).
///
/// A dropped send is meant to invalidate the link, since the host may now
/// be out of sync, `invalidate()` below is disabled only for local dev,
/// where drops are frequent enough to make it impractical. Re-enable it
/// outside of development.
pub fn try_send(message: impl Into<ProtocolMessage>) {
    if !is_connected() {
        DROPPED_MESSAGES.inc();
        return;
    }
    if PROTOCOL_CH.try_send(message.into()).is_err() {
        // invalidate();
        DROPPED_MESSAGES.inc();
    }
}

/// Same as `send`, used specifically for handshake traffic.
///
/// Unlike `send`, this does not require the link to already be `Connected`,
/// handshake messages are what *bring* the link to that state in the first
/// place.
pub async fn handshake_send(message: impl Into<ProtocolMessage>) {
    PROTOCOL_CH.send(message.into()).await
}

pub fn invalidate() {
    critical_section::with(|cs| {
        LINK.borrow_ref_mut(cs).invalidate();
    })
}

// Development builds allow logs before the link is established so that
// connection and initialization failures remain observable.
#[cfg(feature = "dev-logs")]
pub fn can_send_logs() -> bool {
    true
}

#[cfg(not(feature = "dev-logs"))]
pub fn can_send_logs() -> bool {
    is_connected()
}

pub fn is_connected() -> bool {
    critical_section::with(|cs| LINK.borrow_ref(cs).state == LinkState::Connected)
}

use core::fmt::Write;
use emblize::ser::serialize_into;
use esp_hal::peripherals::UART0;
use heapless::String;
use serde::Serialize;

/// UART writer used by the panic handler.
///
/// Once a panic occurs, normal system operation can no longer be relied upon.
/// Panic messages are therefore sent directly through UART0 using blocking I/O,
/// bypassing the normal link and task infrastructure.
#[derive(Default)]
pub struct PanicUart {
    // Panic handling is a terminal path, so reserve more space for the error
    // message than normal runtime logging requires.
    buffer: String<256>,
}

impl PanicUart {
    pub fn new() -> Self {
        Self {
            buffer: String::new(),
        }
    }

    pub fn send_frame(self) {
        // Recreate the serialized enum layout expected by the host protocol.
        // Variant positions are significant, so placeholder variants preserve the
        // discriminants used by the normal message types.
        #[allow(unused)]
        #[derive(Serialize)]
        #[allow(
            clippy::large_enum_variant,
            reason = "panic logging is infrequent and avoids heap allocation"
        )]
        enum EMessage {
            Reserved0,
            Reserved1,
            Reserved2,
            Log(ELog),
        }

        #[allow(unused)]
        #[derive(Serialize)]
        #[allow(clippy::large_enum_variant)]
        enum ELog {
            Reserved0,
            Reserved1,
            Reserved2,
            Error(String<256>),
        }

        let msg = EMessage::Log(ELog::Error(self.buffer));

        let mut frame = [0u8; 512];

        let len = serialize_into(&msg, &mut frame[4..]).unwrap();
        let len_bytes = (len as u16).to_be_bytes();

        frame[0] = 0xAA;
        frame[1] = 0x55;
        frame[2] = len_bytes[0];
        frame[3] = len_bytes[1];

        for b in &frame[..4 + len] {
            // Blocking UART is acceptable here: panic handling never returns to normal execution.
            unsafe {
                uart_write_byte_blocking(*b);
            }
        }
    }
}

impl Write for PanicUart {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.buffer.push_str(s).map_err(|_| core::fmt::Error)
    }
}

/// Writes one byte directly to UART0, blocking until space is available.
///
/// # Safety
///
/// The caller must ensure that UART0 is valid and accessible for the
/// current target, and that accessing it is safe in the current system
/// state. This function intentionally bypasses normal UART ownership
/// because it is used for panic reporting.
pub unsafe fn uart_write_byte_blocking(byte: u8) {
    let uart = unsafe { &*UART0::ptr() };

    while uart.status().read().txfifo_cnt().bits() >= 127 {}

    uart.fifo()
        .write(|w| unsafe { w.rxfifo_rd_byte().bits(byte) });
}

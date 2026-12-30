use embassy_futures::select::{Either, select};
use emblize::ser::serialize_into;
use esp_hal::{Async, uart::UartTx};
use heapless::String;

use crate::{
    info,
    protocol::{LOG_CH, Log, Message, PROTOCOL_CH},
};

const MAX_PAYLOAD_SIZE: usize = 256;
const FRAME_HEADER_SIZE: usize = 4;

#[embassy_executor::task]
pub async fn message_task(mut tx: UartTx<'static, Async>) {
    use embedded_io_async::Write;

    info!("Msg task init");

    // A serialization failure is itself reported through the same serialization
    // path. Only report the first failure to avoid recursively generating
    // serialization errors.
    let mut ser_failed_once = false;

    loop {
        // Logs are kept separate because they require more storage than regular
        // protocol messages due to their string payloads.
        let msg: Message = match select(PROTOCOL_CH.receive(), LOG_CH.receive()).await {
            Either::First(response) => response.into(),
            Either::Second(log) => log.into(),
        };

        // Serialize the message directly into the payload area of the frame.
        // This avoids a separate intermediate serialization buffer.
        let mut frame = [0u8; MAX_PAYLOAD_SIZE + FRAME_HEADER_SIZE];

        let len = match serialize_into(&msg, &mut frame[FRAME_HEADER_SIZE..]) {
            Ok(bytes) => bytes,
            Err(_) => {
                ser_failed_once = if ser_failed_once { continue } else { true };

                let error = Log::Error(
                    String::try_from("Serialization failed. Suppressing ser- errors").unwrap(),
                );
                LOG_CH.send(error).await;

                continue;
            }
        };

        // Build the frame header.
        // sync (2 bytes) | payload length (2 bytes) | serialized payload
        let len_bytes = (len as u16).to_be_bytes();
        frame[0] = 0xAA;
        frame[1] = 0x55;
        frame[2] = len_bytes[0];
        frame[3] = len_bytes[1];

        // Do not transmit the unused portion of the frame buffer.
        let _ = tx.write_all(&frame[..4 + len]).await;
    }
}

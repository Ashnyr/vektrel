use core::sync::atomic::Ordering;

use emblize::{FrameParser, from_bytes};
use esp_hal::{Async, uart::UartRx};

use crate::config::{BASE_FEED_RATE, MOTION_CONFIG};
use crate::diagnostics::{DECODED_COUNT, DROPPED_MESSAGES, PLAN_TARGET, UNDERRUN_COUNT};
use crate::motion::{MOTION_CH, STOP, with_motion_system};
use crate::protocol::{Ack, Command, CommandKind, Diag, DiagKind, Response, SyncData, link};
use crate::tasks::PREPARER_WAKE;
use crate::tasks::telemetry::POSITION_REPORTING;
use crate::{err, info};

#[embassy_executor::task]
pub async fn command_task(mut rx: UartRx<'static, Async>) {
    // UART is a byte stream, so reads do not necessarily align with protocol frames.
    // FrameParser accumulates incoming bytes and reconstructs complete frames using
    // the protocol synchronization sequence.
    let mut parser = FrameParser::<[u8; 256]>::new(&[0xAA, 0x55]);

    info!("Cmd task init");

    'outer: loop {
        // The parser stores incoming data in a ring buffer. The writable region may
        // wrap around the physical end of the buffer, so it can be split into two
        // slices that form one logical contiguous region.
        let (first, second) = parser.writable();

        let mut total_read = 0;

        // `writable()` may return only one region when the writable area does not
        // wrap around the end of the buffer, leaving the second slice empty.
        if !first.is_empty() {
            let Ok(n) = rx.read_async(first).await else {
                continue;
            };
            total_read += n;

            // If the first region was filled, continue into the second if available.
            if n == first.len() && !second.is_empty() {
                let Ok(m) = rx.read_async(second).await else {
                    continue;
                };
                total_read += m;
            }
        }

        // Commit the bytes written above to the parser's readable stream.
        parser.advance(total_read);

        // A frame may wrap around the parser's ring buffer, while deserialization
        // requires a contiguous byte slice. poll_frame() reconstructs the next
        // complete frame into this temporary buffer.
        let mut frame_out = [0u8; 128];

        while let Some(length) = parser.poll_frame(&mut frame_out) {
            // Command IDs allow asynchronous acknowledgements to be associated with the
            // command that produced them. Receiving a command does not necessarily mean
            // that its operation has completed.
            let Ok(Command { id, kind }) = from_bytes::<Command>(&frame_out[..length]) else {
                err!("failed to deserialize");
                continue 'outer;
            };

            DECODED_COUNT.inc();

            // Before the handshake is complete, only handshake messages are accepted.
            if !link::is_connected() {
                match kind {
                    CommandKind::Handshake => {
                        link::begin_handshake();
                        link::handshake_send(Ack(id)).await;

                        let buf_capacity = critical_section::with(|cs| {
                            with_motion_system(cs, |motion_system| motion_system.planner.capacity())
                        });

                        // Send the host the machine parameters required to initialize its local
                        // motion and buffering state.
                        let sync_data = Response::SyncData(SyncData {
                            bs: buf_capacity as u16,
                            fr: BASE_FEED_RATE,
                            ac: MOTION_CONFIG.acceleration,
                            bo: MOTION_CONFIG.boundary.into(),
                        });

                        link::handshake_send(sync_data).await;
                    }

                    // This acts as an acknowledgment sent by the host upon receiving the
                    // synchronization data, so there is no need to respond with an Ack.
                    CommandKind::HandshakeAcknowledgment => {
                        link::finish_handshake();
                        info!("Link connected")
                    }

                    _ => {}
                }

                continue;
            }

            match kind {
                CommandKind::Stop => {
                    STOP.store(true, Ordering::Relaxed);

                    info!("Emergency stop activated");
                    link::send(Ack(id)).await;
                }

                CommandKind::ReleaseStop => {
                    STOP.store(false, Ordering::Relaxed);

                    info!("Emergency stop released");
                    link::send(Ack(id)).await;
                }

                CommandKind::Start => {
                    PREPARER_WAKE.signal(());
                    critical_section::with(|cs| {
                        with_motion_system(cs, |motion_system| {
                            motion_system.run();
                        })
                    });

                    link::send(Ack(id)).await;
                }

                CommandKind::EnablePositionReports => {
                    POSITION_REPORTING.store(true, Ordering::Relaxed);
                    link::send(Ack(id)).await
                }

                CommandKind::DisablePositionReports => {
                    POSITION_REPORTING.store(false, Ordering::Relaxed);
                    link::send(Ack(id)).await
                }

                // Motion commands are forwarded to cnc_task together with their command ID.
                // The motion task determines when the command can be acknowledged.
                CommandKind::Motion(cmd) => MOTION_CH.send((id, cmd)).await,

                CommandKind::Diag(kind) => {
                    let diagnostic = match kind {
                        DiagKind::DecodedCommands => Diag::DecodedCommands(DECODED_COUNT.get()),
                        DiagKind::DroppedMessages => Diag::DroppedMessages(DROPPED_MESSAGES.get()),
                        DiagKind::UnderrunCount => Diag::MissedPrepCount(UNDERRUN_COUNT.get()),
                        DiagKind::PlanTarget => {
                            let (min, max, avg) = PLAN_TARGET.snapshot();
                            Diag::PlanTarget { min, max, avg }
                        }
                        DiagKind::BlockBufferLen => {
                            let len = critical_section::with(|cs| {
                                with_motion_system(cs, |motion_system| {
                                    motion_system.planner.buffer_len()
                                })
                            });
                            Diag::BlockBufferLen(len as u16)
                        }
                    };

                    // Diagnostics return both an acknowledgement and a separate diagnostic response.
                    link::send(Ack(id)).await;
                    link::send(diagnostic).await;
                }

                CommandKind::DiagReset(kind) => {
                    match kind {
                        DiagKind::DecodedCommands => DECODED_COUNT.reset(),
                        DiagKind::DroppedMessages => DROPPED_MESSAGES.reset(),
                        DiagKind::UnderrunCount => UNDERRUN_COUNT.reset(),
                        DiagKind::PlanTarget => PLAN_TARGET.reset(),
                        DiagKind::BlockBufferLen => {}
                    };
                    link::send(Ack(id)).await;
                }

                _ => {}
            }
        }
    }
}

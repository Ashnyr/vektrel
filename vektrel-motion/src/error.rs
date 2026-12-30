use thiserror::Error;

#[derive(Error, Debug)]
pub enum Error {
    #[error("Ring buffer already full")]
    BufferFull,
}

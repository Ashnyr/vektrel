use core::mem::MaybeUninit;

use crate::Error;

/// A fixed-size ring buffer using one reserved slot to distinguish
/// between the empty and full states.
///
/// The actual usable capacity is always CAP - 1.
///
/// # Example
///
/// RingBuffer<33, T> stores up to 32 elements.
pub struct RingBuffer<const CAP: usize, T> {
    pub buf: [MaybeUninit<T>; CAP],
    pub head: usize,
    pub tail: usize,
}

impl<const CAP: usize, T> Default for RingBuffer<CAP, T>
where
    T: Copy,
{
    fn default() -> Self {
        Self::new()
    }
}

impl<const CAP: usize, T> RingBuffer<CAP, T>
where
    T: Copy,
{
    pub const fn new() -> Self {
        Self {
            buf: [MaybeUninit::uninit(); CAP],
            head: 0,
            tail: 0,
        }
    }

    #[inline]
    pub fn clear(&mut self) {
        self.head = 0;
        self.tail = 0;
    }

    #[inline]
    pub fn capacity(&self) -> usize {
        CAP - 1
    }

    /// Index one slot after `i`, wrapping around.
    #[inline]
    pub fn next(&self, i: usize) -> usize {
        (i + 1) % CAP
    }

    /// Index one slot before `i`, wrapping around.
    #[inline]
    pub fn prev(&self, i: usize) -> usize {
        (i + CAP - 1) % CAP
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.head == self.tail
    }

    #[inline]
    pub fn is_full(&self) -> bool {
        self.next(self.tail) == self.head
    }

    #[inline]
    pub fn len(&self) -> usize {
        (self.tail + CAP - self.head) % CAP
    }

    pub fn peek(&self) -> Option<&T> {
        if self.is_empty() {
            return None;
        }

        Some(unsafe { self.buf[self.head].assume_init_ref() })
    }

    /// Like `peek`, but for the element right after the front. It's useful
    /// for callers that need to look one step ahead without dequeuing.
    pub fn peek_second(&self) -> Option<&T> {
        if self.len() < 2 {
            return None;
        }
        let idx = self.next(self.head);
        Some(unsafe { self.buf[idx].assume_init_ref() })
    }

    /// Returns the element at `index`, with no bounds/occupancy check.
    ///
    /// # Safety
    ///
    /// `index` must fall within the currently occupied range
    /// `[head, tail)` (wrapping). Any other index reads uninitialized
    /// memory.
    pub fn get(&self, index: usize) -> &T {
        unsafe { self.buf[index].assume_init_ref() }
    }

    /// Same contract as `get`, mutable.
    ///
    /// # Safety
    ///
    /// Same as `get`, `index` must be inside the occupied range.
    pub fn get_mut(&mut self, index: usize) -> &mut T {
        unsafe { self.buf[index].assume_init_mut() }
    }

    /// Adds `item` at the back. Fails if the buffer is full.
    pub fn enqueue(&mut self, item: T) -> Result<(), Error> {
        if self.is_full() {
            return Err(Error::BufferFull);
        }

        self.buf[self.tail].write(item);
        self.tail = self.next(self.tail);

        Ok(())
    }

    /// Removes and returns the element at the front, if any.
    pub fn dequeue(&mut self) -> Option<T> {
        if self.is_empty() {
            return None;
        }

        let value = unsafe { self.buf[self.head].assume_init_read() };

        self.head = self.next(self.head);
        Some(value)
    }
}

pub struct RingBufferIter<'a, const N: usize, T> {
    ring: &'a RingBuffer<N, T>,
    pos: usize,
}

impl<T, const CAP: usize> RingBuffer<CAP, T> {
    pub fn iter(&self) -> RingBufferIter<'_, CAP, T> {
        RingBufferIter { ring: self, pos: 0 }
    }
}

impl<'a, const CAP: usize, T> Iterator for RingBufferIter<'a, CAP, T>
where
    T: Copy,
{
    type Item = T;

    fn next(&mut self) -> Option<Self::Item> {
        if self.pos >= self.ring.len() {
            return None;
        }

        let index = (self.ring.head + self.pos) % self.ring.buf.len();

        self.pos += 1;

        let value = unsafe { self.ring.buf[index].assume_init_read() };
        Some(value)
    }
}

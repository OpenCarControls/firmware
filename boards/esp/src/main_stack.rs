//! How deep the main stack (CPU0's, where the Embassy executor polls every task) has
//! been, for the logs: the heap and the stack share the same SRAM, and xtask sizes the
//! heap from this figure (docs/architecture.md).

/// Written over the unused part of the stack at boot; the first word from the bottom
/// that differs marks the deepest the stack has been.
const PAINT: u32 = 0x5A5A_A5A5;

/// Left unpainted at the bottom: esp-hal's stack guard word is there (60 B up by
/// default), watched for writes.
const GUARD_ROOM: usize = 256;

/// Left unpainted below the caller's frame.
const BELOW_CALLER: usize = 1024;

unsafe extern "C" {
    static _stack_end_cpu0: u32;
    static _stack_start_cpu0: u32;
}

/// The stack's bottom and top addresses.
fn bounds() -> (usize, usize) {
    (
        core::ptr::addr_of!(_stack_end_cpu0) as usize,
        core::ptr::addr_of!(_stack_start_cpu0) as usize,
    )
}

/// Paints the main stack below the caller. Call once, early, from a task (they all run
/// on the main stack).
///
/// Never inlined: `marker` has to be below every caller's frame. Inlined into the main
/// task, whose frame is over 4 KB, it is above that frame's own locals, and they would be
/// painted over.
#[inline(never)]
pub(crate) fn paint() {
    let (end, start) = bounds();
    let marker = 0u32;
    let here = core::hint::black_box(&marker) as *const u32 as usize;
    if !(end..start).contains(&here) {
        return;
    }
    let mut word = (end + GUARD_ROOM) & !3;
    while word + BELOW_CALLER < here {
        // SAFETY: the word is in the main stack, below the frame of this function and
        // its callers: nothing live is there. An interrupt that uses it meanwhile is
        // done with it before this loop runs again.
        unsafe { core::ptr::write_volatile(word as *mut u32, PAINT) };
        word += 4;
    }
}

/// The most the main stack has used since `paint`, and its size, in bytes.
pub(crate) fn peak() -> (usize, usize) {
    let (end, start) = bounds();
    let mut word = (end + GUARD_ROOM) & !3;
    // SAFETY: reads words of the main stack, below the current frame.
    while word < start && unsafe { core::ptr::read_volatile(word as *const u32) } == PAINT {
        word += 4;
    }
    (start - word, start - end)
}

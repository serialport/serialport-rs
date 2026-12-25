#![warn(clippy::undocumented_unsafe_blocks)]

use std::os::unix::io::RawFd;

use bitflags::bitflags;
use nix::libc;

use crate::Result;

// These are wrapped in a module because they're `pub` by default.
//
// The `nix` macros below generate `unsafe fn`s because `nix` can't check that a request code
// matches the argument type the kernel expects for it. Each one here is declared with the
// argument type the platform headers give for that request, so calling them is sound as long as
// any pointer passed in is valid for that type. An invalid or non-terminal `fd` is not a memory
// safety problem: the kernel returns an error such as `EBADF` or `ENOTTY` instead.
mod raw {
    use nix::libc;
    use nix::{ioctl_none_bad, ioctl_read, ioctl_read_bad, ioctl_write_ptr, ioctl_write_ptr_bad};

    ioctl_none_bad!(tiocexcl, libc::TIOCEXCL);
    ioctl_none_bad!(tiocnxcl, libc::TIOCNXCL);
    ioctl_read_bad!(tiocmget, libc::TIOCMGET, libc::c_int);
    ioctl_none_bad!(tiocsbrk, libc::TIOCSBRK);
    ioctl_none_bad!(tioccbrk, libc::TIOCCBRK);

    #[cfg(any(target_os = "android", target_os = "linux"))]
    ioctl_read_bad!(fionread, libc::FIONREAD, libc::c_int);

    // See: /usr/include/sys/filio.h
    #[cfg(any(
        target_os = "dragonfly",
        target_os = "freebsd",
        target_os = "illumos",
        target_os = "ios",
        target_os = "macos",
        target_os = "netbsd",
        target_os = "openbsd",
    ))]
    ioctl_read!(fionread, b'f', 127, libc::c_int);

    #[cfg(any(target_os = "android", target_os = "linux", target_os = "illumos"))]
    ioctl_read_bad!(tiocoutq, libc::TIOCOUTQ, libc::c_int);

    // See: /usr/include/sys/ttycom.h
    #[cfg(any(
        target_os = "dragonfly",
        target_os = "freebsd",
        target_os = "ios",
        target_os = "macos",
        target_os = "netbsd",
        target_os = "openbsd"
    ))]
    ioctl_read!(tiocoutq, b't', 115, libc::c_int);

    #[cfg(target_os = "illumos")]
    ioctl_write_ptr_bad!(i_push, libc::I_PUSH, libc::c_char);

    ioctl_write_ptr_bad!(tiocmbic, libc::TIOCMBIC, libc::c_int);
    ioctl_write_ptr_bad!(tiocmbis, libc::TIOCMBIS, libc::c_int);
    ioctl_read!(
        #[cfg(any(
            target_os = "android",
            all(
                target_os = "linux",
                not(any(target_arch = "powerpc", target_arch = "powerpc64"))
            )
        ))]
        tcgets2,
        b'T',
        0x2A,
        libc::termios2
    );
    ioctl_write_ptr!(
        #[cfg(any(
            target_os = "android",
            all(
                target_os = "linux",
                not(any(target_arch = "powerpc", target_arch = "powerpc64"))
            )
        ))]
        tcsets2,
        b'T',
        0x2B,
        libc::termios2
    );
    #[cfg(any(target_os = "ios", target_os = "macos"))]
    const IOSSIOSPEED: libc::c_ulong = 0x80045402;
    ioctl_write_ptr_bad!(
        #[cfg(any(target_os = "ios", target_os = "macos"))]
        iossiospeed,
        IOSSIOSPEED,
        libc::speed_t
    );
}

bitflags! {
    /// Flags to indicate which wires in a serial connection to use
    pub struct SerialLines: libc::c_int {
        const DATA_SET_READY = libc::TIOCM_DSR;
        const DATA_TERMINAL_READY = libc::TIOCM_DTR;
        const REQUEST_TO_SEND = libc::TIOCM_RTS;
        const SECONDARY_TRANSMIT = libc::TIOCM_ST;
        const SECONDARY_RECEIVE = libc::TIOCM_SR;
        const CLEAR_TO_SEND = libc::TIOCM_CTS;
        const DATA_CARRIER_DETECT = libc::TIOCM_CAR;
        const RING = libc::TIOCM_RNG;
    }
}

pub fn tiocexcl(fd: RawFd) -> Result<()> {
    // SAFETY: `TIOCEXCL` takes no argument, so the kernel doesn't access any of our memory.
    unsafe { raw::tiocexcl(fd) }
        .map(|_| ())
        .map_err(|e| e.into())
}

pub fn tiocnxcl(fd: RawFd) -> Result<()> {
    // SAFETY: `TIOCNXCL` takes no argument, so the kernel doesn't access any of our memory.
    unsafe { raw::tiocnxcl(fd) }
        .map(|_| ())
        .map_err(|e| e.into())
}

pub fn tiocmget(fd: RawFd) -> Result<SerialLines> {
    let mut status: libc::c_int = 0;
    // SAFETY: `&mut status` points to a live, writable `c_int`, which is what `TIOCMGET` writes.
    unsafe { raw::tiocmget(fd, &mut status) }
        .map(|_| SerialLines::from_bits_truncate(status))
        .map_err(|e| e.into())
}

pub fn tiocsbrk(fd: RawFd) -> Result<()> {
    // SAFETY: `TIOCSBRK` takes no argument, so the kernel doesn't access any of our memory.
    unsafe { raw::tiocsbrk(fd) }
        .map(|_| ())
        .map_err(|e| e.into())
}

pub fn tioccbrk(fd: RawFd) -> Result<()> {
    // SAFETY: `TIOCCBRK` takes no argument, so the kernel doesn't access any of our memory.
    unsafe { raw::tioccbrk(fd) }
        .map(|_| ())
        .map_err(|e| e.into())
}

pub fn fionread(fd: RawFd) -> Result<u32> {
    let mut retval: libc::c_int = 0;
    // SAFETY: `&mut retval` points to a live, writable `c_int`, which is what `FIONREAD` writes.
    unsafe { raw::fionread(fd, &mut retval) }
        .map(|_| retval as u32)
        .map_err(|e| e.into())
}

pub fn tiocoutq(fd: RawFd) -> Result<u32> {
    let mut retval: libc::c_int = 0;
    // SAFETY: `&mut retval` points to a live, writable `c_int`, which is what `TIOCOUTQ` writes.
    unsafe { raw::tiocoutq(fd, &mut retval) }
        .map(|_| retval as u32)
        .map_err(|e| e.into())
}

pub fn tiocmbic(fd: RawFd, status: SerialLines) -> Result<()> {
    let bits = status.bits() as libc::c_int;
    // SAFETY: `&bits` points to a live `c_int`, which is what `TIOCMBIC` reads.
    unsafe { raw::tiocmbic(fd, &bits) }
        .map(|_| ())
        .map_err(|e| e.into())
}

pub fn tiocmbis(fd: RawFd, status: SerialLines) -> Result<()> {
    let bits = status.bits() as libc::c_int;
    // SAFETY: `&bits` points to a live `c_int`, which is what `TIOCMBIS` reads.
    unsafe { raw::tiocmbis(fd, &bits) }
        .map(|_| ())
        .map_err(|e| e.into())
}

#[cfg(target_os = "illumos")]
pub fn i_push(fd: RawFd, module: StreamsModule) -> Result<()> {
    let name = match module {
        StreamsModule::Ptem => b"ptem\x00".as_slice(),
        StreamsModule::Ldterm => b"ldterm\x00".as_slice(),
    };
    // SAFETY: `name` is a static, NUL-terminated byte string, which is what `I_PUSH` reads as
    // the module name.
    unsafe { raw::i_push(fd, name.as_ptr().cast()) }?;
    Ok(())
}

#[cfg(target_os = "illumos")]
pub enum StreamsModule {
    Ptem,
    Ldterm,
}

#[cfg(any(
    target_os = "android",
    all(
        target_os = "linux",
        not(any(target_arch = "powerpc", target_arch = "powerpc64"))
    )
))]
pub fn tcgets2(fd: RawFd) -> Result<libc::termios2> {
    let mut options = std::mem::MaybeUninit::uninit();
    // SAFETY: `options.as_mut_ptr()` points to writable memory that is sized and aligned for a
    // `termios2`, which is all `TCGETS2` writes to.
    match unsafe { raw::tcgets2(fd, options.as_mut_ptr()) } {
        // SAFETY: `TCGETS2` succeeded, and on success it fills in the whole struct.
        Ok(_) => Ok(unsafe { options.assume_init() }),
        Err(e) => Err(e.into()),
    }
}

#[cfg(any(
    target_os = "android",
    all(
        target_os = "linux",
        not(any(target_arch = "powerpc", target_arch = "powerpc64"))
    )
))]
pub fn tcsets2(fd: RawFd, options: &libc::termios2) -> Result<()> {
    // SAFETY: `options` is a reference, so it points to a valid, initialized `termios2`,
    // which is what `TCSETS2` reads.
    unsafe { raw::tcsets2(fd, options) }
        .map(|_| ())
        .map_err(|e| e.into())
}

#[cfg(any(target_os = "ios", target_os = "macos"))]
pub fn iossiospeed(fd: RawFd, baud_rate: &libc::speed_t) -> Result<()> {
    // SAFETY: `baud_rate` is a reference, so it points to a valid `speed_t`, which is what
    // `IOSSIOSPEED` reads.
    unsafe { raw::iossiospeed(fd, baud_rate) }
        .map(|_| ())
        .map_err(|e| e.into())
}

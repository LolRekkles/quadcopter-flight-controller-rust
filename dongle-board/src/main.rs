#![no_std]
#![no_main]
#![feature(alloc_error_handler)]

extern crate alloc;

use alloc::format;
use core::alloc::Layout;
use core::cmp::min;
use core::mem::MaybeUninit;
use core::ptr::addr_of_mut;
use core::sync::atomic::{AtomicBool, Ordering};

use tudelft_quadrupel::initialize::initialize;
use tudelft_quadrupel::led::Led::{Red, Yellow};
use tudelft_quadrupel::{entry, uart};
use tudelft_quadrupel::uart::receive_bytes;
use tudelft_quadrupel::time::assembly_delay;

/// nRF51822 RADIO peripheral registers
// All registers are memory mapped
const RADIO_BASE: u32 = 0x4000_1000;

// TXEN – set to 1 to prepare device for transmission (TXIDLE)
// After writing 1, poll READY to know when TX is ready for START
const RADIO_TXEN: *mut u32 = (RADIO_BASE + 0x000) as *mut u32;

// RXEN - set to 1 to prepare device for receiving (RXIDLE)
// After writing 1, poll READY to know when TX is ready for START
const RADIO_RXEN: *mut u32 = (RADIO_BASE + 0x004) as *mut u32;

// START – begins the actual TX/RX operation (packet transmission or reception)
const RADIO_START: *mut u32 = (RADIO_BASE + 0x008) as *mut u32;

// DISABLE – immediately moves the radio to DISABLED state from any other state
// Poll DISABLED event to confirm.
const RADIO_DISABLE: *mut u32 = (RADIO_BASE + 0x010) as *mut u32;

// READY – set when the radio has finished ramping up (TXIDLE or RXIDLE state)
// Cleared by writing 0.
const RADIO_READY: *mut u32 = (RADIO_BASE + 0x100) as *mut u32;

// END – set when a packet has finished transmitting or has been fully received into the DMA buffer
const RADIO_END: *mut u32 = (RADIO_BASE + 0x10C) as *mut u32;

// DISABLED – set when the radio reaches the DISABLED state after a DISABLE task
const RADIO_DISABLED: *mut u32 = (RADIO_BASE + 0x110) as *mut u32;

// PACKETPTR – address of the DMA packet buffer in RAM. The radio reads from/writes to this address directly
const RADIO_PACKETPTR: *mut u32 = (RADIO_BASE + 0x504) as *mut u32;

// FREQUENCY – sets the radio channel as an offset in MHz above 2400 MHz
const RADIO_FREQUENCY: *mut u32 = (RADIO_BASE + 0x508) as *mut u32;

// TXPOWER – output power in dBm. 0x00 gives maximum
const RADIO_TXPOWER: *mut u32 = (RADIO_BASE + 0x50C) as *mut u32;

// MODE – selects the modulation and data rate.
//      0 = NRF_1MBIT  (Nordic proprietary 1 Mbit/s GFSK)
//      1 = NRF_2MBIT
//      2 = NRF_250KBIT
//      3 = BLE_1MBIT
const RADIO_MODE: *mut u32 = (RADIO_BASE + 0x510) as *mut u32;

// PCNF0 – packet configuration register 0. Controls the length of the variable-length LENGTH field and the S0/S1 header fields
// that precede the payload on-air.
//       Bits  3:0  LFLEN - number of bits in the LENGTH field (we use 8)
//       Bit    8   S0LEN - 0 or 1 bytes of S0 header (we use 1, for msg type)
//       Bits 19:16 S1LEN - number of bits of S1 header (we use 0)
const RADIO_PCNF0: *mut u32 = (RADIO_BASE + 0x514) as *mut u32;

//  PCNF1 – packet configuration register 1.
//        Bits  7:0  MAXLEN  – maximum payload length in bytes (we use 255)
//        Bits 15:8  STATLEN – static length added to LENGTH field value (0)
//        Bits 18:16 BALEN   – base address length minus 1 byte (we use 4 → 5-byte addr)
//        Bit  24    ENDIAN  – 0 = little-endian (matches Cortex-M0)
//        Bit  25    WHITEEN – 1 = enable data whitening (reduces DC bias on-air)
const RADIO_PCNF1: *mut u32 = (RADIO_BASE + 0x518) as *mut u32;

// Address locations
const RADIO_BASE0: *mut u32 = (RADIO_BASE + 0x51C) as *mut u32;
const RADIO_PREFIX0: *mut u32 = (RADIO_BASE + 0x524) as *mut u32;
const RADIO_TXADDRESS: *mut u32 = (RADIO_BASE + 0x52C) as *mut u32;
const RADIO_RXADDRESSES: *mut u32 = (RADIO_BASE + 0x530) as *mut u32;

// CRCCNF – CRC configuration.
//        Bits 1:0  LEN      – CRC length in bytes (we use 3)
//        Bit   8   SKIPADDR – 1 = do not include the address bytes in the CRC
const RADIO_CRCCNF: *mut u32 = (RADIO_BASE + 0x534) as *mut u32;

// CRCPOLY – CRC polynomial (without the leading 1 bit)
const RADIO_CRCPOLY: *mut u32 = (RADIO_BASE + 0x538) as *mut u32;

// CRCINIT – CRC initial value
const RADIO_CRCINIT: *mut u32 = (RADIO_BASE + 0x53C) as *mut u32;

// STATE – read-only register showing the current radio state machine state.
//       0 = DISABLED, 1 = RXRU, 2 = RXIDLE, 3 = RX, 4 = RXDISABLE,
//       9 = TXRU, 10 = TXIDLE, 11 = TX, 12 = TXDISABLE
const RADIO_STATE: *const u32 = (RADIO_BASE + 0x550) as *const u32;

// CLOCK peripheral — needed to start HFCLK before RADIO can operate
const CLOCK_BASE: u32 = 0x4000_0000;
const CLOCK_HFCLKSTART: *mut u32 = (CLOCK_BASE + 0x000) as *mut u32;
const CLOCK_HFCLKSTARTED: *mut u32 = (CLOCK_BASE + 0x100) as *mut u32;

const MODE_NRF_1MBIT: u32 = 0;
const STATE_DISABLED: u32 = 0;
const RADIO_CHANNEL: u32 = 40; // 2440 MHz
const RADIO_ADDRESS_BASE: u32 = 0xDEAD_BEEF;
const RADIO_ADDRESS_PREFIX: u32 = 0xAB;
const MAX_PACKET: usize = 255;

static mut RADIO_RX_BUF_A: [u8; MAX_PACKET] = [0u8; MAX_PACKET];
static mut RADIO_RX_BUF_B: [u8; MAX_PACKET] = [0u8; MAX_PACKET];
static mut RADIO_TX_BUF:   [u8; MAX_PACKET] = [0u8; MAX_PACKET];
static mut UART_RX_BUF:    [u8; MAX_PACKET] = [0u8; MAX_PACKET];

// Staging buffer accumulates incoming UART bytes into a complete packet before radio transmits it.
static mut STAGE_BUF: [u8; MAX_PACKET] = [0u8; MAX_PACKET];
static mut STAGE_LEN: usize = 0;

static RADIO_RX_SELECT: AtomicBool = AtomicBool::new(false);

/// Radio methods
// The RADIO is initialised but left in RX standby; it only receives bytes when CommInterface::transport == CommTransport::Radio
pub fn radio_init() {
    unsafe {
        // Start the clock
        CLOCK_HFCLKSTART.write_volatile(1);
        while CLOCK_HFCLKSTARTED.read_volatile() == 0 {}
        CLOCK_HFCLKSTARTED.write_volatile(0);

        RADIO_MODE.write_volatile(MODE_NRF_1MBIT);

        RADIO_FREQUENCY.write_volatile(RADIO_CHANNEL);

        RADIO_TXPOWER.write_volatile(0x00);

        RADIO_PCNF0.write_volatile((8 << 0) | (1 << 8) | (0 << 16));
        RADIO_PCNF1.write_volatile((255 << 0) | (0 << 8) | (4 << 16) | (0 << 24) | (1 << 25));

        RADIO_BASE0.write_volatile(RADIO_ADDRESS_BASE);
        RADIO_PREFIX0.write_volatile(RADIO_ADDRESS_PREFIX);
        RADIO_TXADDRESS.write_volatile(0);
        RADIO_RXADDRESSES.write_volatile(1);

        RADIO_CRCCNF.write_volatile((3 << 0) | (1 << 8));
        RADIO_CRCPOLY.write_volatile(0x0000_065B);
        RADIO_CRCINIT.write_volatile(0x00AA_AA00);

        RADIO_RX_BUF_A[0] = 0;
        RADIO_PACKETPTR.write_volatile(RADIO_RX_BUF_A.as_ptr() as u32);
        radio_start_rx();
    }
}

unsafe fn radio_start_rx() {
    // Clear stale events so we do not see leftovers from the previous operation.
    RADIO_READY.write_volatile(0);
    RADIO_END.write_volatile(0);

    // Ramp up the receiver.
    RADIO_RXEN.write_volatile(1);

    // Wait for RXIDLE
    while RADIO_READY.read_volatile() == 0 {}
    RADIO_READY.write_volatile(0);

    // Begin receiving.  The radio will write an incoming packet into PACKETPTR
    RADIO_START.write_volatile(1);
}

unsafe fn radio_send(data: &[u8]) {
    let len = min(data.len(), MAX_PACKET - 1);

    // Stop the ongoing RX
    RADIO_DISABLE.write_volatile(1);
    while RADIO_STATE.read_volatile() != STATE_DISABLED {}
    RADIO_DISABLED.write_volatile(0);

    // packet layout: byte 0 is the LENGTH field, bytes 1..=len are the payload
    RADIO_TX_BUF[0] = len as u8;
    RADIO_TX_BUF[1..=len].copy_from_slice(&data[..len]);
    RADIO_PACKETPTR.write_volatile(RADIO_TX_BUF.as_ptr() as u32);
    RADIO_END.write_volatile(0);
    RADIO_READY.write_volatile(0);

    // Ramp up TX, wait for TXIDLE, then start.
    RADIO_TXEN.write_volatile(1);
    while RADIO_READY.read_volatile() == 0 {}
    RADIO_READY.write_volatile(0);
    RADIO_START.write_volatile(1);

    // Wait for the packet to finish transmitting.
    while RADIO_END.read_volatile() == 0 {}
    RADIO_END.write_volatile(0);

    // Disable TX.
    RADIO_DISABLE.write_volatile(1);
    while RADIO_STATE.read_volatile() != STATE_DISABLED {}
    RADIO_DISABLED.write_volatile(0);

    // Re-arm RX on whichever buffer is not currently being processed.
    let use_a = !RADIO_RX_SELECT.load(Ordering::Relaxed);
    let buf_ptr = if use_a { RADIO_RX_BUF_A.as_ptr() } else { RADIO_RX_BUF_B.as_ptr() };
    RADIO_PACKETPTR.write_volatile(buf_ptr as u32);
    radio_start_rx();
}

unsafe fn radio_try_receive(out: &mut [u8; MAX_PACKET]) -> Option<usize> {
    // Return None if we don't have a complete packet
    if RADIO_END.read_volatile() == 0 {
        return None;
    }
    RADIO_END.write_volatile(0);

    // Determine which buffer the DMA just finished writing into and switch to the other
    let current_is_a = !RADIO_RX_SELECT.load(Ordering::Relaxed);
    let (src, next_ptr) = if current_is_a {
        RADIO_RX_SELECT.store(true, Ordering::Relaxed);
        RADIO_RX_BUF_B[0] = 0;
        RADIO_PACKETPTR.write_volatile(RADIO_RX_BUF_B.as_ptr() as u32);
        (&RADIO_RX_BUF_A, RADIO_RX_BUF_B.as_ptr())
    } else {
        RADIO_RX_SELECT.store(false, Ordering::Relaxed);
        RADIO_RX_BUF_A[0] = 0;
        RADIO_PACKETPTR.write_volatile(RADIO_RX_BUF_A.as_ptr() as u32);
        (&RADIO_RX_BUF_B, RADIO_RX_BUF_A.as_ptr())
    };

    // packet layout: byte 0 is the LENGTH field, bytes 1..=len are the payload
    let n = src[0] as usize;
    if n > 0 && n < MAX_PACKET {
        out[..n].copy_from_slice(&src[1..=n]);
    }

    // Disable and immediately re-arm RX on the new buffer
    RADIO_DISABLE.write_volatile(1);
    while RADIO_STATE.read_volatile() != STATE_DISABLED {}
    RADIO_DISABLED.write_volatile(0);
    RADIO_PACKETPTR.write_volatile(next_ptr as u32);
    radio_start_rx();

    Some(n)
}

const HEAP_SIZE: usize = 4096;

#[entry]
fn main() -> ! {
    {
        static mut HEAP: [MaybeUninit<u8>; HEAP_SIZE] = [MaybeUninit::uninit(); HEAP_SIZE];
        unsafe { initialize(addr_of_mut!(HEAP), false); }
    }

    Yellow.on();

    unsafe { radio_init(); }

    const SYNC_BYTE: u8 = 0xFF;

    loop {
        // Read whatever UART bytes the PC sent this tick
        let n = receive_bytes(unsafe { &mut UART_RX_BUF });

        for i in 0..n {
            let b = unsafe { UART_RX_BUF[i] };

            // When we see a SYNC_BYTE and already have data staged, the staged data is a complete packet so we transmit it before starting the new one
            if b == SYNC_BYTE && unsafe { STAGE_LEN } > 0 {
                unsafe {
                    radio_send(&STAGE_BUF[..STAGE_LEN]);
                    STAGE_LEN = 0;
                }
            }

            unsafe {
                if STAGE_LEN < MAX_PACKET {
                    STAGE_BUF[STAGE_LEN] = b;
                    STAGE_LEN += 1;
                }
            }
        }

        // If the drone sent a packet over radio, forward it on UART
        let mut radio_out = [0u8; MAX_PACKET];
        if let Some(n) = unsafe { radio_try_receive(&mut radio_out) } {
            let _ = uart::send_bytes(&radio_out[..n]);
        }
    }
}

#[inline(never)]
#[cfg(not(test))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    let _ = uart::send_bytes("DONGLE PANIC\n".as_bytes());
    assembly_delay(5_000_000);
    loop {
        let _ = Red.toggle();
        assembly_delay(1_000_000);
    }
}

#[alloc_error_handler]
fn alloc_error(_layout: Layout) -> ! {
    loop {}
}
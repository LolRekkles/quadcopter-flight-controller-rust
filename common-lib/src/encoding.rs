#[derive(Debug)]
pub enum DecodeResult8 {
    /// No error detected.
    NoError {
        data: u8,
    },

    /// A single-bit error was detected and corrected.
    Corrected {
        data: u8,
        corrected_bit: u8,
    },

    /// An uncorrectable error was detected.
    Uncorrectable,
}

// Bitmasks for the parity bits (over 4 data bits at positions 3,5,6,7)
const PBIT1_MASK8: u8 = 0b0000_1011; // data bits 0,1,3 → positions 3,5,7
const PBIT2_MASK8: u8 = 0b0000_1101; // data bits 0,2,3 → positions 3,6,7
const PBIT4_MASK8: u8 = 0b0000_1110; // data bits 1,2,3 → positions 5,6,7

// DATA_POSITIONS_8: [u8; 4] = [3, 5, 6, 7]
const DATA_POSITIONS_MIN_1_8: [u8; 4] = [2, 4, 5, 6];

const PARITY_POSITIONS_8: [u8; 3] = [1, 2, 4];
const PARITY_POSITIONS_MIN_1_8: [u8; 3] = [0, 1, 3];

const GLOBAL_PARITY_POSITION_8: u8 = 8;
const GLOBAL_PARITY_POSITION_MIN_1_8: u8 = 7;

pub fn encode8(mut data: u8) -> u8 {
    let bit1_cnt = (data & PBIT1_MASK8).count_ones();
    let bit2_cnt = (data & PBIT2_MASK8).count_ones();
    let bit4_cnt = (data & PBIT4_MASK8).count_ones();

    let pbit1 = (bit1_cnt & 1) as u8;
    let pbit2 = (bit2_cnt & 1) as u8;
    let pbit4 = (bit4_cnt & 1) as u8;

    let pbits: [u8; 3] = [pbit1, pbit2, pbit4];

    let mut encoded = 0u8;

    // Shift data bits to correct positions
    for i in 0..4 {
        let bit = data & 1;
        encoded |= bit << DATA_POSITIONS_MIN_1_8[i];
        data >>= 1;
    }

    // Put parity bits in their place
    for i in 0..3 {
        encoded |= pbits[i] << PARITY_POSITIONS_MIN_1_8[i];
    }

    // Global parity bit for 2 bit error detection
    let global_parity = (encoded.count_ones() & 1) as u8;
    encoded |= global_parity << GLOBAL_PARITY_POSITION_MIN_1_8;

    encoded
}

pub fn decode8(mut encoded: u8) -> DecodeResult8 {
    // Build syndrome
    let mut syndrome = 0u8;

    for i in 0..3 {
        let parity_pos = PARITY_POSITIONS_8[i];
        let mut parity = 0u32;

        // Check all 7 Hamming bits (exclude global parity at 8)
        for pos in 1u8..=7 {
            if pos & parity_pos != 0 {
                parity ^= ((encoded >> (pos - 1)) & 1) as u32;
            }
        }

        if parity != 0 {
            syndrome |= parity_pos;
        }
    }

    // Compute global parity
    let global_parity = (encoded.count_ones() & 1) as u8;

    match (syndrome, global_parity) {
        (0, 0) => {
            // No error
        }

        (0, 1) => {
            // Error in global parity bit only
            encoded ^= 1 << GLOBAL_PARITY_POSITION_MIN_1_8;
        }

        (s, 1) if s != 0 => {
            // Single-bit error at position s
            encoded ^= 1 << (s - 1);
        }

        (_, 0) => {
            // Double-bit error (detected but not correctable)
            return DecodeResult8::Uncorrectable;
        }

        (_, _) => {
            return DecodeResult8::Uncorrectable;
        }
    }

    // Extract data bits
    let mut data = 0u8;

    for i in 0..4 {
        let bit = (encoded >> DATA_POSITIONS_MIN_1_8[i]) & 1;
        data |= bit << i;
    }

    if syndrome == 0 && global_parity == 0 {
        DecodeResult8::NoError { data }
    } else {
        DecodeResult8::Corrected {
            data,
            corrected_bit: if syndrome == 0 { GLOBAL_PARITY_POSITION_8 } else { syndrome },
        }
    }
}

#[derive(Debug)]
pub enum DecodeResult32 {
    /// No error detected.
    NoError {
        data: u32,
    },

    /// A single-bit error was detected and corrected.
    Corrected {
        data: u32,
        corrected_bit: u8,
    },

    /// An uncorrectable error was detected.
    Uncorrectable,
}

// Bitmasks for the parity bits
const PBIT1_MASK_32:  u32 = 0b0101_0110_1010_1010_1010_1101_0101_1011;
const PBIT2_MASK_32:  u32 = 0b1001_1011_0011_0011_0011_0110_0110_1101;
const PBIT4_MASK_32:  u32 = 0b1110_0011_1100_0011_1100_0111_1000_1110;
const PBIT8_MASK_32:  u32 = 0b0000_0011_1111_1100_0000_0111_1111_0000;
const PBIT16_MASK_32: u32 = 0b0000_0011_1111_1111_1111_1000_0000_0000;
const PBIT32_MASK_32: u32 = 0b1111_1100_0000_0000_0000_0000_0000_0000;

// const DATA_POSITIONS_32: [u8; 32] = [3, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 33, 34, 35, 36, 37, 38];
const DATA_POSITIONS_MIN_1_32: [u8; 32] = [2, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 32, 33, 34, 35, 36, 37];

const PARITY_POSITIONS_32: [u8; 6] = [1, 2, 4, 8, 16, 32];
const PARITY_POSITIONS_MIN_1_32: [u8; 6] = [0, 1, 3, 7, 15, 31];

const GLOBAL_PARITY_POSITION_32: u8 = 39;
const GLOBAL_PARITY_POSITION_MIN_1_32: u8 = 38;

pub fn encode32(mut data: u32) -> u64 {
    let bit1_cnt = (data & PBIT1_MASK_32).count_ones();
    let bit2_cnt = (data & PBIT2_MASK_32).count_ones();
    let bit4_cnt = (data & PBIT4_MASK_32).count_ones();
    let bit8_cnt = (data & PBIT8_MASK_32).count_ones();
    let bit16_cnt = (data & PBIT16_MASK_32).count_ones();
    let bit32_cnt = (data & PBIT32_MASK_32).count_ones();

    let pbit1 = bit1_cnt & 1;
    let pbit2 = bit2_cnt & 1;
    let pbit4 = bit4_cnt & 1;
    let pbit8 = bit8_cnt & 1;
    let pbit16 = bit16_cnt & 1;
    let pbit32 = bit32_cnt & 1;

    let pbits: [u32; 6] = [pbit1, pbit2, pbit4, pbit8, pbit16, pbit32];

    let mut encoded = 0u64;

    // Shift data bits to correct positions
    for i in 0..32 {
        let bit = data & 1;
        encoded |= (bit as u64) << DATA_POSITIONS_MIN_1_32[i];
        data >>= 1;
    }

    // Put parity bits in their place
    for i in 0..6 {
        encoded |= (pbits[i] as u64) << PARITY_POSITIONS_MIN_1_32[i];
    }

    // Global parity bit for 2 bit error detection
    let global_parity = (encoded.count_ones() & 1) as u64;
    encoded |= global_parity << GLOBAL_PARITY_POSITION_MIN_1_32;

    encoded
}

pub fn decode32(mut encoded: u64) -> DecodeResult32 {
    // Build syndrome
    let mut syndrome = 0u8;

    for i in 0..6 {
        let parity_pos = PARITY_POSITIONS_32[i];
        let mut parity = 0u32;

        // Check all 38 Hamming bits (exclude global parity at 39)
        for pos in 1..=38 {
            if pos & parity_pos != 0 {
                parity ^= ((encoded >> (pos - 1)) & 1) as u32;
            }
        }

        if parity != 0 {
            syndrome |= parity_pos;
        }
    }

    // Compute global parity
    let global_parity = (encoded.count_ones() & 1) as u8;

    match (syndrome, global_parity) {
        (0, 0) => {
            // No error
        }

        (0, 1) => {
            // Error in global parity bit only
            encoded ^= 1 << GLOBAL_PARITY_POSITION_MIN_1_32;
        }

        (s, 1) if s != 0 => {
            // Single-bit error at position s
            encoded ^= 1 << (s - 1);
        }

        (_, 0) => {
            // Double-bit error (detected but not correctable)
            return DecodeResult32::Uncorrectable;
        }

        // Thank you Rust compiler, very cool
        (_, _) => {
            return DecodeResult32::Uncorrectable;
        }
    }

    // Extract data bits
    let mut data = 0u32;

    for i in 0..32 {
        let bit = (encoded >> DATA_POSITIONS_MIN_1_32[i]) & 1;
        data |= (bit as u32) << i;
    }

    if syndrome == 0 && global_parity == 0 {
        DecodeResult32::NoError { data }
    } else {
        DecodeResult32::Corrected {
            data,
            corrected_bit: if syndrome == 0 { GLOBAL_PARITY_POSITION_32 } else { syndrome },
        }
    }
}

pub fn decode_f32_from_buf(buf: &[u8; 255], offset: usize) -> Option<f32> {
    let mut encoded: u64 = 0;
    for i in 0..5 {
        encoded |= (buf[offset + i] as u64) << (i * 8);
    }
    match decode32(encoded) {
        DecodeResult32::NoError { data } => Some(f32::from_bits(data)),
        DecodeResult32::Corrected { data, .. } => Some(f32::from_bits(data)),
        DecodeResult32::Uncorrectable => None,
    }
}

pub fn decode_u32_from_buf(buf: &[u8; 255], offset: usize) -> Option<u32> {
    let mut encoded: u64 = 0;
    for i in 0..5 {
        encoded |= (buf[offset + i] as u64) << (i * 8);
    }
    match decode32(encoded) {
        DecodeResult32::NoError { data } => Some(data),
        DecodeResult32::Corrected { data, .. } => Some(data),
        DecodeResult32::Uncorrectable => None,
    }
}


pub fn write_encoded_u32(buf: &mut [u8], offset: usize, value: u64) {
    for i in 0..5 {
        buf[offset + i] = (value >> (i * 8)) as u8;
    }
}

#[derive(Debug)]
pub enum DecodeResult16 {
    /// No error detected.
    NoError {
        data: u16,
    },

    /// A single-bit error was detected and corrected.
    Corrected {
        data: u16,
        corrected_bit: u8,
    },

    /// An uncorrectable error was detected.
    Uncorrectable,
}

// Hamming(21,16) + 1 global parity = SECDED over 16 data bits → 22 encoded bits
// Data bit i maps to Hamming position DATA_POSITIONS_MIN_1_16[i] + 1
// Parity bit positions (1-indexed): 1, 2, 4, 8, 16
// Global parity at position 22 (bit index 21)

const PBIT1_MASK_16:  u16 = 0b1010_1101_0101_1011; // data bits at Hamming positions where bit0 is set
const PBIT2_MASK_16:  u16 = 0b0011_0110_0110_1101; // data bits at Hamming positions where bit1 is set
const PBIT4_MASK_16:  u16 = 0b1100_0111_1000_1110; // data bits at Hamming positions where bit2 is set
const PBIT8_MASK_16:  u16 = 0b0000_0111_1111_0000; // data bits at Hamming positions where bit3 is set
const PBIT16_MASK_16: u16 = 0b1111_1000_0000_0000; // data bits at Hamming positions where bit4 is set

const DATA_POSITIONS_MIN_1_16: [u8; 16] = [2, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14, 16, 17, 18, 19, 20];

const PARITY_POSITIONS_16: [u8; 5] = [1, 2, 4, 8, 16];
const PARITY_POSITIONS_MIN_1_16: [u8; 5] = [0, 1, 3, 7, 15];

const GLOBAL_PARITY_POSITION_16: u8 = 22;
const GLOBAL_PARITY_POSITION_MIN_1_16: u8 = 21;

/// Encodes 16 data bits into a 22-bit Hamming(21,16)+parity codeword, returned as u32.
/// Use `write_encoded_u16` to write the result into a byte buffer (3 bytes).
pub fn encode16(mut data: u16) -> u32 {
    let pbit1  = ((data & PBIT1_MASK_16).count_ones() & 1) as u32;
    let pbit2  = ((data & PBIT2_MASK_16).count_ones() & 1) as u32;
    let pbit4  = ((data & PBIT4_MASK_16).count_ones() & 1) as u32;
    let pbit8  = ((data & PBIT8_MASK_16).count_ones() & 1) as u32;
    let pbit16 = ((data & PBIT16_MASK_16).count_ones() & 1) as u32;

    let pbits: [u32; 5] = [pbit1, pbit2, pbit4, pbit8, pbit16];

    let mut encoded = 0u32;

    for i in 0..16 {
        let bit = (data & 1) as u32;
        encoded |= bit << DATA_POSITIONS_MIN_1_16[i];
        data >>= 1;
    }

    for i in 0..5 {
        encoded |= pbits[i] << PARITY_POSITIONS_MIN_1_16[i];
    }

    let global_parity = (encoded.count_ones() & 1) as u32;
    encoded |= global_parity << GLOBAL_PARITY_POSITION_MIN_1_16;

    encoded
}

pub fn decode16(mut encoded: u32) -> DecodeResult16 {
    let mut syndrome = 0u8;

    for i in 0..5 {
        let parity_pos = PARITY_POSITIONS_16[i];
        let mut parity = 0u32;

        for pos in 1u8..=21 {
            if pos & parity_pos != 0 {
                parity ^= (encoded >> (pos - 1)) & 1;
            }
        }

        if parity != 0 {
            syndrome |= parity_pos;
        }
    }

    let global_parity = (encoded.count_ones() & 1) as u8;

    match (syndrome, global_parity) {
        (0, 0) => {}

        (0, 1) => {
            encoded ^= 1 << GLOBAL_PARITY_POSITION_MIN_1_16;
        }

        (s, 1) if s != 0 => {
            encoded ^= 1 << (s - 1);
        }

        (_, 0) => {
            return DecodeResult16::Uncorrectable;
        }

        (_, _) => {
            return DecodeResult16::Uncorrectable;
        }
    }

    let mut data = 0u16;

    for i in 0..16 {
        let bit = (encoded >> DATA_POSITIONS_MIN_1_16[i]) & 1;
        data |= (bit as u16) << i;
    }

    if syndrome == 0 && global_parity == 0 {
        DecodeResult16::NoError { data }
    } else {
        DecodeResult16::Corrected {
            data,
            corrected_bit: if syndrome == 0 { GLOBAL_PARITY_POSITION_16 } else { syndrome },
        }
    }
}

pub fn decode_u16_from_buf(buf: &[u8; 255], offset: usize) -> Option<u16> {
    let mut encoded: u32 = 0;
    for i in 0..3 {
        encoded |= (buf[offset + i] as u32) << (i * 8);
    }
    match decode16(encoded) {
        DecodeResult16::NoError { data } => Some(data),
        DecodeResult16::Corrected { data, .. } => Some(data),
        DecodeResult16::Uncorrectable => None,
    }
}

pub fn write_encoded_u16(buf: &mut [u8], offset: usize, value: u32) {
    for i in 0..3 {
        buf[offset + i] = (value >> (i * 8)) as u8;
    }
}
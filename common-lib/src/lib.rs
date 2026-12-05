#![no_std]

pub mod mode_fsm;
pub mod messaging;
pub mod encoding;

// Run these with an std target: cargo test --target x86_64-unknown-linux-gnu
#[cfg(test)]
mod tests {
    use crate::encoding::*;

    #[test]
    fn round_trip_basic_values_8() {
        let test_values = [
            0u8,
            1u8,
            0x0F,
            0x0A,
            0x05,
            0x0F,
            0x08,
        ];

        for &value in &test_values {
            let encoded = encode8(value);
            let decoded = decode8(encoded);

            match decoded {
                DecodeResult8::NoError { data } => {
                    assert_eq!(data, value);
                }
                _ => panic!("Unexpected decode result for clean data"),
            }
        }
    }

    #[test]
    fn corrects_all_single_bit_errors_8() {
        let test_values = [
            0u8,
            0x0B,
            0x08,
        ];

        for &value in &test_values {
            let encoded = encode8(value);

            for bit in 0..8 {
                let corrupted = encoded ^ (1u8 << bit);
                let result = decode8(corrupted);

                match result {
                    DecodeResult8::Corrected { data, .. } => {
                        assert_eq!(data, value);
                    }
                    _ => panic!("Failed to correct single-bit error at bit {}", bit),
                }
            }
        }
    }

    #[test]
    fn detects_double_bit_errors_8() {
        let value = 0x0B;

        let encoded = encode8(value);

        for i in 0..8 {
            for j in (i + 1)..8 {
                let corrupted = encoded ^ (1u8 << i) ^ (1u8 << j);
                let result = decode8(corrupted);

                match result {
                    DecodeResult8::Uncorrectable => {}
                    _ => panic!(
                        "Failed to detect double-bit error at bits {}, {}",
                        i, j
                    ),
                }
            }
        }
    }

    #[test]
    fn round_trip_basic_values_32() {
        let test_values = [
            0,
            1,
            u32::MAX,
            0xAAAAAAAA,
            0x55555555,
            0xDEADBEEF,
            0x12345678,
        ];

        for &value in &test_values {
            let encoded = encode32(value);
            let decoded = decode32(encoded);

            match decoded {
                DecodeResult32::NoError { data } => {
                    assert_eq!(data, value);
                }
                _ => panic!("Unexpected decode result for clean data"),
            }
        }
    }

    #[test]
    fn corrects_all_single_bit_errors_32() {
        let test_values = [
            0,
            0xDEADBEEF,
            0x12345678,
        ];

        for &value in &test_values {
            let encoded = encode32(value);

            for bit in 0..39 {
                let corrupted = encoded ^ (1u64 << bit);
                let result = decode32(corrupted);

                match result {
                    DecodeResult32::Corrected { data, .. } => {
                        assert_eq!(data, value);
                    }
                    _ => panic!("Failed to correct single-bit error at bit {}", bit),
                }
            }
        }
    }

    #[test]
    fn detects_double_bit_errors_32() {
        let value = 0xDEADBEEF;
        let encoded = encode32(value);

        for i in 0..39 {
            for j in (i + 1)..39 {
                let corrupted = encoded ^ (1u64 << i) ^ (1u64 << j);
                let result = decode32(corrupted);

                match result {
                    DecodeResult32::Uncorrectable => {}
                    _ => panic!(
                        "Failed to detect double-bit error at bits {}, {}",
                        i, j
                    ),
                }
            }
        }
    }

    #[test]
    fn round_trip_basic_values_16() {
        let test_values = [
            0u16,
            1u16,
            u16::MAX,
            0xAAAA,
            0x5555,
            0xDEAD,
            0x1234,
        ];

        for &value in &test_values {
            let encoded = encode16(value);
            let decoded = decode16(encoded);

            match decoded {
                DecodeResult16::NoError { data } => {
                    assert_eq!(data, value);
                }
                _ => panic!("Unexpected decode result for clean data"),
            }
        }
    }

    #[test]
    fn corrects_all_single_bit_errors_16() {
        let test_values = [
            0u16,
            0xDEAD,
            0x1234,
        ];

        for &value in &test_values {
            let encoded = encode16(value);

            for bit in 0..22 {
                let corrupted = encoded ^ (1u32 << bit);
                let result = decode16(corrupted);

                match result {
                    DecodeResult16::Corrected { data, .. } => {
                        assert_eq!(data, value);
                    }
                    _ => panic!("Failed to correct single-bit error at bit {}", bit),
                }
            }
        }
    }

    #[test]
    fn detects_double_bit_errors_16() {
        let value = 0xDEADu16;
        let encoded = encode16(value);

        for i in 0..22 {
            for j in (i + 1)..22 {
                let corrupted = encoded ^ (1u32 << i) ^ (1u32 << j);
                let result = decode16(corrupted);

                match result {
                    DecodeResult16::Uncorrectable => {}
                    _ => panic!(
                        "Failed to detect double-bit error at bits {}, {}",
                        i, j
                    ),
                }
            }
        }
    }
}

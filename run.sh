#!/usr/bin/env bash

# First arg = drone binary (passed by cargo)
DRONE="$1"

# Build dongle binary
cargo build -p dongle-board --release

DONGLE="target/thumbv6m-none-eabi/release/dongle"

# Run runner with both
cargo run --target x86_64-unknown-linux-gnu -p runner -- "$DRONE" "$DONGLE"
//! Command field positions, compiled from protocol.toml by build.rs.
//! Index parsed fields with these instead of counting positions by hand.
include!(concat!(env!("OUT_DIR"), "/protocol.rs"));

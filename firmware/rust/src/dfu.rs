//! Gate-off USB update protocol shared with the host-side firmware tests.
pub const ROM: u32 = 0x1fff0000;
pub const EXPIRY: u32 = 168_000_000; // fixed: an update token expires 2 s after DFU?, counted on the 84 MHz TIM5
const KEY: u32 = 0x58445231;
pub const TICKET: [u32; 2] = [KEY, !KEY];

pub fn valid_boot(reset_flags: u32, ticket: [u32; 2]) -> bool {
    // F405 RCC_CSR. Allow the pad flag accompanying SYSRESETREQ, reject
    // power, brownout, watchdog and low power resets.
    reset_flags & 0xfa00_0000 == 1 << 28 && ticket == TICKET
}
pub fn valid_vectors(stack: u32, entry: u32) -> bool {
    (0x2000_0001..=0x2002_0000).contains(&stack)
        && stack & 3 == 0
        && (ROM..ROM + 29 * 1024).contains(&entry)
        && entry & 1 == 1
}

fn hex<const N: usize>(mut v: u32) -> [u8; N] {
    let mut out = [0; N];
    for b in out.iter_mut().rev() {
        *b = b"0123456789ABCDEF"[(v & 15) as usize];
        v >>= 4;
    }
    out
}

/// Same 12 uppercase digits as the ST USB stack and F405 factory DFU.
pub fn serial(uid: [u8; 12]) -> [u8; 12] {
    let a = u32::from_le_bytes(uid[..4].try_into().unwrap());
    let b = u32::from_le_bytes(uid[4..8].try_into().unwrap());
    let c = u32::from_le_bytes(uid[8..].try_into().unwrap());
    let mut serial = [0; 12];
    serial[..8].copy_from_slice(&hex::<8>(a.wrapping_add(c)));
    serial[8..].copy_from_slice(&hex::<4>(b >> 16));
    serial
}

#[derive(Debug, PartialEq)]
pub enum Action {
    Profile,
    Ready([u8; 8]),
    Reset,
    Reject,
}

/// Each probe authorizes only the very next complete line on that connection.
/// TIM5 runs at 84 MHz. The token prevents stale commands, it is not a secret.
#[derive(Default)]
pub struct Session(Option<u32>);
impl Session {
    pub fn command(&mut self, line: &[u8], now: u32, off: bool) -> Action {
        let previous = self.0.take();
        let line = line.strip_suffix(b"\r").unwrap_or(line);
        if line == b"PROFILE" {
            return Action::Profile;
        }
        if !off {
            return Action::Reject;
        }
        if line == b"DFU?" {
            self.0 = Some(now);
            return Action::Ready(hex(now));
        }
        if let Some(start) = previous
            && now.wrapping_sub(start) < EXPIRY
            && line.strip_prefix(b"ENTER DFU ") == Some(&hex::<8>(start)[..])
        {
            return Action::Reset;
        }
        Action::Reject
    }
}

use xdrive_control::dfu::{Action, ROM, Session, TICKET, serial, valid_boot, valid_vectors};

#[test]
fn matches_st_serial_endianness_and_wrapping_sum() {
    let uid = [
        0xff, 0xff, 0xff, 0xff, 0x12, 0x34, 0xcd, 0xab, 0x10, 0, 0, 0,
    ];
    assert_eq!(serial(uid), *b"0000000FABCD");
}

#[test]
fn reset_needs_the_next_exact_line_and_a_live_gate_check() {
    let mut s = Session::default();
    let enter = b"ENTER DFU 000000AB";
    assert_eq!(s.command(enter, 172, true), Action::Reject);
    assert_eq!(s.command(b"DFU?", 171, false), Action::Reject);
    assert_eq!(s.command(enter, 172, true), Action::Reject);
    for invalid in [
        b"ENTER DFU".as_slice(),
        b"ENTER DFU 000000AC",
        b"ENTER DFU 000000AB ",
        b"enter dfu 000000AB",
        b"",
        b"RUN",
        b"ENTER DFU 000000AB\0",
    ] {
        assert_eq!(s.command(b"DFU?\r", 171, true), Action::Ready(*b"000000AB"));
        assert_eq!(s.command(invalid, 172, true), Action::Reject);
        assert_eq!(s.command(enter, 173, true), Action::Reject);
    }
    s.command(b"DFU?", 171, true);
    assert_eq!(s.command(enter, 172, false), Action::Reject);
    s.command(b"DFU?", 171, true);
    assert_eq!(s.command(b"PROFILE", 172, true), Action::Profile);
    assert_eq!(s.command(enter, 173, true), Action::Reject);
    s.command(b"DFU?", 171, true);
    assert_eq!(s.command(enter, 168_000_171, true), Action::Reject);
    s.command(b"DFU?", u32::MAX, true);
    assert_eq!(s.command(b"ENTER DFU FFFFFFFF\r", 100, true), Action::Reset);
    assert_eq!(s.command(b"ENTER DFU FFFFFFFF", 101, true), Action::Reject);
}

#[test]
fn cold_reset_or_partial_sram_request_cannot_jump() {
    const SOFTWARE: u32 = 1 << 28;
    assert!(valid_boot(SOFTWARE, TICKET));
    assert!(valid_boot(SOFTWARE | (1 << 26), TICKET));
    assert!(!valid_boot(0, TICKET));
    for flag in [25, 27, 29, 30, 31] {
        assert!(!valid_boot(1 << flag, TICKET));
        assert!(!valid_boot(SOFTWARE | (1 << flag), TICKET));
    }
    for ticket in [
        [0, 0],
        [TICKET[0], 0],
        [0, TICKET[1]],
        [TICKET[1], TICKET[0]],
    ] {
        assert!(!valid_boot(SOFTWARE, ticket));
    }
    assert!(valid_vectors(0x20020000, ROM + 0x101));
    for stack in [0x20000000, 0x20020004, 0x20000001] {
        assert!(!valid_vectors(stack, ROM + 1));
    }
    for entry in [ROM, ROM + 2, ROM - 1, ROM + 29 * 1024 + 1, 0x08000189] {
        assert!(!valid_vectors(0x20020000, entry));
    }
}

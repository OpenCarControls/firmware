//! AT command helpers: line classification, the replies the bring-up reads, and the
//! commands it sends. Pure logic, host-tested; the I/O lives in `channel.rs`.

use core::fmt::Write as _;
use heapless::String;

/// Longest AT command the driver builds (the PDP context with a long APN).
pub const MAX_COMMAND_LEN: usize = 160;

/// Longest response line kept; longer lines are truncated (the bring-up never needs more).
pub const MAX_LINE_LEN: usize = 128;

pub type Command = String<MAX_COMMAND_LEN>;

/// How a line the modem sent ends (or doesn't end) the command in progress.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Final {
    /// `OK`
    Ok,
    /// `CONNECT` (with or without a rate): the modem switched to data mode.
    Connect,
    /// `ERROR`, `+CME ERROR: …`, `+CMS ERROR: …`
    Error,
    /// `NO CARRIER`, `BUSY`, `NO ANSWER`, `NO DIALTONE`: a dial that failed.
    NoCarrier,
}

/// Classifies a response line: `Some` if it ends the command, `None` for an
/// information line (`+CEREG: …`) or an unsolicited one.
pub fn final_result(line: &str) -> Option<Final> {
    match line {
        "OK" => Some(Final::Ok),
        "ERROR" => Some(Final::Error),
        "NO CARRIER" | "BUSY" | "NO ANSWER" | "NO DIALTONE" => Some(Final::NoCarrier),
        _ if line == "CONNECT" || line.starts_with("CONNECT ") => Some(Final::Connect),
        _ if line.starts_with("+CME ERROR:") || line.starts_with("+CMS ERROR:") => {
            Some(Final::Error)
        }
        _ => None,
    }
}

/// The value part of an information line (`+CEREG: 0,1` with prefix `+CEREG` → `0,1`).
pub fn info_value<'a>(line: &'a str, prefix: &str) -> Option<&'a str> {
    line.strip_prefix(prefix)?
        .strip_prefix(':')
        .map(str::trim_start)
}

/// SIM state from `AT+CPIN?`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimState {
    Ready,
    /// The SIM wants its PIN.
    PinRequired,
    /// PUK or any other code: the driver can't unlock it.
    Locked,
}

pub fn parse_cpin(line: &str) -> Option<SimState> {
    let v = info_value(line, "+CPIN")?;
    Some(match v {
        "READY" => SimState::Ready,
        "SIM PIN" => SimState::PinRequired,
        _ => SimState::Locked,
    })
}

/// Network registration from `AT+CEREG?` (LTE) or `AT+CREG?`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Registration {
    NotSearching,
    Searching,
    Denied,
    Unknown,
    Home,
    Roaming,
}

impl Registration {
    pub fn is_registered(self) -> bool {
        matches!(self, Registration::Home | Registration::Roaming)
    }
}

/// Parses the reply to the read command (`+CEREG: <n>,<stat>[,…]`). The unsolicited
/// form (`+CEREG: <stat>[,…]`) is not read: the driver keeps them off (`<n>` = 0).
pub fn parse_registration(line: &str, prefix: &str) -> Option<Registration> {
    let mut fields = info_value(line, prefix)?.split(',');
    let _mode = fields.next()?;
    let stat: u8 = fields.next()?.trim().parse().ok()?;
    Some(match stat {
        0 => Registration::NotSearching,
        1 => Registration::Home,
        2 => Registration::Searching,
        3 => Registration::Denied,
        5 => Registration::Roaming,
        // 6/7 (SMS only) aren't a data registration; 4 and the rest are unknown.
        _ => Registration::Unknown,
    })
}

/// Signal quality from `AT+CSQ`: the RSSI in dBm, `None` when the modem doesn't know.
pub fn parse_csq_dbm(line: &str) -> Option<Option<i16>> {
    let rssi: u8 = info_value(line, "+CSQ")?
        .split(',')
        .next()?
        .trim()
        .parse()
        .ok()?;
    Some(match rssi {
        0..=31 => Some(-113 + 2 * i16::from(rssi)),
        _ => None,
    })
}

/// Days from 1970-01-01 to the date (proleptic Gregorian), for `year` >= 1970.
fn days_from_civil(year: i64, month: i64, day: i64) -> i64 {
    let y = if month <= 2 { year - 1 } else { year };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (month + 9) % 12;
    let doy = (153 * mp + 2) / 5 + day - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// The network's time from `AT+CCLK?` (`+CCLK: "yy/MM/dd,hh:mm:ss±zz"`, local time and
/// its offset from UTC in quarter hours), as a Unix time in ms. `None` if malformed. A
/// modem that never got the time from the network answers its default (2000, 1980 or
/// 2004, depending on the model): `core_interface::set_wall_clock` ignores those.
pub fn parse_cclk_unix_ms(line: &str) -> Option<u64> {
    let value = info_value(line, "+CCLK")?.trim().strip_prefix('"')?;
    let value = value.strip_suffix('"')?;
    let (date, time) = value.split_once(',')?;
    let mut date = date.split('/').map(|v| v.parse::<i64>().ok());
    let (year, month, day) = (date.next()??, date.next()??, date.next()??);
    if date.next().is_some() {
        return None;
    }
    // The zone: the last 3 characters, a sign and two digits.
    let split = time.len().checked_sub(3)?;
    let (clock, zone) = time.split_at(split);
    let zone_quarters: i64 = match zone.as_bytes().first()? {
        b'+' => zone[1..].parse().ok()?,
        b'-' => -zone[1..].parse::<i64>().ok()?,
        _ => return None,
    };
    let mut clock = clock.split(':').map(|v| v.parse::<i64>().ok());
    let (hour, minute, second) = (clock.next()??, clock.next()??, clock.next()??);
    if clock.next().is_some()
        || !(1..=12).contains(&month)
        || !(1..=31).contains(&day)
        || hour > 23
        || minute > 59
        || second > 60
        || !(0..=99).contains(&year)
    {
        return None;
    }
    let local_s =
        days_from_civil(2000 + year, month, day) * 86_400 + hour * 3_600 + minute * 60 + second;
    let utc_s = local_s - zone_quarters * 15 * 60;
    u64::try_from(utc_s).ok().map(|s| s * 1_000)
}

/// Reads the network's time from the modem.
pub const READ_CLOCK: &str = "AT+CCLK?";
/// Lets the modem set its clock from the network's time (NITZ). Not every modem has it.
pub const NETWORK_TIME_UPDATE: &str = "AT+CTZU=1";

/// Why a configured value can't go into an AT command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandError {
    /// It holds a `"`, a control character or non-ASCII text, which can't be quoted.
    Unquotable,
    TooLong,
}

fn push_quoted(cmd: &mut Command, value: &str) -> Result<(), CommandError> {
    if !value
        .bytes()
        .all(|b| (0x20..0x7f).contains(&b) && b != b'"')
    {
        return Err(CommandError::Unquotable);
    }
    write!(cmd, "\"{value}\"").map_err(|_| CommandError::TooLong)
}

/// `AT+CGDCONT=<cid>,"IP","<apn>"`: the PDP context the dial (`ATD*99#`) uses.
pub fn pdp_context(cid: u8, apn: &str) -> Result<Command, CommandError> {
    let mut cmd = Command::new();
    write!(cmd, "AT+CGDCONT={cid},\"IP\",").map_err(|_| CommandError::TooLong)?;
    push_quoted(&mut cmd, apn)?;
    Ok(cmd)
}

/// `AT+CPIN="<pin>"`. The PIN must be 4 to 8 digits.
pub fn enter_pin(pin: &str) -> Result<Command, CommandError> {
    if !(4..=8).contains(&pin.len()) || !pin.bytes().all(|b| b.is_ascii_digit()) {
        return Err(CommandError::Unquotable);
    }
    let mut cmd = Command::new();
    cmd.push_str("AT+CPIN=")
        .map_err(|_| CommandError::TooLong)?;
    push_quoted(&mut cmd, pin)?;
    Ok(cmd)
}

/// Dials the packet data context: the modem answers `CONNECT` and switches to PPP.
pub const DIAL_PPP: &str = "ATD*99#";

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn final_results() {
        assert_eq!(final_result("OK"), Some(Final::Ok));
        assert_eq!(final_result("ERROR"), Some(Final::Error));
        assert_eq!(final_result("+CME ERROR: 10"), Some(Final::Error));
        assert_eq!(
            final_result("+CME ERROR: SIM not inserted"),
            Some(Final::Error)
        );
        assert_eq!(final_result("CONNECT"), Some(Final::Connect));
        assert_eq!(final_result("CONNECT 115200"), Some(Final::Connect));
        assert_eq!(final_result("NO CARRIER"), Some(Final::NoCarrier));
        assert_eq!(final_result("BUSY"), Some(Final::NoCarrier));
        assert_eq!(final_result("+CEREG: 0,1"), None);
        assert_eq!(final_result("RDY"), None);
        assert_eq!(final_result("CONNECTED"), None);
        assert_eq!(final_result("OKAY"), None);
    }

    #[test]
    fn network_time() {
        // 2026-01-01T00:00:00Z, given in UTC and in UTC+2 (8 quarter hours).
        assert_eq!(
            parse_cclk_unix_ms("+CCLK: \"26/01/01,00:00:00+00\""),
            Some(1_767_225_600_000)
        );
        assert_eq!(
            parse_cclk_unix_ms("+CCLK: \"26/01/01,02:00:00+08\""),
            Some(1_767_225_600_000)
        );
        // UTC-5 (Montréal in winter): the evening before, local time.
        assert_eq!(
            parse_cclk_unix_ms("+CCLK: \"25/12/31,19:00:00-20\""),
            Some(1_767_225_600_000)
        );
        // A leap day.
        assert_eq!(
            parse_cclk_unix_ms("+CCLK: \"28/02/29,12:00:00+00\""),
            Some(1_835_438_400_000)
        );
        // The modem's default, before the network gave it the time: parsed, then refused
        // by the wall clock.
        assert_eq!(
            parse_cclk_unix_ms("+CCLK: \"00/01/01,00:00:00+00\""),
            Some(946_684_800_000)
        );
        assert_eq!(parse_cclk_unix_ms("+CCLK: 26/01/01,00:00:00+00"), None);
        assert_eq!(parse_cclk_unix_ms("+CCLK: \"26/13/01,00:00:00+00\""), None);
        assert_eq!(parse_cclk_unix_ms("+CCLK: \"26/01/01,00:00+00\""), None);
        assert_eq!(parse_cclk_unix_ms("+CSQ: 20,99"), None);
    }

    #[test]
    fn info_values() {
        assert_eq!(info_value("+CSQ: 20,99", "+CSQ"), Some("20,99"));
        assert_eq!(info_value("+CSQ:20,99", "+CSQ"), Some("20,99"));
        assert_eq!(info_value("+CSQX: 1", "+CSQ"), None);
        assert_eq!(info_value("OK", "+CSQ"), None);
    }

    #[test]
    fn sim_states() {
        assert_eq!(parse_cpin("+CPIN: READY"), Some(SimState::Ready));
        assert_eq!(parse_cpin("+CPIN: SIM PIN"), Some(SimState::PinRequired));
        assert_eq!(parse_cpin("+CPIN: SIM PUK"), Some(SimState::Locked));
        assert_eq!(parse_cpin("+CEREG: 0,1"), None);
    }

    #[test]
    fn registration() {
        let p = |l| parse_registration(l, "+CEREG");
        assert_eq!(p("+CEREG: 0,1"), Some(Registration::Home));
        assert_eq!(p("+CEREG: 0,5"), Some(Registration::Roaming));
        assert_eq!(
            p("+CEREG: 2,1,\"1A2B\",\"01A2B3C4\",7"),
            Some(Registration::Home)
        );
        assert_eq!(p("+CEREG: 0,2"), Some(Registration::Searching));
        assert_eq!(p("+CEREG: 0,3"), Some(Registration::Denied));
        assert_eq!(p("+CEREG: 0,0"), Some(Registration::NotSearching));
        assert_eq!(p("+CEREG: 0,6"), Some(Registration::Unknown));
        assert_eq!(p("+CEREG: 0"), None);
        assert_eq!(p("+CREG: 0,1"), None);
        assert!(Registration::Roaming.is_registered());
        assert!(!Registration::Searching.is_registered());
    }

    #[test]
    fn signal_quality() {
        assert_eq!(parse_csq_dbm("+CSQ: 0,99"), Some(Some(-113)));
        assert_eq!(parse_csq_dbm("+CSQ: 20,99"), Some(Some(-73)));
        assert_eq!(parse_csq_dbm("+CSQ: 31,0"), Some(Some(-51)));
        assert_eq!(parse_csq_dbm("+CSQ: 99,99"), Some(None));
        assert_eq!(parse_csq_dbm("+CSQ: x,99"), None);
    }

    #[test]
    fn pdp_context_command() {
        assert_eq!(
            pdp_context(1, "internet.example").unwrap().as_str(),
            "AT+CGDCONT=1,\"IP\",\"internet.example\""
        );
        assert_eq!(
            pdp_context(1, "").unwrap().as_str(),
            "AT+CGDCONT=1,\"IP\",\"\""
        );
        assert_eq!(pdp_context(1, "bad\"apn"), Err(CommandError::Unquotable));
        assert_eq!(pdp_context(1, "bad\rapn"), Err(CommandError::Unquotable));
        assert_eq!(pdp_context(1, "é"), Err(CommandError::Unquotable));
        let long = "a".repeat(MAX_COMMAND_LEN);
        assert_eq!(pdp_context(1, &long), Err(CommandError::TooLong));
    }

    #[test]
    fn pin_command() {
        assert_eq!(enter_pin("1234").unwrap().as_str(), "AT+CPIN=\"1234\"");
        assert_eq!(
            enter_pin("12345678").unwrap().as_str(),
            "AT+CPIN=\"12345678\""
        );
        assert!(enter_pin("123").is_err());
        assert!(enter_pin("123456789").is_err());
        assert!(enter_pin("12a4").is_err());
    }
}

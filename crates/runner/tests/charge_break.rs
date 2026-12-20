//! The `[server.charge_break]` section: what is taken and what is refused.

use botsim::scenario::Scenario;

/// A scenario with the given lines in its `[site]` section and `section` as
/// `[server.charge_break]`.
fn parse(site: &str, section: &str) -> Result<Scenario, String> {
    let text = format!(
        "version = 1\n\
         [run]\nname = \"b\"\nseed = 1\nduration = 10.0\n\
         start_time = 2026-11-20T00:00:00Z\n\
         [sim]\ntime_step = 0.1\n\
         [site]\nlif = \"m1.lif.json\"\n{site}\n\
         [server.charge_break]\n{section}\n\
         [[robot]]\nmanufacturer = \"ACME\"\nserial_prefix = \"R\"\n\
         factsheet = \"r.json\"\nstart_nodes = [\"N1\"]\naction_time = 2.0\n"
    );
    Scenario::from_toml(&text).map_err(|e| e.to_string())
}

const CHARGERS: &str = "charger_power_w = 1000.0";

#[test]
fn hours_and_limit_are_read() {
    let s = parse(CHARGERS, "from = \"12:00\"\nto = \"14:30\"\nbelow = 70.0");
    let hours = s.and_then(|s| s.charge_break().map_err(|e| e.to_string()));
    assert_eq!(hours, Ok(Some((43_200_000, 52_200_000, 70.0))));
}

#[test]
fn what_would_do_nothing_or_cannot_be_read_is_refused() {
    for (top, section, part) in [
        (
            "",
            "from = \"12:00\"\nto = \"14:00\"\nbelow = 70.0",
            "charger_power_w",
        ),
        (
            CHARGERS,
            "from = \"12\"\nto = \"14:00\"\nbelow = 70.0",
            "HH:MM",
        ),
        (
            CHARGERS,
            "from = \"12:00\"\nto = \"24:00\"\nbelow = 70.0",
            "HH:MM",
        ),
        (
            CHARGERS,
            "from = \"14:00\"\nto = \"12:00\"\nbelow = 70.0",
            "before",
        ),
        (
            CHARGERS,
            "from = \"12:00\"\nto = \"14:00\"\nbelow = 25.0",
            "charge_low",
        ),
        (
            CHARGERS,
            "from = \"12:00\"\nto = \"14:00\"\nbelow = 90.0",
            "at most 80",
        ),
    ] {
        let error = parse(top, section).err().unwrap_or_default();
        assert!(error.contains(part), "{section}: {error}");
    }
}

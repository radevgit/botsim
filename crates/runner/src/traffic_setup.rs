//! `policy = "traffic"`: the traffic rules of the fleet server
//! ([`botsim_server::traffic_policy`]) for a scenario. The server knows no scenario
//! file: the layout, the factsheets and what the conflict map counts are read here
//! and given to it, or written into a recording of its inputs
//! ([`botsim_replay`]).

use std::path::Path;

use botsim_replay::Rules;
use botsim_server::traffic_policy::{Claims, TrafficAdapter};
use botsim_space::{MapOptions, TypeRef};

use crate::scenario::Scenario;

/// How far ahead the module takes routes for a scenario.
fn claims(scenario: &Scenario) -> Result<Claims, String> {
    let server = &scenario.server;
    if server.claim_whole_stretches && server.claim_horizon.is_none() {
        return Err("claim_whole_stretches needs a claim horizon (claim_horizon)".into());
    }
    Ok(Claims {
        horizon: server.claim_horizon,
        whole_stretches: server.claim_whole_stretches,
    })
}

/// What the module's conflict map counts for a scenario.
fn map_options(scenario: &Scenario) -> MapOptions {
    MapOptions {
        clearance: scenario.server.conflict_clearance,
        protective_field: scenario.sim.safety_stop,
        ..MapOptions::default()
    }
}

/// A file of the scenario read from `scenario_file`, as text.
fn read(scenario_file: &Path, path: &Path) -> Result<String, String> {
    let base = scenario_file.parent().unwrap_or(Path::new("."));
    let path = base.join(path);
    std::fs::read_to_string(&path).map_err(|e| format!("cannot read {}: {e}", path.display()))
}

/// The text of the layout file of a scenario read from `scenario_file`.
pub fn layout_text(scenario: &Scenario, scenario_file: &Path) -> Result<String, String> {
    read(scenario_file, &scenario.site.lif)
}

/// What the traffic adapter of a scenario is made from.
type Inputs = (vdma_lif::Lif, Vec<TypeRef>, MapOptions);

/// Reads the layout (`text`) and the factsheets of the scenario.
fn inputs(scenario: &Scenario, scenario_file: &Path, text: &str) -> Result<Inputs, String> {
    let lif: vdma_lif::Lif =
        serde_json::from_str(text).map_err(|e| format!("{}: {e}", scenario.site.lif.display()))?;
    let mut types: Vec<TypeRef> = Vec::new();
    for group in &scenario.robots {
        let file = group.factsheet.display();
        let factsheet: vda5050::factsheet::Factsheet =
            serde_json::from_str(&read(scenario_file, &group.factsheet)?)
                .map_err(|e| format!("{file}: {e}"))?;
        types.push(TypeRef::from_factsheet(&factsheet).map_err(|e| format!("{file}: {e}"))?);
    }
    Ok((lif, types, map_options(scenario)))
}

/// The adapter for a scenario read from `scenario_file`: reads its layout and
/// factsheets again.
pub fn adapter(scenario: &Scenario, scenario_file: &Path) -> Result<TrafficAdapter, String> {
    let claims = claims(scenario)?;
    let text = layout_text(scenario, scenario_file)?;
    let (lif, types, options) = inputs(scenario, scenario_file, &text)?;
    Ok(TrafficAdapter::new(&lif, &types, &options)?.with_claims(claims))
}

/// The same as data, for a recording: the traffic rules the adapter is made from,
/// with the layout as `text` ([`layout_text`]).
pub fn rules(scenario: &Scenario, scenario_file: &Path, text: &str) -> Result<Rules, String> {
    let claims = claims(scenario)?;
    let (_, types, options) = inputs(scenario, scenario_file, text)?;
    Ok(Rules::Traffic {
        types,
        options,
        claims,
    })
}

#[cfg(test)]
mod tests {
    use std::num::NonZeroUsize;

    use super::*;
    use crate::scenario::Policy;

    /// `m1_short.toml` without its claim horizon: no limit.
    fn without_horizon() -> String {
        include_str!("../../../scenarios/m1/m1_short.toml")
            .lines()
            .filter(|line| !line.starts_with("claim_horizon"))
            .map(|line| format!("{line}\n"))
            .collect()
    }

    #[test]
    fn the_example_scenarios_say_a_horizon_of_3_and_the_baseline_rules() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios");
        let mut read = 0;
        // one folder per layout; the clinic, the MQTT runs and warehouse 9 are not
        // among these examples
        let others = ["clinic", "mqtt", "warehouse9"];
        let files = std::fs::read_dir(dir)
            .expect("scenarios")
            .map(|folder| folder.expect("entry").path())
            .filter(|folder| !others.iter().any(|o| folder.ends_with(o)))
            .flat_map(|folder| std::fs::read_dir(folder).expect("a layout's folder"));
        for entry in files {
            let path = entry.expect("entry").path();
            if path.extension().is_none_or(|e| e != "toml") {
                continue;
            }
            let scenario = Scenario::load(&path).expect("scenario");
            let said = Claims {
                horizon: NonZeroUsize::new(3),
                whole_stretches: false,
            };
            assert_eq!(claims(&scenario), Ok(said), "{}", path.display());
            // warehouse6 is the release's final warehouse: the traffic rules, the rest the baseline
            let want = if path.ends_with("warehouse6.toml") {
                Policy::Traffic
            } else {
                Policy::Baseline
            };
            assert_eq!(scenario.server.policy, want, "{}", path.display());
            read += 1;
        }
        assert_eq!(read, 13);
    }

    #[test]
    fn the_claims_are_those_of_the_scenario_and_whole_stretches_need_a_horizon() {
        let mut scenario = Scenario::from_toml(&without_horizon()).expect("scenario");
        assert_eq!(claims(&scenario), Ok(Claims::default()), "off by default");
        scenario.server.claim_whole_stretches = true;
        assert!(claims(&scenario).unwrap_err().contains("claim_horizon"));
        scenario.server.claim_horizon = NonZeroUsize::new(5);
        let both = Claims {
            horizon: NonZeroUsize::new(5),
            whole_stretches: true,
        };
        assert_eq!(claims(&scenario), Ok(both));
    }

    #[test]
    fn a_horizon_is_at_least_one_node() {
        let text = without_horizon();
        let with = |line: &str| {
            Scenario::from_toml(&text.replace("[server]\n", &format!("[server]\n{line}\n")))
        };
        let scenario = with("claim_horizon = 1\nclaim_whole_stretches = true").expect("scenario");
        assert_eq!(scenario.server.claim_horizon, NonZeroUsize::new(1));
        assert!(scenario.server.claim_whole_stretches);
        for bad in [
            "claim_horizon = 0",
            "claim_horizon = -1",
            "claim_horizon = 2.5",
        ] {
            assert!(with(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn the_map_counts_the_protective_field_only_with_the_safety_stop() {
        let text = include_str!("../../../scenarios/m1/m1_short.toml");
        let mut scenario = Scenario::from_toml(text).expect("scenario");
        assert!(
            scenario.sim.safety_stop,
            "on unless a scenario says otherwise"
        );
        for safety_stop in [true, false] {
            scenario.sim.safety_stop = safety_stop;
            let options = map_options(&scenario);
            assert_eq!(options.protective_field, safety_stop);
            assert_eq!(options.clearance, scenario.server.conflict_clearance);
        }
    }
}

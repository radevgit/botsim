//! A1: the scenario's `[[area]]` sections are read and checked when the world is built. A
//! bad one is an error that names the area, and nothing is loaded; a scenario without the
//! section has no areas.

use std::fs;
use std::path::{Path, PathBuf};

use botsim_model::area::Area;
use botsim_scenario::Scenario;

fn scenarios() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios")
}

/// The corridor scenario with `areas` appended, in a file of its own (its layout and
/// factsheet are the shipped ones, by their full paths).
fn scenario_with(name: &str, areas: &str) -> PathBuf {
    let dir = scenarios();
    let base = fs::read_to_string(dir.join("corridor_deadlock.toml")).unwrap();
    let lif = dir.join("corridor.lif.json");
    let factsheet = dir.join("diff_robot.factsheet.json");
    let text =
        base.replace(
            "lif = \"corridor.lif.json\"",
            &format!("lif = \"{}\"", lif.display()),
        )
        .replace(
            "factsheet = \"diff_robot.factsheet.json\"",
            &format!("factsheet = \"{}\"", factsheet.display()),
        ) + areas;
    let path = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("route_areas")
        .join(name);
    fs::create_dir_all(path.parent().unwrap()).unwrap();
    fs::write(&path, text).unwrap();
    path
}

/// The areas of the scenario with `areas` appended, or the error the scenario gives.
fn areas_of(name: &str, areas: &str) -> Result<Vec<Area>, String> {
    let path = scenario_with(name, areas);
    let scenario = Scenario::load(&path).map_err(|e| e.to_string())?;
    let world = scenario
        .build_world(path.parent().unwrap())
        .map_err(|e| e.to_string())?;
    Ok(world.route_areas().to_vec())
}

#[test]
fn a_scenario_without_the_section_has_no_areas() {
    assert_eq!(areas_of("none.toml", ""), Ok(Vec::new()));
}

#[test]
fn an_area_is_read_with_its_nodes_and_its_factor() {
    let areas = areas_of(
        "good.toml",
        "\n[[area]]\nname = \"charging\"\nnodes = [\"B\"]\nfactor = 3.0\n",
    )
    .unwrap();
    assert_eq!(areas.len(), 1);
    assert_eq!(areas[0].factor, 3.0);
    assert_eq!(areas[0].nodes.len(), 1);
}

#[test]
fn the_factor_is_1_when_it_is_not_given() {
    let areas = areas_of(
        "default.toml",
        "\n[[area]]\nname = \"x\"\nnodes = [\"B\"]\n",
    )
    .unwrap();
    assert_eq!(areas[0].factor, 1.0);
}

#[test]
fn a_node_the_layout_does_not_have_is_an_error_that_names_the_area() {
    let e = areas_of(
        "node.toml",
        "\n[[area]]\nname = \"charging\"\nnodes = [\"Z\"]\nfactor = 2.0\n",
    )
    .unwrap_err();
    assert!(e.contains("area 'charging'"), "{e}");
    assert!(e.contains("no node 'Z'"), "{e}");
}

#[test]
fn a_factor_below_1_is_an_error() {
    let e = areas_of(
        "low.toml",
        "\n[[area]]\nname = \"x\"\nnodes = [\"B\"]\nfactor = 0.5\n",
    )
    .unwrap_err();
    assert!(e.contains("factor must be 1.0 or more, not 0.5"), "{e}");
}

#[test]
fn a_factor_that_is_not_a_number_is_an_error() {
    let e = areas_of(
        "nan.toml",
        "\n[[area]]\nname = \"x\"\nnodes = [\"B\"]\nfactor = nan\n",
    )
    .unwrap_err();
    assert!(e.contains("factor must be 1.0 or more"), "{e}");
}

#[test]
fn an_area_without_nodes_is_an_error() {
    let e = areas_of("empty.toml", "\n[[area]]\nname = \"x\"\nnodes = []\n").unwrap_err();
    assert!(e.contains("area 'x'") && e.contains("no nodes"), "{e}");
}

#[test]
fn an_unknown_key_in_an_area_is_an_error() {
    let e = areas_of(
        "key.toml",
        "\n[[area]]\nname = \"x\"\nnodes = [\"B\"]\nfactr = 2.0\n",
    )
    .unwrap_err();
    assert!(e.contains("factr"), "{e}");
}

#[test]
fn a_kept_clear_area_is_read_with_its_waiting_places() {
    let areas = areas_of(
        "keep.toml",
        "\n[[area]]\nname = \"dock\"\nnodes = [\"B\"]\nkeep_clear = true\nwait_nodes = [\"A\"]\n",
    )
    .unwrap();
    assert!(areas[0].keep_clear);
    assert_eq!(areas[0].wait_nodes.len(), 1);
    assert_eq!(areas[0].factor, 1.0);
}

#[test]
fn a_kept_clear_area_without_waiting_places_gets_the_default_ones() {
    let areas = areas_of(
        "keep_default.toml",
        "\n[[area]]\nname = \"dock\"\nnodes = [\"B\"]\nkeep_clear = true\n",
    )
    .unwrap();
    assert!(areas[0].keep_clear);
    assert!(areas[0].wait_nodes.is_empty());
}

#[test]
fn a_waiting_place_without_keep_clear_is_an_error_that_names_the_area() {
    let e = areas_of(
        "wait_only.toml",
        "\n[[area]]\nname = \"x\"\nnodes = [\"B\"]\nwait_nodes = [\"A\"]\n",
    )
    .unwrap_err();
    assert!(e.contains("area 'x'") && e.contains("keep_clear"), "{e}");
}

#[test]
fn a_waiting_place_the_layout_does_not_have_is_an_error_that_names_the_area() {
    let e = areas_of(
        "wait_node.toml",
        "\n[[area]]\nname = \"dock\"\nnodes = [\"B\"]\nkeep_clear = true\nwait_nodes = [\"Z\"]\n",
    )
    .unwrap_err();
    assert!(
        e.contains("area 'dock'") && e.contains("no node 'Z'"),
        "{e}"
    );
}

#[test]
fn a_waiting_place_inside_a_kept_clear_area_is_an_error() {
    let e = areas_of(
        "wait_inside.toml",
        "\n[[area]]\nname = \"dock\"\nnodes = [\"B\"]\nkeep_clear = true\nwait_nodes = [\"B\"]\n",
    )
    .unwrap_err();
    assert!(
        e.contains("area 'dock'") && e.contains("inside the kept-clear area 'dock'"),
        "{e}"
    );
}

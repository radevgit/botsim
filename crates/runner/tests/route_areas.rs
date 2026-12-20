//! A1: the scenario's `[[area]]` sections are read and checked when the world is built. A
//! bad one is an error that names the area, and nothing is loaded; a scenario without the
//! section has no areas. An area is a shape (A12): its nodes are the ones inside its
//! polygons.

use std::fs;
use std::path::{Path, PathBuf};

use botsim::BuildWorld;
use botsim_model::area::Area;
use botsim_scenario::Scenario;

fn scenarios() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios")
}

/// The corridor scenario with `areas` appended, in a file of its own (its layout and
/// factsheet are the shipped ones, by their full paths).
fn scenario_with(name: &str, areas: &str) -> PathBuf {
    let dir = scenarios();
    let base = fs::read_to_string(dir.join("corridor/corridor_deadlock.toml")).unwrap();
    let lif = dir.join("corridor/corridor.lif.json");
    let factsheet = dir.join("robots/diff_robot.factsheet.json");
    let text =
        base.replace(
            "lif = \"corridor.lif.json\"",
            &format!("lif = \"{}\"", lif.display()),
        )
        .replace(
            "factsheet = \"../robots/diff_robot.factsheet.json\"",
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

/// A square polygon round node B (10, 0) of the corridor: it holds B only (A is at 0 and C
/// at 20).
const AROUND_B: &str = "polygons = [[[9.0, -1.0], [11.0, -1.0], [11.0, 1.0], [9.0, 1.0]]]";

#[test]
fn a_scenario_without_the_section_has_no_areas() {
    assert_eq!(areas_of("none.toml", ""), Ok(Vec::new()));
}

#[test]
fn an_area_is_read_with_its_nodes_and_its_factor() {
    let areas = areas_of(
        "good.toml",
        &format!("\n[[area]]\nname = \"charging\"\n{AROUND_B}\nfactor = 3.0\n"),
    )
    .unwrap();
    assert_eq!(areas.len(), 1);
    assert_eq!(areas[0].factor, 3.0);
    assert_eq!(areas[0].nodes.len(), 1);
    assert_eq!(areas[0].polygons.len(), 1);
}

#[test]
fn the_factor_is_1_when_it_is_not_given() {
    let areas = areas_of(
        "default.toml",
        &format!("\n[[area]]\nname = \"x\"\n{AROUND_B}\n"),
    )
    .unwrap();
    assert_eq!(areas[0].factor, 1.0);
}

#[test]
fn a_nodes_key_is_an_error_that_says_areas_are_polygons() {
    let e = areas_of(
        "nodes_key.toml",
        "\n[[area]]\nname = \"charging\"\nnodes = [\"B\"]\n",
    )
    .unwrap_err();
    assert!(e.contains("area 'charging'"), "{e}");
    assert!(e.contains("areas are polygons now"), "{e}");
}

#[test]
fn a_bad_polygon_is_an_error_that_names_the_area_and_the_polygon() {
    let e = areas_of(
        "bad_polygon.toml",
        "\n[[area]]\nname = \"x\"\npolygons = [[[0.0, 0.0], [1.0, 0.0]]]\n",
    )
    .unwrap_err();
    assert!(e.contains("area 'x'"), "{e}");
    assert!(e.contains("polygon 1"), "{e}");
}

#[test]
fn an_area_without_polygons_is_an_error() {
    let e = areas_of("empty.toml", "\n[[area]]\nname = \"x\"\npolygons = []\n").unwrap_err();
    assert!(e.contains("area 'x'") && e.contains("no polygons"), "{e}");
}

#[test]
fn an_area_with_no_node_inside_is_read_with_no_nodes() {
    // far from the corridor: loads, with no nodes (a warning goes to stderr)
    let areas = areas_of(
        "far.toml",
        "\n[[area]]\nname = \"far\"\npolygons = [[[100.0, 100.0], [101.0, 100.0], [101.0, 101.0]]]\n",
    )
    .unwrap();
    assert!(areas[0].nodes.is_empty());
}

#[test]
fn a_factor_below_1_is_an_error() {
    let e = areas_of(
        "low.toml",
        &format!("\n[[area]]\nname = \"x\"\n{AROUND_B}\nfactor = 0.5\n"),
    )
    .unwrap_err();
    assert!(e.contains("factor must be 1.0 or more, not 0.5"), "{e}");
}

#[test]
fn a_factor_that_is_not_a_number_is_an_error() {
    let e = areas_of(
        "nan.toml",
        &format!("\n[[area]]\nname = \"x\"\n{AROUND_B}\nfactor = nan\n"),
    )
    .unwrap_err();
    assert!(e.contains("factor must be 1.0 or more"), "{e}");
}

#[test]
fn an_unknown_key_in_an_area_is_an_error() {
    let e = areas_of(
        "key.toml",
        &format!("\n[[area]]\nname = \"x\"\n{AROUND_B}\nfactr = 2.0\n"),
    )
    .unwrap_err();
    assert!(e.contains("factr"), "{e}");
}

#[test]
fn a_kept_clear_area_is_read_with_its_waiting_places() {
    let areas = areas_of(
        "keep.toml",
        &format!(
            "\n[[area]]\nname = \"dock\"\n{AROUND_B}\nkeep_clear = true\nwait_nodes = [\"A\"]\n"
        ),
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
        &format!("\n[[area]]\nname = \"dock\"\n{AROUND_B}\nkeep_clear = true\n"),
    )
    .unwrap();
    assert!(areas[0].keep_clear);
    assert!(areas[0].wait_nodes.is_empty());
}

#[test]
fn a_waiting_place_without_keep_clear_is_an_error_that_names_the_area() {
    let e = areas_of(
        "wait_only.toml",
        &format!("\n[[area]]\nname = \"x\"\n{AROUND_B}\nwait_nodes = [\"A\"]\n"),
    )
    .unwrap_err();
    assert!(e.contains("area 'x'") && e.contains("keep_clear"), "{e}");
}

#[test]
fn a_waiting_place_the_layout_does_not_have_is_an_error_that_names_the_area() {
    let e = areas_of(
        "wait_node.toml",
        &format!(
            "\n[[area]]\nname = \"dock\"\n{AROUND_B}\nkeep_clear = true\nwait_nodes = [\"Z\"]\n"
        ),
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
        &format!(
            "\n[[area]]\nname = \"dock\"\n{AROUND_B}\nkeep_clear = true\nwait_nodes = [\"B\"]\n"
        ),
    )
    .unwrap_err();
    assert!(
        e.contains("area 'dock'") && e.contains("inside the kept-clear area 'dock'"),
        "{e}"
    );
}

#[test]
fn a_waiting_section_makes_every_other_node_kept_clear() {
    // the corridor is A, B, C: A is the waiting place, so B and C are kept clear
    let areas = areas_of("fleet.toml", "\n[waiting]\nnodes = [\"A\"]\n").unwrap();
    assert_eq!(areas.len(), 1);
    assert!(areas[0].keep_clear);
    assert_eq!(areas[0].factor, 1.0);
    assert_eq!(areas[0].nodes.len(), 2);
    assert!(!areas[0].contains(0));
    assert_eq!(areas[0].wait_nodes.len(), 1);
}

#[test]
fn a_waiting_section_leaves_out_the_nodes_of_a_kept_clear_area() {
    // the dock is B with C as its waiting place: nothing is left for the fleet rule
    let areas = areas_of(
        "fleet_dock.toml",
        &format!(
            "\n[[area]]\nname = \"dock\"\n{AROUND_B}\nkeep_clear = true\nwait_nodes = [\"C\"]\n\n[waiting]\nnodes = [\"A\"]\n"
        ),
    )
    .unwrap();
    assert_eq!(areas.len(), 2);
    assert!(areas[1].nodes.is_empty());
}

#[test]
fn a_waiting_section_needs_nodes_and_known_ones() {
    let e = areas_of("fleet_none.toml", "\n[waiting]\nnodes = []\n").unwrap_err();
    assert!(e.contains("[waiting]") && e.contains("no nodes"), "{e}");
    let e = areas_of("fleet_z.toml", "\n[waiting]\nnodes = [\"Z\"]\n").unwrap_err();
    assert!(e.contains("[waiting]") && e.contains("no node 'Z'"), "{e}");
}

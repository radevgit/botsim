use botsim_model::zones::{enters, enters_path, touches};

#[test]
fn a_path_touches_a_zone_by_a_point_inside_or_on_the_border_or_a_crossing() {
    let sq = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)];
    // a piece crossing the square, one ending on its border, one beside it
    assert!(touches(&sq, (-1.0, 1.0), (3.0, 1.0)), "crosses");
    assert!(touches(&sq, (-1.0, 0.0), (1.0, 0.0)), "ends on the border");
    assert!(!touches(&sq, (-1.0, 3.0), (3.0, 3.0)), "beside it");
    // a path: a straight piece is judged as `enters` judges it
    for (a, b) in [
        ((-1.0, 1.0), (3.0, 1.0)),
        ((-1.0, 3.0), (3.0, 3.0)),
        ((1.0, 1.0), (3.0, 1.0)),
    ] {
        assert_eq!(enters_path(&sq, &[a, b]), enters(&sq, a, b), "{a:?} {b:?}");
    }
    // a curve through the square whose chord misses it: the path enters
    let curve = [(-1.0, 4.0), (1.0, 1.0), (4.0, 4.0)];
    assert!(
        enters_path(&sq, &curve),
        "the corner point of the curve is inside"
    );
    assert!(!enters(&sq, curve[0], curve[2]), "its chord does not");
    // starting inside is not an entry
    assert!(!enters_path(&sq, &[(1.0, 1.0), (3.0, 1.0)]));
    assert!(!enters_path(&sq, &[]));
}

use super::*;
use crate::HeightGrid;

fn layout() -> FieldLayout {
    serde_json::from_str(
        r#"{
        "default": "grassland", "default_friction": 0.8,
        "fields": [
            {"name":"left", "profile":"grassland", "min":[-2,-2], "max":[0,2], "friction":0},
            {"name":"right", "profile":"concrete", "min":[0,-2], "max":[2,2], "friction":1.2}
        ]
    }"#,
    )
    .unwrap()
}

#[test]
fn friction_samples_are_row_major_and_preserve_authored_zero() {
    let grid = HeightGrid::sample(4.0, 1.0, |_, _| 0.0);
    let mut layout = layout();
    let samples = layout.friction_samples(&grid, 1.4).unwrap().unwrap();
    assert_eq!(samples.len(), 25);
    assert_eq!(&samples[5..10], &[0.0, 0.0, 1.2, 1.2, 0.8]);
    assert_eq!(&samples[20..25], &[0.8; 5]);
    layout.fields.reverse();
    assert_eq!(
        layout.friction_samples(&grid, 1.4).unwrap().unwrap(),
        samples
    );
}

#[test]
fn absent_friction_uses_collider_without_allocating_a_map() {
    let grid = HeightGrid::sample(800.0, 1.0, |_, _| 0.0);
    assert!(
        FieldLayout::default()
            .friction_samples(&grid, 1.4)
            .unwrap()
            .is_none()
    );
    let grid = HeightGrid::sample(4.0, 1.0, |_, _| 0.0);
    let mut layout = layout();
    layout.default_friction = None;
    layout.fields[1].friction = None;
    assert_eq!(
        layout.friction_samples(&grid, 0.6).unwrap().unwrap()[7],
        0.6
    );
    layout.default_friction = Some(0.0);
    assert_eq!(
        layout.friction_samples(&grid, 0.6).unwrap().unwrap()[7],
        0.0
    );
}

#[test]
fn invalid_material_geometry_or_grid_is_rejected() {
    let grid = HeightGrid::sample(4.0, 1.0, |_, _| 0.0);
    for invalid in [-0.1, f64::NAN, f64::INFINITY] {
        let mut layout = layout();
        layout.fields[1].friction = Some(invalid);
        assert!(layout.friction_samples(&grid, 1.0).is_err());
        layout.fields[1].friction = None;
        layout.default_friction = Some(invalid);
        assert!(layout.friction_samples(&grid, 1.0).is_err());
        assert!(self::layout().friction_samples(&grid, invalid).is_err());
    }
    let mut layout = layout();
    layout.fields[1].min[0] = -0.1;
    assert!(layout.friction_samples(&grid, 1.0).is_err());
    // A field reaching past the terrain is clipped, not refused: the ground
    // square is a window that follows the view over a layout laid out once,
    // so which fields fall wholly inside it changes as the machine drives.
    // The samples inside the window still carry that field's friction.
    layout.fields[1].min[0] = 0.0;
    layout.fields[1].max[0] = 3.0;
    let reaching = layout.friction_samples(&grid, 1.0).unwrap().unwrap();
    assert_eq!(&reaching[5..10], &[0.0, 0.0, 1.2, 1.2, 1.2]);
    let mut invalid_grid = HeightGrid::sample(4.0, 1.0, |_, _| 0.0);
    invalid_grid.cols = usize::MAX;
    assert!(self::layout().friction_samples(&invalid_grid, 1.0).is_err());
}

#[test]
fn moisture_reduces_soil_grip_more_than_concrete_and_supports_wet_zones() {
    let grid = HeightGrid::sample(4.0, 1.0, |_, _| 0.0);
    let layout: FieldLayout = serde_json::from_str(
        r#"{
        "default": "grassland",
        "default_friction": 1.0,
        "fields": [
            {"name":"wet_soil", "profile":"grassland", "min":[-2,-2], "max":[0,2], "friction":1.0, "moisture":1.0},
            {"name":"yard", "profile":"concrete", "min":[0,-2], "max":[2,2], "friction":1.0, "moisture":1.0}
        ]
    }"#,
    )
    .unwrap();
    let samples = layout.friction_samples(&grid, 1.0).unwrap().unwrap();
    // Row 1 (z = -1): cols 0,1 are wet_soil (0.42), cols 2,3 are wet concrete (0.78), col 4 is dry background (1.0)
    assert!((samples[5] - 0.42).abs() < 1e-6, "wet soil {}", samples[5]);
    assert!((samples[7] - 0.78).abs() < 1e-6, "wet concrete {}", samples[7]);
    assert!((samples[9] - 1.0).abs() < 1e-6, "dry background {}", samples[9]);

    // Global rain moisture=0.5 drops dry background (1.0 -> 0.71) without overriding wetter soil (1.0 -> 0.42).
    let rainy = layout
        .friction_samples_with_moisture(&grid, 1.0, 0.5)
        .unwrap()
        .unwrap();
    assert!((rainy[5] - 0.42).abs() < 1e-6);
    assert!((rainy[9] - 0.71).abs() < 1e-6, "rainy background {}", rainy[9]);

    // Out-of-range moisture is rejected.
    let mut bad = layout;
    bad.default_moisture = Some(1.5);
    assert!(bad.friction_samples(&grid, 1.0).is_err());
}

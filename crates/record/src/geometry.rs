//! Static geometry (V5): walls, racks, shelves and station outlines that the
//! viewer draws under the track graph. LIF has no walls, so they live in a file
//! of their own: [`GeometryFile`]. A recording carries them in the layout line as
//! [`StaticShape`]s, with the map given as an index.
//!
//! The file is JSON, metres, in the LIF frame of each shape's `mapId`:
//!
//! ```json
//! {"version": 1, "shapes": [
//!   {"id": "wall-north", "mapId": "M", "kind": "wall", "shape": "polyline",
//!    "vertices": [{"x": 0.0, "y": 8.0}, {"x": 30.0, "y": 8.0}]}
//! ]}
//! ```
//!
//! Shapes are drawn in file order, later ones on top.
//!
//! A shape of kind `image` is a picture on the floor, such as a floor plan: its `image`
//! names a PNG file (relative to the geometry file), stretched over the box of its
//! vertices and drawn under all other shapes. [`GeometryFile::load`] reads the file and
//! puts its content (base64) in `image`, so a recording carries the picture itself.

use std::fmt;
use std::path::Path;

use base64::Engine;
use base64::engine::general_purpose::STANDARD;
use serde::{Deserialize, Serialize};

/// The version of the geometry file format.
pub const GEOMETRY_VERSION: u32 = 1;

/// What a shape is; sets its colour. Other kinds can be added later.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum GeometryKind {
    Wall,
    Rack,
    Shelf,
    Station,
    Other,
    /// A picture on the floor (see the module documentation).
    Image,
}

/// Closed and filled, or an open line.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Outline {
    Polygon,
    Polyline,
}

impl Outline {
    /// The fewest vertices the outline needs.
    pub fn min_vertices(self) -> usize {
        match self {
            Outline::Polygon => 3,
            Outline::Polyline => 2,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Vertex {
    pub x: f64,
    pub y: f64,
}

/// One shape in the geometry file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeometryShape {
    /// For messages; optional.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub id: Option<String>,
    /// The VDA 5050 `mapId` whose frame the vertices are in.
    #[serde(rename = "mapId")]
    pub map_id: String,
    pub kind: GeometryKind,
    pub shape: Outline,
    pub vertices: Vec<Vertex>,
    /// A name the viewer writes over the middle of the shape's box; optional.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// The direction of the label, degrees counter-clockwise in the map's frame; 0 (the
    /// default) reads left to right, 90 reads upwards.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label_angle: Option<f64>,
    /// The height of the label's text in metres (it scales with the picture); the default
    /// is [`DEFAULT_LABEL_SIZE`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label_size: Option<f64>,
    /// For the kind `image` only: the PNG file, relative to the geometry file (after
    /// [`GeometryFile::load`], its content in base64).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub image: Option<String>,
}

/// The height of a label's text in metres when the shape gives none.
pub const DEFAULT_LABEL_SIZE: f64 = 2.0;

/// The geometry file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeometryFile {
    pub version: u32,
    pub shapes: Vec<GeometryShape>,
}

/// A shape as the recording's layout line carries it: the map is an index into
/// the layout's `maps`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StaticShape {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub id: Option<String>,
    pub map: usize,
    pub kind: GeometryKind,
    pub shape: Outline,
    pub vertices: Vec<Vertex>,
    /// See [`GeometryShape::label`]; absent in recordings made before labels.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// See [`GeometryShape::label_angle`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label_angle: Option<f64>,
    /// See [`GeometryShape::label_size`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label_size: Option<f64>,
    /// The PNG of a shape of kind `image`, in base64.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub image: Option<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum GeometryError {
    /// The file cannot be read.
    Read {
        path: String,
        message: String,
    },
    /// The text is not a geometry file (bad JSON, unknown field or kind).
    Parse(String),
    UnsupportedVersion {
        found: u32,
        supported: u32,
    },
    /// `shape` is the shape's id, or `#n` (counted from 1) if it has none.
    TooFewVertices {
        shape: String,
        need: usize,
        found: usize,
    },
    NotFinite {
        shape: String,
    },
    /// The label's angle is not a finite number, or its size is not a finite number above 0.
    BadLabel {
        shape: String,
    },
    /// An `image` shape without `image`, or `image` on another kind.
    BadImage {
        shape: String,
    },
    /// The shape is on a map that the layout does not have.
    UnknownMap {
        shape: String,
        map_id: String,
    },
}

impl fmt::Display for GeometryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GeometryError::Read { path, message } => write!(f, "cannot read {path}: {message}"),
            GeometryError::Parse(m) => write!(f, "bad geometry file: {m}"),
            GeometryError::UnsupportedVersion { found, supported } => write!(
                f,
                "geometry file version {found} is not supported (this reader: {supported})"
            ),
            GeometryError::TooFewVertices { shape, need, found } => {
                write!(f, "geometry {shape}: needs {need} vertices, has {found}")
            }
            GeometryError::NotFinite { shape } => {
                write!(f, "geometry {shape}: a vertex is not a finite number")
            }
            GeometryError::BadLabel { shape } => write!(
                f,
                "geometry {shape}: label_angle must be a finite number of degrees and label_size a finite number of metres above 0"
            ),
            GeometryError::BadImage { shape } => write!(
                f,
                "geometry {shape}: a shape of kind `image` needs `image`, and no other kind has it"
            ),
            GeometryError::UnknownMap { shape, map_id } => {
                write!(f, "geometry {shape}: the layout has no map '{map_id}'")
            }
        }
    }
}

impl std::error::Error for GeometryError {}

impl GeometryFile {
    /// Parse and check a geometry file.
    pub fn from_json_str(text: &str) -> Result<GeometryFile, GeometryError> {
        let file: GeometryFile =
            serde_json::from_str(text).map_err(|e| GeometryError::Parse(e.to_string()))?;
        file.validate()?;
        Ok(file)
    }

    pub fn load(path: &Path) -> Result<GeometryFile, GeometryError> {
        let text = std::fs::read_to_string(path).map_err(|e| GeometryError::Read {
            path: path.display().to_string(),
            message: e.to_string(),
        })?;
        let mut file = GeometryFile::from_json_str(&text)?;
        let folder = path.parent().unwrap_or(Path::new(""));
        for image in file.shapes.iter_mut().filter_map(|s| s.image.as_mut()) {
            let source = folder.join(&*image);
            let bad = |message: String| GeometryError::Read {
                path: source.display().to_string(),
                message,
            };
            let bytes = std::fs::read(&source).map_err(|e| bad(e.to_string()))?;
            if !bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
                return Err(bad("not a PNG file".to_string()));
            }
            *image = STANDARD.encode(bytes);
        }
        Ok(file)
    }

    /// Version, vertex counts and finite coordinates. (Whether the maps exist is
    /// checked by [`GeometryFile::resolve`], which needs the layout.)
    pub fn validate(&self) -> Result<(), GeometryError> {
        if self.version != GEOMETRY_VERSION {
            return Err(GeometryError::UnsupportedVersion {
                found: self.version,
                supported: GEOMETRY_VERSION,
            });
        }
        for (i, s) in self.shapes.iter().enumerate() {
            let name = shape_name(s, i);
            let need = s.shape.min_vertices();
            if s.vertices.len() < need {
                return Err(GeometryError::TooFewVertices {
                    shape: name,
                    need,
                    found: s.vertices.len(),
                });
            }
            if s.vertices
                .iter()
                .any(|v| !(v.x.is_finite() && v.y.is_finite()))
            {
                return Err(GeometryError::NotFinite { shape: name });
            }
            let angle_ok = s.label_angle.is_none_or(f64::is_finite);
            let size_ok = s.label_size.is_none_or(|m| m.is_finite() && m > 0.0);
            if !(angle_ok && size_ok) {
                return Err(GeometryError::BadLabel { shape: name });
            }
            if (s.kind == GeometryKind::Image) != s.image.is_some() {
                return Err(GeometryError::BadImage { shape: name });
            }
        }
        Ok(())
    }

    /// The shapes for a recording: each `mapId` becomes its index in `maps`
    /// (the layout's map ids). A shape on an unknown map is an error.
    pub fn resolve(&self, maps: &[String]) -> Result<Vec<StaticShape>, GeometryError> {
        self.shapes
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let map = maps.iter().position(|m| *m == s.map_id).ok_or_else(|| {
                    GeometryError::UnknownMap {
                        shape: shape_name(s, i),
                        map_id: s.map_id.clone(),
                    }
                })?;
                Ok(StaticShape {
                    id: s.id.clone(),
                    map,
                    kind: s.kind,
                    shape: s.shape,
                    vertices: s.vertices.clone(),
                    label: s.label.clone(),
                    label_angle: s.label_angle,
                    label_size: s.label_size,
                    image: s.image.clone(),
                })
            })
            .collect()
    }
}

fn shape_name(s: &GeometryShape, index: usize) -> String {
    match &s.id {
        Some(id) => format!("'{id}'"),
        None => format!("#{}", index + 1),
    }
}

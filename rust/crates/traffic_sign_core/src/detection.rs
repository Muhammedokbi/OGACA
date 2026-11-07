use std::fmt;

use crate::ClassMap;

/// A model result whose class index and confidence have been validated.
///
/// Bounding-box coordinates and distance are intentionally absent until the
/// model export and depth-coordinate conventions are confirmed.
#[derive(Clone, Debug, PartialEq)]
pub struct Detection {
    class_index: usize,
    confidence: f32,
}

impl Detection {
    /// Creates a detection if its class exists and confidence is finite in [0, 1].
    pub fn new(
        class_index: usize,
        confidence: f32,
        classes: &ClassMap,
    ) -> Result<Self, DetectionError> {
        if classes.name(class_index).is_none() {
            return Err(DetectionError::UnknownClass { class_index });
        }
        if !confidence.is_finite() || !(0.0..=1.0).contains(&confidence) {
            return Err(DetectionError::InvalidConfidence { confidence });
        }

        Ok(Self {
            class_index,
            confidence,
        })
    }

    pub fn class_index(&self) -> usize {
        self.class_index
    }

    pub fn class_name<'a>(&self, classes: &'a ClassMap) -> Option<&'a str> {
        // The caller supplies the matching class map for this result.
        classes.name(self.class_index)
    }

    pub fn confidence(&self) -> f32 {
        self.confidence
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum DetectionError {
    UnknownClass { class_index: usize },
    InvalidConfidence { confidence: f32 },
}

impl fmt::Display for DetectionError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnknownClass { class_index } => {
                write!(formatter, "detection references unknown class index {class_index}")
            }
            Self::InvalidConfidence { confidence } => write!(
                formatter,
                "confidence must be finite and in [0, 1], got {confidence}"
            ),
        }
    }
}

impl std::error::Error for DetectionError {}

use std::collections::HashSet;
use std::fmt;

/// Maps model class indices to the names supplied with the trained model.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ClassMap {
    names: Vec<String>,
}

impl ClassMap {
    /// Creates a class map, rejecting empty, blank, or duplicate names.
    pub fn new<I, S>(names: I) -> Result<Self, ClassMapError>
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        let names: Vec<String> = names.into_iter().map(Into::into).collect();
        if names.is_empty() {
            return Err(ClassMapError::Empty);
        }

        let mut seen = HashSet::with_capacity(names.len());
        for (index, name) in names.iter().enumerate() {
            if name.trim().is_empty() {
                return Err(ClassMapError::BlankName { index });
            }
            if !seen.insert(name) {
                return Err(ClassMapError::DuplicateName {
                    name: name.clone(),
                });
            }
        }

        Ok(Self { names })
    }

    /// Returns the number of classes in model index order.
    pub fn len(&self) -> usize {
        self.names.len()
    }

    /// Returns whether the class map contains no classes.
    pub fn is_empty(&self) -> bool {
        self.names.is_empty()
    }

    /// Looks up a class name by the model's zero-based class index.
    pub fn name(&self, class_index: usize) -> Option<&str> {
        self.names.get(class_index).map(String::as_str)
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ClassMapError {
    Empty,
    BlankName { index: usize },
    DuplicateName { name: String },
}

impl fmt::Display for ClassMapError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Empty => write!(formatter, "class map must contain at least one name"),
            Self::BlankName { index } => {
                write!(formatter, "class name at index {index} is blank")
            }
            Self::DuplicateName { name } => write!(formatter, "duplicate class name: {name}"),
        }
    }
}

impl std::error::Error for ClassMapError {}

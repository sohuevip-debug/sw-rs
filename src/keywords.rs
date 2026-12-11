//! Configuration, feature and custom-property tree from `swXmlContents/KeyWords`.
//!
//! SolidWorks stores document metadata as a small XML tree:
//!
//! ```xml
//! <Keywords id="1504104810" Name="1M65_01">
//!   <Configuration id="0" Name="Default" Type="ConfigurationManager"/>
//!   <Feature id="10" Name="Directional1" Type="Directional"/>
//! </Keywords>
//! ```
//!
//! This reader exposes the configurations and the feature tree. It is
//! deliberately forgiving: an unexpected element never fails the read,
//! because the tree is metadata and must not block geometry.

use quick_xml::events::Event;
use quick_xml::Reader;

/// One named configuration in the document.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Configuration {
    pub name: String,
    /// Configuration type, e.g. `ConfigurationManager`.
    pub kind: String,
}

/// One node of the document feature tree.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Feature {
    pub name: String,
    /// Feature type, e.g. `Directional`, `History`, `Boss-Extrude`.
    pub kind: String,
    /// Identifier of the parent feature, when the document nests features.
    pub parent: Option<String>,
}

/// The document metadata tree.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Keywords {
    /// Document name as recorded by SolidWorks.
    pub document: String,
    pub configurations: Vec<Configuration>,
    pub features: Vec<Feature>,
}

/// Upper bound on the number of XML events we will walk.
const MAX_EVENTS: usize = 2_000_000;

/// Parse a `KeyWords` XML payload.
pub fn parse_keywords(xml: &[u8]) -> Option<Keywords> {
    let mut reader = Reader::from_reader(xml);
    reader.config_mut().trim_text(true);
    let mut out = Keywords::default();
    let mut events = 0usize;
    let mut saw_root = false;
    loop {
        events += 1;
        if events > MAX_EVENTS {
            break;
        }
        match reader.read_event() {
            Ok(Event::Start(ref e)) => {
                if e.local_name().as_ref() == b"Keywords" {
                    saw_root = true;
                }
                handle_start(e, &mut out);
            }
            Ok(Event::Empty(ref e)) => {
                if e.local_name().as_ref() == b"Keywords" {
                    saw_root = true;
                }
                handle_start(e, &mut out);
            }
            Ok(Event::Eof) => break,
            Ok(_) => {}
            Err(_) => break,
        }
    }
    if saw_root {
        Some(out)
    } else {
        None
    }
}

/// Read one XML attribute value as UTF-8 text.
fn attribute(event: &quick_xml::events::BytesStart, key: &[u8]) -> Option<String> {
    for attribute in event.attributes().flatten() {
        if attribute.key.local_name().as_ref() == key {
            let value = attribute.normalized_value(quick_xml::XmlVersion::Implicit1_0).ok()?;
            return Some(value.into_owned());
        }
    }
    None
}

/// Fold one opening element into the metadata tree.
fn handle_start(event: &quick_xml::events::BytesStart, out: &mut Keywords) {
    match event.local_name().as_ref() {
        b"Keywords" => {
            out.document = attribute(event, b"Name").unwrap_or_default();
        }
        b"Configuration" => {
            out.configurations.push(Configuration {
                name: attribute(event, b"Name").unwrap_or_default(),
                kind: attribute(event, b"Type").unwrap_or_default(),
            });
        }
        b"Feature" => {
            out.features.push(Feature {
                name: attribute(event, b"Name").unwrap_or_default(),
                kind: attribute(event, b"Type").unwrap_or_default(),
                parent: attribute(event, b"Parent"),
            });
        }
        _ => {}
    }
}

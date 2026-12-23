//! Every user-visible string goes through here: Turkish by default, English on request.

#[derive(Clone, Copy, PartialEq, Eq, Default, Debug)]
pub enum Lang {
    #[default]
    Turkish,
    English,
}

impl Lang {
    pub fn t<'a>(self, turkish: &'a str, english: &'a str) -> &'a str {
        match self {
            Lang::Turkish => turkish,
            Lang::English => english,
        }
    }

    pub fn other(self) -> Lang {
        match self {
            Lang::Turkish => Lang::English,
            Lang::English => Lang::Turkish,
        }
    }

    /// Turkish puts the sign first: %12,5 rather than 12,5 %.
    pub fn percent(self, value: f32, decimals: usize) -> String {
        let sign = if value < 0.0 { "−" } else { "" };
        let digits = format!("{:.decimals$}", value.abs());
        match self {
            Lang::Turkish => format!("{sign}%{digits}"),
            Lang::English => format!("{sign}{digits}%"),
        }
    }

    /// Display name of a preset, object, or control. Names typed by the user pass through.
    pub fn name(self, name: &str) -> &str {
        match name {
            "wing" => self.t("Kanat", "Wing"),
            "delta" => self.t("Delta kanat", "Delta wing"),
            "winglet" => self.t("Uç kanatçıklı kanat", "Wing with winglets"),
            "airliner" => self.t("Yolcu uçağı", "Airliner"),
            "car" => self.t("Otomobil", "Car"),
            "sphere" => self.t("Küre", "Sphere"),
            "box" => self.t("Kutu", "Box"),
            "cylinder" => self.t("Silindir", "Cylinder"),
            "propeller" => self.t("Pervane", "Propeller"),
            "neko" => "Neko",
            "flap_demo" => self.t("Flap hareketi", "Moving flap"),
            "aileron" => self.t("Kanatçık", "Aileron"),
            "flap" => "Flap",
            "elevon" => "Elevon",
            "elevator" => self.t("İrtifa dümeni", "Elevator"),
            "rudder" => self.t("İstikamet dümeni", "Rudder"),
            "body" | "fuselage" => self.t("Gövde", "Fuselage"),
            "tailplane" => self.t("Yatay kuyruk", "Tailplane"),
            "engine R" => self.t("Sağ motor", "Right engine"),
            "engine L" => self.t("Sol motor", "Left engine"),
            "wheel FR" => self.t("Ön sağ tekerlek", "Front right wheel"),
            "wheel FL" => self.t("Ön sol tekerlek", "Front left wheel"),
            "wheel RR" => self.t("Arka sağ tekerlek", "Rear right wheel"),
            "wheel RL" => self.t("Arka sol tekerlek", "Rear left wheel"),
            "fin" => self.t("Dikey kuyruk", "Fin"),
            _ => name,
        }
    }
}

/// A message made before the language is known, for example on the worker thread.
#[derive(Clone, Debug, PartialEq)]
pub struct Message {
    turkish: String,
    english: String,
}

impl Message {
    pub fn new(turkish: impl Into<String>, english: impl Into<String>) -> Self {
        Message { turkish: turkish.into(), english: english.into() }
    }

    /// A translated summary followed by the technical detail, which stays as the library wrote it.
    pub fn with_detail(turkish: &str, english: &str, detail: impl std::fmt::Display) -> Self {
        Message { turkish: format!("{turkish}: {detail}"), english: format!("{english}: {detail}") }
    }

    pub fn text(&self, lang: Lang) -> &str {
        lang.t(&self.turkish, &self.english)
    }

    /// For a dialog that comes before anybody could choose a language.
    pub fn both(&self) -> String {
        format!("{}\n\n{}", self.turkish, self.english)
    }
}

//! Every user-visible string goes through here, in Turkish and English.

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

    /// Turkish on a Turkish system, English everywhere else.
    pub fn of_system() -> Lang {
        Lang::of_locale(&system_locale())
    }

    fn of_locale(name: &str) -> Lang {
        let language = name.split(['-', '_', '.', '@']).next().unwrap_or("");
        if language.eq_ignore_ascii_case("tr") { Lang::Turkish } else { Lang::English }
    }

    pub fn other(self) -> Lang {
        match self {
            Lang::Turkish => Lang::English,
            Lang::English => Lang::Turkish,
        }
    }

    /// Turkish puts the sign first: %12,5 rather than 12.5%.
    pub fn percent(self, value: f32, decimals: usize) -> String {
        let sign = if value < 0.0 { "−" } else { "" };
        let digits = self.digits(format!("{:.decimals$}", value.abs()));
        match self {
            Lang::Turkish => format!("{sign}%{digits}"),
            Lang::English => format!("{sign}{digits}%"),
        }
    }

    /// Numbers on screen the way the language writes them: a decimal comma in Turkish. Files for
    /// other programs always get a point and never come through here.
    pub fn digits(self, text: impl Into<String>) -> String {
        let text = text.into();
        if self == Lang::English || !text.contains('.') {
            return text;
        }
        let chars: Vec<char> = text.chars().collect();
        let digit = |i: Option<usize>| i.and_then(|i| chars.get(i)).is_some_and(char::is_ascii_digit);
        let one = |(i, c): (usize, &char)| if *c == '.' && digit(i.checked_sub(1)) && digit(Some(i + 1)) { ',' } else { *c };
        chars.iter().enumerate().map(one).collect()
    }

    /// 1.33 M, 290 k: short enough to stand beside a number.
    pub fn short_re(self, re: f32) -> String {
        self.digits(match re {
            r if r >= 9.995e6 => format!("{:.0}M", r / 1e6),
            r if r >= 9.995e5 => format!("{:.2}M", r / 1e6),
            r if r >= 9.995e3 => format!("{:.0}k", r / 1e3),
            r => format!("{r:.0}"),
        })
    }

    /// Display name of a preset, object, or control. Names typed by the user pass through.
    pub fn name(self, name: &str) -> &str {
        match name {
            "wing" => self.t("Kanat", "Wing"),
            "delta" => self.t("Delta kanat", "Delta wing"),
            "winglet" => self.t("Uç kanatçıklı kanat", "Wing with winglets"),
            "airliner" => self.t("Yolcu uçağı", "Airliner"),
            "sailplane" => self.t("Planör", "Sailplane"),
            "car" => self.t("Otomobil", "Car"),
            "sphere" => self.t("Küre", "Sphere"),
            "box" => self.t("Kutu", "Box"),
            "cylinder" => self.t("Silindir", "Cylinder"),
            "propeller" => self.t("Pervane", "Propeller"),
            "windmill" => self.t("Rüzgârla dönen pervane", "Windmilling propeller"),
            "propeller_wing" => self.t("Kanat önünde pervane", "Propeller before a wing"),
            "helicopter" => self.t("Helikopter", "Helicopter"),
            "rotor" => self.t("Rotor", "Rotor"),
            "rocket" => self.t("Roket", "Rocket"),
            "nacelle" => self.t("Motor gövdesi", "Nacelle"),
            "cabin" => self.t("Kabin", "Cabin"),
            "tail boom" => self.t("Kuyruk konisi", "Tail boom"),
            "mast" => self.t("Rotor direği", "Mast"),
            "tail rotor" => self.t("Kuyruk rotoru", "Tail rotor"),
            // The name of what it is, not of the file; a car has no fuselage.
            "body" => self.t("Gövde", "Body"),
            "neko" => "Neko",
            "flap_demo" => self.t("Flap hareketi", "Moving flap"),
            "aileron" => self.t("Kanatçık", "Aileron"),
            "flap" => "Flap",
            "elevon" => "Elevon",
            "elevator" => self.t("İrtifa dümeni", "Elevator"),
            "rudder" => self.t("İstikamet dümeni", "Rudder"),
            "fuselage" => self.t("Gövde", "Fuselage"),
            "tailplane" => self.t("Yatay kuyruk", "Tailplane"),
            "engine R" => self.t("Sağ motor", "Right engine"),
            "engine L" => self.t("Sol motor", "Left engine"),
            "wheel FR" => self.t("Ön sağ tekerlek", "Front right wheel"),
            "wheel FL" => self.t("Ön sol tekerlek", "Front left wheel"),
            "wheel RR" => self.t("Arka sağ tekerlek", "Rear right wheel"),
            "wheel RL" => self.t("Arka sol tekerlek", "Rear left wheel"),
            "fin" => self.t("Dikey kuyruk", "Fin"),
            "shock wedge" => self.t("Kama", "Wedge"),
            "shock cone" => self.t("Koni", "Cone"),
            "shock sphere" => self.t("Küre", "Sphere"),
            "shock rocket" => self.t("Roket burnu", "Rocket nose"),
            "shock section" => self.t("Kanat kesiti", "Wing section"),
            _ => name,
        }
    }
}

/// Group digits so that large numbers can be read: 100 000.
pub fn grouped(value: f32) -> String {
    let digits = format!("{:.0}", value.abs());
    let mut out = String::new();
    for (i, digit) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i).is_multiple_of(3) {
            out.push('\u{2009}');
        }
        out.push(digit);
    }
    if value < 0.0 { format!("−{out}") } else { out }
}

pub fn newtons(newtons: f32) -> String {
    match newtons.abs() {
        n if n >= 1e4 => format!("{:.1} kN", newtons / 1000.0),
        n if n >= 10.0 => format!("{newtons:.0} N"),
        _ => format!("{newtons:.2} N"),
    }
}

pub fn watts(p: f64) -> String {
    match p.abs() {
        a if a >= 1e5 => format!("{:.0} kW", p / 1e3),
        a if a >= 1e3 => format!("{:.1} kW", p / 1e3),
        a if a >= 10.0 => format!("{p:.0} W"),
        _ => format!("{p:.2} W"),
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

/// Name of the language that the user chose for the system, like `tr-TR` or `en_US.UTF-8`.
#[cfg(windows)]
fn system_locale() -> String {
    const LENGTH: usize = 85; // LOCALE_NAME_MAX_LENGTH
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetUserDefaultUILanguage() -> u16;
        fn LCIDToLocaleName(locale: u32, name: *mut u16, length: i32, flags: u32) -> i32;
    }
    let mut name = [0u16; LENGTH];
    // SAFETY: the buffer has the length that is passed along.
    let n = unsafe { LCIDToLocaleName(u32::from(GetUserDefaultUILanguage()), name.as_mut_ptr(), LENGTH as i32, 0) };
    String::from_utf16_lossy(&name[..(n.max(1) - 1) as usize])
}

#[cfg(not(windows))]
fn system_locale() -> String {
    let set = |variable: &&str| std::env::var(variable).ok().filter(|v| !v.is_empty());
    ["LC_ALL", "LC_MESSAGES", "LANG"].iter().find_map(set).unwrap_or_default()
}

#[cfg(test)]
mod language_tests {
    use super::*;

    #[test]
    fn numbers_are_written_as_the_language_does() {
        let (tr, en) = (Lang::Turkish, Lang::English);
        assert_eq!(tr.digits("CL 0.45, α −3.5°. NACA 2412."), "CL 0,45, α −3,5°. NACA 2412.");
        assert_eq!(en.digits("0.45"), "0.45");
        assert_eq!((tr.percent(12.5, 1), en.percent(12.5, 1)), ("%12,5".into(), "12.5%".into()));
        assert_eq!((tr.short_re(1_333_333.0), en.short_re(1e5)), ("1,33M".into(), "100k".into()));
        assert_eq!((en.short_re(1e7), en.short_re(1.23e5), en.short_re(500.0)), ("10M".into(), "123k".into(), "500".into()));
    }

    #[test]
    fn turkish_only_on_turkish_systems() {
        for name in ["tr", "tr-TR", "tr_TR.UTF-8", "TR_tr"] {
            assert_eq!(Lang::of_locale(name), Lang::Turkish, "{name}");
        }
        for name in ["", "C", "C.UTF-8", "en-US", "de_DE@euro", "tru-TR"] {
            assert_eq!(Lang::of_locale(name), Lang::English, "{name}");
        }
        assert!(!cfg!(windows) || system_locale().len() >= 2);
    }

    #[test]
    fn digits_in_threes() {
        let plain = |v| grouped(v).replace('\u{2009}', " ");
        assert_eq!(plain(100_000.0), "100 000");
        assert_eq!(plain(999.0), "999");
        assert_eq!(plain(1_234_567.0), "1 234 567");
    }
}

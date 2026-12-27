//! The drag of the rocket: from the fast analysis, which was checked against measurements, and what the recording says about its parts.

use super::wanted;
use crate::{
    panels::{player::megabytes, tape},
    shell::{app::Studio, theme},
};
use eframe::egui::*;
use k3d_core::{
    flow::fast::{Case, known_drag},
    text::Lang,
};

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let tape = app.shock_page.turbulent.desk.tape().cloned();
    let fast = tape.as_ref().and_then(|t| t.about.fast);
    // Of what is on screen, else of what would be calculated.
    let (mut case, mut length) = wanted(app);
    if let (Some(tape), Some(fast)) = (&tape, fast) {
        case = Case { scene: tape.about.scene.clone(), mach: fast.mach, alpha: fast.alpha };
        length = app.shock_page.turbulent.length;
    }
    let drag = known_drag(&case, length);
    let coefficient = |v: f64| format!("{v:.2}");
    theme::caption(ui, l.t("Sayılar", "Numbers"));
    theme::number(ui, l.t("Sürükleme, CD", "Drag, CD"), drag.map_or("–".into(), |d| coefficient(d.total())));
    let straight = fast.map_or(case.alpha == 0.0, |f| f.is_straight());
    let source = if straight { l.t("hızlı hesap (ölçümlerle sınandı)", "fast analysis (checked against measurements)") } else { l.t("hızlı hesap, 0° için", "fast analysis, for 0°") };
    ui.label(RichText::new(source).size(12.0).color(theme::ACCENT));
    if let (Some(tape), Some(fast)) = (&tape, fast) {
        ui.add_space(6.0);
        ui.separator();
        theme::caption(ui, l.t("Bu kayıttan", "From this recording"));
        match fast.trusted() {
            Some(loads) => {
                theme::row(ui, l.t("Burun ve gövde", "Nose and body"), coefficient(loads.body.mean));
                theme::note(ui, l.t("Basınç sürüklemesi, yaklaşık %10 doğrulukla.", "Pressure drag, good to about 10%."));
                match fast.doubt_of_fins() {
                    Some(percent) => {
                        theme::row(ui, l.t("Kanatçıklar", "Fins"), coefficient(loads.fins.mean));
                        theme::note(ui, &match l {
                            Lang::Turkish => format!("Basınç sürüklemesi, yaklaşık %{percent} doğrulukla (Mach 2 ve 3'te sınandı)."),
                            Lang::English => format!("Pressure drag, good to about {percent}% (checked at Mach 2 and 3)."),
                        });
                    }
                    None if fast.has_no_fins() => {}
                    None => {
                        theme::row(ui, l.t("Kanatçıklar", "Fins"), "–");
                        theme::note(ui, l.t("Bu düzeyin hücreleri bu incelikte kanatçıklar için fazla kaba.", "The cells of this level are too coarse for fins as thin as these."));
                    }
                }
                if let Some(d) = drag {
                    ui.add_space(4.0);
                    theme::row(ui, l.t("Taban", "Base"), coefficient(d.base));
                    theme::note(ui, l.t("Hızlı hesaptan (ölçüm tabloları): bu akış tabanı güvenilir vermez.", "From the fast analysis (measured tables): this flow does not give it reliably."));
                }
            }
            None if !fast.is_straight() => drop(theme::note(ui, l.t("Açılı akış yalnız görüntüdür: sayıları ölçümlerle sınanmadı.", "At an angle this is a picture only: its numbers were not checked against measurements."))),
            None => drop(theme::note(ui, l.t("Sayı için fazla kısa.", "Too short for numbers."))),
        }
        ui.add_space(6.0);
        ui.separator();
        theme::caption(ui, l.t("Kayıt", "Recording"));
        theme::row(ui, "Mach", format!("{:.2}", fast.mach));
        theme::row(ui, l.t("Hücum açısı", "Angle of attack"), format!("{:.1}°", fast.alpha));
        if fast.tilt - fast.alpha.abs() > 0.05 {
            theme::row(ui, l.t("Rüzgârla açısı", "Angle to the wind"), format!("{:.1}°", fast.tilt)).on_hover_text(l.t("Roket sahnede de döndürülmüş.", "The rocket is turned in the scene as well."));
        }
        theme::row(ui, l.t("Düzey", "Level"), match l {
            Lang::Turkish => format!("{}, çapta {:.0} hücre", fast.level.name(l), fast.fineness),
            Lang::English => format!("{}, {:.0} cells per dia.", fast.level.name(l), fast.fineness),
        });
        theme::row(ui, l.t("Süre", "Length"), format!("{:.0} s", tape.seconds())).on_hover_text(l.t("Ağır çekim: rüzgâr bir saniyede iki çap yol alır.", "Slow motion: in one second the wind moves by two diameters."));
        theme::row(ui, l.t("Dosya", "File"), megabytes(tape.size()));
        ui.add_space(6.0);
        tape::keep_buttons(app, ui);
    }
    ui.add_space(8.0);
    ui.separator();
    theme::note(ui, l.t("Sürtünme bu akışta yok, hızlı hesapta var. Doğrulanmış CFD değildir.", "This flow has no friction, the fast analysis does. Not validated CFD."));
}

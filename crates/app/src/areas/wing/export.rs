//! Files about a wing: the tables of the analysis window, and the wing itself for other programs.

use crate::{
    panels::bars::entry,
    shell::app::Studio,
};
use k3d_core::{
    project::{
        export::{self, Table},
        files,
    },
    text::{Lang, Message},
};
use eframe::egui::Ui;
use k3d_geom::scene::Shape;

/// The kinds of table with their names and what is in them.
pub fn tables(l: Lang) -> [(Table, &'static str, &'static str); 4] {
    [
        (Table::WingPolar, l.t("Kanat poları, CSV…", "Wing polar, CSV…"), "α, CL, CD, CDi, CDv, CD_bodies, Cm, L/D"),
        (Table::Span, l.t("Açıklık dağılımı, CSV…", "Span loads, CSV…"), l.t("Şu anki hücum açısında", "At the present angle of attack")),
        (Table::SectionPolars, l.t("Kesit polarları, CSV…", "Section polars, CSV…"), l.t("Tüm Reynolds sayıları tek dosyada", "All Reynolds numbers in one file")),
        (
            Table::SectionTexts,
            l.t("Kesit polarları, XFOIL/XFLR5…", "Section polars, XFOIL/XFLR5…"),
            l.t("Seçilen klasöre her Reynolds sayısı için bir metin dosyası", "One text file per Reynolds number, in a folder of your choice"),
        ),
    ]
}

/// Ask where to put a table and write it.
pub fn export(app: &mut Studio, table: Table) {
    let Some(report) = app.analysis.report.clone() else { return };
    let csv = match table {
        Table::WingPolar => {
            let kept: Vec<_> = app.analysis.kept.iter().chain(&app.analysis.beside).cloned().collect();
            Some(export::wing_polar(&report, &kept))
        }
        Table::Span => export::span_loads(&report),
        Table::SectionPolars => Some(export::section_polars(&report)),
        _ => None,
    };
    if let Some(csv) = csv {
        return app.export_csv(table.file_name(), csv);
    }
    let texts = export::section_texts(&report);
    if table != Table::SectionTexts || texts.is_empty() {
        return;
    }
    let title = app.lang.t("Polar dosyaları için klasör", "Folder for the polar files");
    let Some(folder) = rfd::FileDialog::new().set_title(title).pick_folder() else { return };
    app.show_message(match export::write_all(&folder, &texts) {
        Ok(()) => Message::new(format!("{} polar dosyası yazıldı.", texts.len()), format!("{} polar files written.", texts.len())),
        Err(e) => files::cannot_save(e),
    });
}

/// In the file menu: the selected wing as a table or for XFLR5, in the size of the real one.
pub fn menu_entry(app: &mut Studio, ui: &mut Ui) {
    let is_wing = matches!(app.selected_object().map(|o| &o.shape), Some(Shape::Wing(_)));
    if entry(ui, is_wing, app.lang.t("Seçili kanadı XFLR5 veya CSV olarak aktar…", "Export selected wing for XFLR5 or as CSV…"), "") {
        export_wing(app);
    }
}

fn export_wing(app: &mut Studio) {
    let Some(object) = app.selected_object() else { return };
    let Shape::Wing(wing) = &object.shape else { return };
    let name = app.lang.name(&object.name).to_string();
    let metres = app.analysis.settings.chord_m / app.scene().reference().chord.max(1e-6) * object.pose_at(0.0).0.scale;
    let table = app.lang.t("Tablo, CSV", "Table, CSV");
    let dialog = rfd::FileDialog::new().add_filter("XFLR5, XML", &["xml"]).add_filter(table, &["csv"]).set_file_name(format!("{name}.xml"));
    let Some(path) = dialog.save_file() else { return };
    let message = files::save_wing(&path, &name, wing, metres).unwrap_or_else(|e| e);
    app.show_message(message);
}

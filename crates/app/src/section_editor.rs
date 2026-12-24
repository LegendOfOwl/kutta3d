//! Editor for the outline of a wing section or prism: nodes with symmetric Bezier handles.

use crate::{
    actions::Edit,
    app::Studio,
    files,
    i18n::Message,
    panels::stations,
    reshape::{Base, Change},
    theme::{self, PLAIN, Unit},
};
use eframe::egui::*;
use glam::Vec2 as Point;
use k3d_geom::{
    profile::{self, Node, Profile},
    scene::Shape as Body,
};
use std::borrow::Cow;

const MIN_NODES: usize = 3;
const MAX_UNZOOM: f32 = 0.2;
const MAX_ZOOM: f32 = 40.0;
const PICK_RADIUS: f32 = 9.0;
const RESHAPE_WIDTH: f32 = 278.0;
/// Turns sharper than this stay corners when smoothing.
const CORNER_DEGREES: f32 = 65.0;

#[derive(Clone, Copy, PartialEq, Default, Debug)]
pub enum Section {
    #[default]
    Root,
    /// Between them, counted from the root.
    Break(usize),
    Tip,
}

/// The outline of a wing section or prism. A wing without a tip section uses the root, a break
/// without one the blend of its neighbours.
pub fn profile_of(shape: &Body, section: Section) -> Option<Cow<'_, Profile>> {
    match (shape, section) {
        (Body::Wing(w), Section::Tip) => Some(Cow::Borrowed(w.tip.as_ref().unwrap_or(&w.root))),
        (Body::Wing(w), Section::Root) => Some(Cow::Borrowed(&w.root)),
        (Body::Wing(w), Section::Break(i)) => match &w.breaks.get(i)?.section {
            Some(own) => Some(Cow::Borrowed(own)),
            None => Some(Cow::Owned(w.section_of_break(i))),
        },
        (Body::Prism { profile, .. }, _) => Some(Cow::Borrowed(profile)),
        (Body::Rotor(p), _) => Some(Cow::Borrowed(&p.section)),
        _ => None,
    }
}

pub fn set_profile(shape: &mut Body, section: Section, new: Profile) {
    match (shape, section) {
        (Body::Wing(w), Section::Tip) => w.tip = Some(new),
        (Body::Wing(w), Section::Root) => w.root = new,
        (Body::Wing(w), Section::Break(i)) => {
            if let Some(b) = w.breaks.get_mut(i) {
                b.section = Some(new);
            }
        }
        (Body::Prism { profile, .. }, _) => *profile = new,
        (Body::Rotor(p), _) => p.section = new,
        _ => {}
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Grip {
    Node(usize),
    /// End of the handle; `ahead` is the side toward the next node.
    Handle {
        node: usize,
        ahead: bool,
    },
}

impl Grip {
    fn node(self) -> usize {
        match self {
            Grip::Node(node) | Grip::Handle { node, .. } => node,
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    /// Move nodes and handles; double-click the outline to insert a node.
    Adjust,
    /// Draw a new outline node by node.
    Pen,
    /// Click a second node to cut there.
    Cut,
}

pub struct SectionEditor {
    pub object: usize,
    pub section: Section,
    nodes: Vec<Node>,
    selected: Option<usize>,
    dragged: Option<Grip>,
    mode: Mode,
    /// The unfinished outline of the pen.
    drawing: Vec<Node>,
    /// Canvas offset in points and magnification.
    pan: Vec2,
    zoom: f32,
    reshape: Option<Reshape>,
}

/// The open group "change section".
struct Reshape {
    /// None when the outline is not that of a wing section.
    base: Option<Base>,
    now: Change,
    /// The last setting gave no section.
    failed: bool,
}

impl Reshape {
    fn new(profile: &Profile) -> Self {
        let base = Base::new(profile).ok();
        let now = base.as_ref().map(Base::neutral).unwrap_or_default();
        Reshape { base, now, failed: false }
    }
}

impl SectionEditor {
    pub fn new(object: usize, section: Section, profile: &Profile) -> Self {
        SectionEditor {
            object,
            section,
            nodes: profile.nodes(),
            selected: None,
            dragged: None,
            mode: Mode::Adjust,
            drawing: vec![],
            pan: Vec2::ZERO,
            zoom: 1.0,
            reshape: None,
        }
    }

    /// Take over from the editor of another section what the user had open.
    pub fn continue_from(&mut self, other: &SectionEditor, profile: &Profile) {
        self.reshape = other.reshape.is_some().then(|| Reshape::new(profile));
    }

    /// Show another outline, keeping the view.
    pub fn reload(&mut self, profile: &Profile) {
        self.rebase(profile);
        self.nodes = profile.nodes();
        self.selected = None;
        self.dragged = None;
        self.drawing.clear();
    }

    /// Changes of the whole section start from this outline from now on.
    fn rebase(&mut self, profile: &Profile) {
        if self.reshape.is_some() {
            self.reshape = Some(Reshape::new(profile));
        }
    }

    fn set_mode(&mut self, mode: Mode) {
        self.mode = if self.mode == mode { Mode::Adjust } else { mode };
        self.drawing.clear();
    }

    fn delete_node(&mut self) -> bool {
        match self.selected.take() {
            Some(i) if self.nodes.len() > MIN_NODES => {
                self.nodes.remove(i);
                // The mouse may still hold this node, or one whose number changed.
                self.dragged = None;
                true
            }
            other => {
                self.selected = other;
                false
            }
        }
    }
}

/// Insert a node on edge `i` at `t`, keeping the outline nearly unchanged.
fn insert_node(nodes: &mut Vec<Node>, i: usize, t: f32) -> usize {
    let (a, b) = (nodes[i], nodes[(i + 1) % nodes.len()]);
    let position = profile::edge_at(nodes, i, t);
    let straight = a.h == Point::ZERO && b.h == Point::ZERO;
    let h = if straight {
        Point::ZERO
    } else {
        let step = 1e-3;
        let ahead = profile::edge_at(nodes, i, (t + step).min(1.0));
        let behind = profile::edge_at(nodes, i, (t - step).max(0.0));
        (ahead - behind) / (2.0 * step) / 3.0 * t.min(1.0 - t)
    };
    nodes.insert(i + 1, Node { p: position, h });
    i + 1
}

/// Edge and parameter of the outline point closest to `p`, with its distance.
fn nearest_on_outline(nodes: &[Node], p: Point) -> (usize, f32, f32) {
    const SAMPLES: usize = 32;
    let mut best = (0, 0.5, f32::MAX);
    for i in 0..nodes.len() {
        for k in 1..SAMPLES {
            let t = k as f32 / SAMPLES as f32;
            let d = profile::edge_at(nodes, i, t).distance(p);
            if d < best.2 {
                best = (i, t, d);
            }
        }
    }
    best
}

/// Largest thickness and its position, as fractions of the outline's length.
fn thickness(outline: &[Point]) -> Option<(f32, f32)> {
    let (lo, hi) = outline.iter().fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p.x), b.max(p.x)));
    let chord = hi - lo;
    if outline.len() < 3 || chord <= 1e-6 {
        return None;
    }
    let height_at = |x: f32| {
        let crossings = (0..outline.len()).filter_map(|i| {
            let (a, b) = (outline[i], outline[(i + 1) % outline.len()]);
            ((a.x <= x) != (b.x <= x)).then(|| a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x))
        });
        let (bottom, top) = crossings.fold((f32::MAX, f32::MIN), |(a, b), y| (a.min(y), b.max(y)));
        (top - bottom).max(0.0)
    };
    (1..100)
        .map(|i| i as f32 / 100.0)
        .map(|f| (height_at(lo + chord * f) / chord, f))
        .max_by(|a, b| a.0.total_cmp(&b.0))
}

pub fn delete_selected_node(app: &mut Studio) {
    if let Some(editor) = &mut app.section_editor
        && editor.delete_node()
    {
        commit(app, None);
    }
}

/// Write the editor's outline to the scene. `cut_off` becomes a second object.
fn commit(app: &mut Studio, cut_off: Option<Vec<Node>>) {
    let lang = app.lang;
    let Some(editor) = &mut app.section_editor else { return };
    let (object, section, outline) = (editor.object, editor.section, Profile::Custom(editor.nodes.clone()));
    editor.rebase(&outline);
    app.edit(Edit::Shape, |s| {
        let Some(o) = s.objects.get_mut(object) else { return };
        let second = cut_off.map(|nodes| {
            let mut second = o.clone();
            second.name = format!("{} 2", lang.name(&o.name));
            set_profile(&mut second.shape, section, Profile::Custom(nodes));
            second
        });
        set_profile(&mut o.shape, section, outline);
        s.objects.extend(second);
    });
    app.naca_input.clear();
}

// ---- panel ----

pub fn show(app: &mut Studio, ui: &mut Ui) {
    toolbar(app, ui);
    // The toolbar may have closed the editor.
    let Some(editor) = &app.section_editor else { return };
    if editor.reshape.is_some() {
        Panel::left("reshape").exact_size(RESHAPE_WIDTH).resizable(false).frame(Frame::NONE.inner_margin(Margin { right: 10, ..Margin::ZERO })).show(ui, |ui| {
            ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| reshape_controls(app, ui));
        });
    }
    CentralPanel::default().frame(Frame::NONE).show(ui, |ui| canvas(app, ui));
}

/// Flap, thickness, camber, trailing edge and blend. The wing follows every change; one drag is
/// one step of undo.
fn reshape_controls(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(editor) = &mut app.section_editor else { return };
    let Some(r) = &mut editor.reshape else { return };
    let Some(base) = &r.base else {
        theme::note(ui, l.t("Bu biçim bir kanat kesiti değil; yalnız düğümlerle düzenlenir.", "This outline is not a wing section; edit it by its nodes."));
        return;
    };
    ui.spacing_mut().item_spacing.y = 4.0;
    let before = r.now.clone();
    let c = &mut r.now;
    let factor = Unit { suffix: " ×", ..PLAIN };
    let percent = theme::PERCENT;
    let help = l.t(
        "Kesitin arkasını menteşeden büker; pozitif açı aşağıdır. Bütün açıklıkta geçerlidir. Açıklığın bir bölümü için soldaki kumanda yüzeylerini kullanın.",
        "Bends the rear of the section about the hinge, down for positive angles, along the whole span. For a part of the span use the control surfaces on the left.",
    );
    ui.scope(|ui| theme::slider(ui, l.t("Flap açısı", "Flap angle"), &mut c.flap, -40.0..=40.0, theme::DEGREES)).response.on_hover_text(help);
    theme::slider(ui, l.t("Menteşe, x/c", "Hinge, x/c"), &mut c.hinge, 0.4..=0.95, PLAIN);
    theme::slider(ui, l.t("Kalınlık oranı", "Thickness"), &mut c.thickness, 0.3..=2.0, factor);
    theme::slider(ui, l.t("Kamburluk oranı", "Camber"), &mut c.camber, 0.0..=3.0, factor);
    let help = l.t("Firar kenarının kalınlığı, veterin yüzdesi", "Thickness of the trailing edge, per cent of the chord");
    ui.scope(|ui| theme::slider(ui, l.t("Firar kenarı", "Trailing edge"), &mut c.gap, 0.0..=4.0, percent)).response.on_hover_text(help);
    let help = l.t("Kesiti aşağıdaki NACA kesitine doğru değiştirir; %100 tam o kesittir.", "Changes the section toward the NACA section below; 100% is that section itself.");
    ui.scope(|ui| {
        theme::slider(ui, l.t("Karışım", "Blend"), &mut c.share, 0.0..=100.0, Unit { decimals: 0, ..percent });
        ui.horizontal(|ui| {
            ui.label(l.t("Karışılan NACA", "Blend with NACA"));
            let field = ui.add(TextEdit::singleline(&mut c.other).id_salt("blend naca").desired_width(56.0));
            theme::mark(ui, "blend naca", field.rect);
        });
    })
    .response
    .on_hover_text(help);
    if theme::button(ui, l.t("Değişiklikleri kaldır", "Remove changes")).clicked() {
        *c = base.neutral();
    }
    if r.failed {
        ui.label(RichText::new(l.t("Bu ayarlarla kesit kurulamıyor.", "These settings give no section.")).size(12.0).color(theme::WARNING));
    }
    if r.now == before {
        return;
    }
    let result = base.apply(&r.now);
    r.failed = result.is_err();
    let Ok(profile) = result else { return };
    let (object, section) = (editor.object, editor.section);
    let same = app.history.scene.objects.get(object).and_then(|o| profile_of(&o.shape, section)).as_deref() == Some(&profile);
    if same {
        return;
    }
    editor.nodes = profile.nodes();
    (editor.selected, editor.dragged) = (None, None);
    app.naca_input = if let Profile::Naca(code) = &profile { code.clone() } else { String::new() };
    app.edit(Edit::Shape, |s| {
        if let Some(o) = s.objects.get_mut(object) {
            set_profile(&mut o.shape, section, profile);
        }
    });
}

fn toolbar(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal_wrapped(|ui| {
        theme::heading(ui, l.t("Kesit düzenleyici", "Section editor"));
        section_choice(app, ui);
        ui.label("NACA");
        let field = ui.add(TextEdit::singleline(&mut app.naca_input).id_salt("editor naca").desired_width(46.0));
        if field.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter)) {
            app.apply_naca();
        }
        edit_buttons(app, ui);
        reshape_toggle(app, ui);
        if theme::button(ui, l.t("Sığdır", "Fit")).clicked()
            && let Some(editor) = &mut app.section_editor
        {
            (editor.pan, editor.zoom) = (Vec2::ZERO, 1.0);
        }
        if theme::button(ui, l.t("Kapat", "Close")).clicked() {
            app.section_editor = None;
        }
    });
}

fn reshape_toggle(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let help = l.t("Flap, kalınlık, kamburluk, firar kenarı, başka kesitle karışım", "Flap, thickness, camber, trailing edge, blend with another section");
    let Some(editor) = &mut app.section_editor else { return };
    let open = editor.reshape.is_some();
    if theme::toggle(ui, open, l.t("Kesiti değiştir", "Change section")).on_hover_text(help).clicked() {
        let now = app.history.scene.objects.get(editor.object).and_then(|o| profile_of(&o.shape, editor.section));
        editor.reshape = now.filter(|_| !open).map(|p| Reshape::new(&p));
        editor.mode = Mode::Adjust;
        editor.drawing.clear();
    }
}

fn section_choice(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(section) = app.section_editor.as_ref().map(|e| e.section) else { return };
    if let Some(Body::Wing(wing)) = app.selected_object().map(|o| &o.shape) {
        let choices: Vec<_> = (0..wing.breaks.len() + 2).map(|k| (stations::section_of(wing, k), stations::name(wing, k, l))).collect();
        for (choice, name) in choices {
            if theme::toggle(ui, section == choice, &name).clicked() {
                app.open_section_editor(choice);
            }
        }
        theme::gap(ui);
    }
}

fn edit_buttons(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(editor) = &mut app.section_editor else { return };
    let mut changed = false;
    let pen_help = l.t(
        "Yeni bir kapalı kesit çiz: tıkla köşe, sürükle eğri. İlk noktaya tıklayınca kapanır.",
        "Draw a new closed outline: click for a corner, drag for a curve. Click the first point to close it.",
    );
    if theme::toggle(ui, editor.mode == Mode::Pen, l.t("Kalem", "Pen")).on_hover_text(pen_help).clicked() {
        editor.set_mode(Mode::Pen);
    }
    let selected = editor.selected.is_some();
    let can_delete = selected && editor.nodes.len() > MIN_NODES;
    if theme::button_if(ui, can_delete, l.t("Düğümü sil", "Delete node")).on_hover_text("Delete").clicked() {
        changed |= editor.delete_node();
    }
    let corner = editor.selected.is_some_and(|i| editor.nodes[i].h == Point::ZERO);
    let label = if corner { l.t("Eğri yap", "Make curve") } else { l.t("Köşe yap", "Make corner") };
    if theme::button_if(ui, selected, label).clicked()
        && let Some(i) = editor.selected
    {
        toggle_corner(&mut editor.nodes, i);
        changed = true;
    }
    let cut_help = l.t(
        "Seçili düğümden, sonra tıklanan düğüme keser; ikinci parça yeni nesne olur.",
        "Cuts from the selected node to the next one you click; the second piece becomes a new object.",
    );
    let cut_label = if editor.mode == Mode::Cut { l.t("Kesme açık", "Cutting") } else { l.t("Kes", "Cut") };
    if theme::button_if(ui, selected, cut_label).on_hover_text(cut_help).clicked() {
        editor.set_mode(Mode::Cut);
    }
    if theme::button(ui, l.t("Yumuşat", "Smooth")).clicked() {
        profile::auto_smooth(&mut editor.nodes, CORNER_DEGREES);
        changed = true;
    }
    if changed {
        commit(app, None);
    }
    if theme::button(ui, l.t("Dosyadan…", "From file…")).on_hover_text(".dat, .svg").clicked() {
        load_outline(app);
    }
    let help = l.t("Kesiti .dat olarak kaydeder; XFLR5 ve XFOIL okur.", "Saves the section as .dat, which XFLR5 and XFOIL read.");
    if theme::button(ui, l.t("Dosyaya…", "To file…")).on_hover_text(help).clicked() {
        save_outline(app);
    }
}

/// The section as it is in the scene, in the order of Selig.
fn save_outline(app: &mut Studio) {
    let Some(editor) = &app.section_editor else { return };
    let Some(profile) = app.scene().objects.get(editor.object).and_then(|o| profile_of(&o.shape, editor.section)).map(Cow::into_owned) else { return };
    let name = match &profile {
        Profile::Naca(code) => format!("NACA {code}"),
        Profile::Custom(_) => app.lang.t("kesit", "section").to_string(),
    };
    let dialog = rfd::FileDialog::new().add_filter("DAT", &["dat"]).set_file_name(format!("{}.dat", name.replace(' ', "")));
    let Some(path) = dialog.save_file() else { return };
    // The name that somebody gave the file is a better one than ours.
    let name = path.file_stem().map_or(name.clone(), |s| if matches!(profile, Profile::Naca(_)) { name } else { s.to_string_lossy().into() });
    app.show_message(match files::write_atomically(&path, profile::to_dat(&profile, &name).as_bytes()) {
        Ok(()) => Message::new("Kesit kaydedildi.", "The section was saved."),
        Err(e) => files::cannot_save(e),
    });
}

/// Switch between a corner and a curve that follows the neighbours.
fn toggle_corner(nodes: &mut [Node], i: usize) {
    let n = nodes.len();
    nodes[i].h =
        if nodes[i].h == Point::ZERO { (nodes[(i + 1) % n].p - nodes[(i + n - 1) % n].p) / 6.0 } else { Point::ZERO };
}

fn load_outline(app: &mut Studio) {
    let Some(path) = rfd::FileDialog::new().add_filter("DAT, SVG", &["dat", "svg"]).pick_file() else { return };
    let Some(section) = app.section_editor.as_ref().map(|e| e.section) else { return };
    match files::load_profile(&path) {
        Ok(outline) => app.set_section(section, outline),
        Err(e) => app.show_message(e),
    }
}

/// Converts between outline coordinates (chord 1, y up) and the canvas.
#[derive(Clone, Copy)]
struct Canvas {
    origin: Pos2,
    scale: f32,
}

impl Canvas {
    fn new(rect: Rect, editor: &SectionEditor) -> Self {
        let scale = (rect.width() * 0.8).min(rect.height() * 3.6) * editor.zoom;
        Canvas { origin: rect.center() - vec2(scale * 0.5, 0.0) + editor.pan, scale }
    }

    fn to_screen(self, p: Point) -> Pos2 {
        self.origin + vec2(p.x, -p.y) * self.scale
    }

    fn to_outline(self, p: Pos2) -> Point {
        Point::new(p.x - self.origin.x, self.origin.y - p.y) / self.scale
    }
}

fn canvas(app: &mut Studio, ui: &mut Ui) {
    let size = ui.available_size().max(vec2(40.0, 40.0));
    let (rect, response) = ui.allocate_exact_size(size, Sense::click_and_drag());
    ui.set_clip_rect(rect);
    let Some(editor) = &mut app.section_editor else { return };
    move_view(editor, ui, &response, rect);
    let canvas = Canvas::new(rect, editor);
    ui.painter().rect_filled(rect, 2.0, theme::CANVAS);
    draw_grid(ui, rect, canvas);

    let mut result = Outcome::Nothing;
    if editor.mode == Mode::Pen {
        result = draw_with_pen(editor, &response, canvas);
        draw_outline(ui, canvas, &editor.nodes, theme::RULE.gamma_multiply(1.6), true);
        draw_outline(ui, canvas, &editor.drawing, theme::ACCENT, false);
        draw_nodes(ui, canvas, &editor.drawing, None, "pen node");
    } else {
        let hovered = response.hover_pos().and_then(|p| grip_under(editor, canvas, p));
        result = result.or(adjust(editor, ui, &response, canvas));
        // The section that the changes started from.
        if let Some(base) = editor.reshape.as_ref().and_then(|r| r.base.as_ref()) {
            let path = base.profile.outline().into_iter().map(|p| canvas.to_screen(p)).collect();
            ui.painter().add(Shape::closed_line(path, Stroke::new(1.4, theme::RULE.gamma_multiply(1.8))));
        }
        draw_outline(ui, canvas, &editor.nodes, theme::ACCENT, true);
        draw_nodes(ui, canvas, &editor.nodes, editor.selected, "node");
        if hovered.is_some() {
            ui.ctx().set_cursor_icon(CursorIcon::Grab);
        }
    }
    draw_status(app, ui, rect);
    match result {
        Outcome::Nothing => {}
        Outcome::Changed => commit(app, None),
        Outcome::CutOff(second) => commit(app, Some(second)),
        Outcome::BadCut => app.show_message(Message::new(
            "Buradan kesilemez. Birbirine komşu olmayan iki düğüm seçin.",
            "Cannot cut here. Choose two nodes that are not neighbours.",
        )),
    }
}

enum Outcome {
    Nothing,
    Changed,
    CutOff(Vec<Node>),
    BadCut,
}

impl Outcome {
    fn or(self, other: Outcome) -> Outcome {
        if matches!(self, Outcome::Nothing) { other } else { self }
    }
}

fn move_view(editor: &mut SectionEditor, ui: &Ui, response: &Response, rect: Rect) {
    if response.dragged_by(PointerButton::Secondary) || response.dragged_by(PointerButton::Middle) {
        editor.pan += response.drag_delta();
    }
    if let Some(pointer) = response.hover_pos() {
        let scroll = ui.input(|i| i.smooth_scroll_delta().y);
        let old = Canvas::new(rect, editor);
        let under_pointer = old.to_outline(pointer);
        editor.zoom = (editor.zoom * (scroll * 0.003).exp()).clamp(MAX_UNZOOM, MAX_ZOOM);
        editor.pan += pointer - Canvas::new(rect, editor).to_screen(under_pointer);
    }
}

fn grip_under(editor: &SectionEditor, canvas: Canvas, p: Pos2) -> Option<Grip> {
    let mut grips = vec![];
    // Handles exist only on the selected node and win over nodes they cover.
    if let Some(node) = editor.selected.filter(|i| editor.nodes[*i].h != Point::ZERO) {
        let Node { p, h } = editor.nodes[node];
        grips.push((Grip::Handle { node, ahead: true }, p + h));
        grips.push((Grip::Handle { node, ahead: false }, p - h));
    }
    grips.extend(editor.nodes.iter().enumerate().map(|(i, n)| (Grip::Node(i), n.p)));
    grips
        .into_iter()
        .map(|(grip, at)| (grip, canvas.to_screen(at).distance(p)))
        .filter(|(_, distance)| *distance < PICK_RADIUS)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(grip, _)| grip)
}

fn adjust(editor: &mut SectionEditor, ui: &Ui, response: &Response, canvas: Canvas) -> Outcome {
    // The model is rebuilt once, when the button is released. That can happen without a pointer
    // position, outside the window or when another window takes the focus.
    let released = response.drag_stopped_by(PointerButton::Primary) || !ui.input(|i| i.pointer.primary_down());
    if released && editor.dragged.take().is_some() {
        return Outcome::Changed;
    }
    let Some(pointer) = response.interact_pointer_pos() else { return Outcome::Nothing };
    if response.double_clicked() {
        return insert_at(editor, canvas, pointer);
    }
    if response.clicked() {
        let clicked = grip_under(editor, canvas, pointer).map(Grip::node);
        if editor.mode == Mode::Cut
            && let (Some(from), Some(to)) = (editor.selected, clicked)
        {
            return cut(editor, from, to);
        }
        editor.selected = clicked;
        return Outcome::Nothing;
    }
    if response.drag_started_by(PointerButton::Primary) {
        let from = ui.input(|i| i.pointer.press_origin()).unwrap_or(pointer);
        editor.dragged = grip_under(editor, canvas, from);
        if let Some(grip) = editor.dragged {
            editor.selected = Some(grip.node());
        }
    }
    if response.dragged_by(PointerButton::Primary) {
        let to = canvas.to_outline(pointer);
        match editor.dragged {
            Some(Grip::Node(i)) => editor.nodes[i].p = to,
            Some(Grip::Handle { node, ahead: true }) => editor.nodes[node].h = to - editor.nodes[node].p,
            Some(Grip::Handle { node, ahead: false }) => editor.nodes[node].h = editor.nodes[node].p - to,
            None => editor.pan += response.drag_delta(),
        }
    }
    Outcome::Nothing
}

fn insert_at(editor: &mut SectionEditor, canvas: Canvas, pointer: Pos2) -> Outcome {
    let (edge, t, distance) = nearest_on_outline(&editor.nodes, canvas.to_outline(pointer));
    let on_node = matches!(grip_under(editor, canvas, pointer), Some(Grip::Node(_)));
    if on_node || distance * canvas.scale > 2.0 * PICK_RADIUS {
        return Outcome::Nothing;
    }
    editor.selected = Some(insert_node(&mut editor.nodes, edge, t));
    Outcome::Changed
}

fn cut(editor: &mut SectionEditor, from: usize, to: usize) -> Outcome {
    editor.mode = Mode::Adjust;
    match profile::cut(&editor.nodes, from, to) {
        Some((first, second)) => {
            editor.nodes = first;
            editor.selected = None;
            Outcome::CutOff(second)
        }
        None => Outcome::BadCut,
    }
}

fn draw_with_pen(editor: &mut SectionEditor, response: &Response, canvas: Canvas) -> Outcome {
    let Some(pointer) = response.interact_pointer_pos() else { return Outcome::Nothing };
    let at = canvas.to_outline(pointer);
    let closes = editor.drawing.len() >= MIN_NODES
        && canvas.to_screen(editor.drawing[0].p).distance(pointer) < PICK_RADIUS + 2.0;
    if response.clicked() && closes {
        editor.nodes = std::mem::take(&mut editor.drawing);
        editor.mode = Mode::Adjust;
        editor.selected = None;
        return Outcome::Changed;
    }
    if response.clicked() {
        editor.drawing.push(Node::corner(at.x, at.y));
    } else if response.drag_started_by(PointerButton::Primary) {
        let from = response.ctx.input(|i| i.pointer.press_origin()).unwrap_or(pointer);
        let from = canvas.to_outline(from);
        editor.drawing.push(Node::corner(from.x, from.y));
    } else if response.dragged_by(PointerButton::Primary)
        && let Some(last) = editor.drawing.last_mut()
    {
        last.h = at - last.p;
    }
    Outcome::Nothing
}

fn draw_grid(ui: &Ui, rect: Rect, canvas: Canvas) {
    let painter = ui.painter();
    let step = [0.01, 0.05, 0.1, 0.5].into_iter().find(|s| s * canvas.scale >= 28.0).unwrap_or(1.0);
    let line = |major: bool| Stroke::new(1.0, theme::RULE.gamma_multiply(if major { 0.9 } else { 0.45 }));
    let (low, high) = (canvas.to_outline(rect.left_bottom()), canvas.to_outline(rect.right_top()));
    let lines = |from: f32, to: f32| (from / step).ceil() as i32..=(to / step).floor() as i32;
    for i in lines(low.x, high.x) {
        painter.vline(canvas.to_screen(Point::new(i as f32 * step, 0.0)).x, rect.y_range(), line(i == 0));
    }
    for i in lines(low.y, high.y) {
        painter.hline(rect.x_range(), canvas.to_screen(Point::new(0.0, i as f32 * step)).y, line(i == 0));
    }
    let text = theme::digits(ui.ctx(), format!("{step} c"));
    let corner = rect.right_bottom() - vec2(8.0, 6.0);
    painter.text(corner, Align2::RIGHT_BOTTOM, text, FontId::monospace(11.0), theme::MUTED);
}

fn draw_outline(ui: &Ui, canvas: Canvas, nodes: &[Node], color: Color32, closed: bool) {
    if nodes.len() < 2 {
        return;
    }
    let points: Vec<Point> = if closed {
        let mut points = profile::flatten(nodes);
        points.extend(points.first().copied());
        points
    } else {
        // The closing edge is not drawn yet.
        const SAMPLES: usize = 16;
        (0..nodes.len() - 1)
            .flat_map(|i| (0..=SAMPLES).map(move |k| (i, k as f32 / SAMPLES as f32)))
            .map(|(i, t)| profile::edge_at(nodes, i, t))
            .collect()
    };
    let path = points.into_iter().map(|p| canvas.to_screen(p)).collect();
    ui.painter().add(Shape::line(path, Stroke::new(1.8, color)));
}

fn draw_nodes(ui: &Ui, canvas: Canvas, nodes: &[Node], selected: Option<usize>, mark: &str) {
    let painter = ui.painter();
    for (i, node) in nodes.iter().enumerate() {
        let at = canvas.to_screen(node.p);
        theme::mark(ui, &format!("{mark} {i}"), Rect::from_center_size(at, Vec2::ZERO));
        if selected == Some(i) {
            if node.h != Point::ZERO {
                let ends = [node.p - node.h, node.p + node.h].map(|p| canvas.to_screen(p));
                painter.line_segment(ends, Stroke::new(1.0, theme::MUTED));
                for end in ends {
                    painter.circle(end, 4.0, theme::CANVAS, Stroke::new(1.5, theme::TEXT));
                }
                theme::mark(ui, "handle", Rect::from_center_size(ends[1], Vec2::ZERO));
            }
            painter.circle_filled(at, 5.0, theme::TEXT);
        } else {
            painter.circle(at, 3.5, theme::ACCENT, Stroke::new(1.0, theme::CANVAS));
        }
    }
}

fn draw_status(app: &Studio, ui: &Ui, rect: Rect) {
    let l = app.lang;
    let Some(editor) = &app.section_editor else { return };
    let text = match editor.mode {
        Mode::Pen if editor.drawing.is_empty() => l.t("İlk noktayı koyun", "Place the first point").to_string(),
        Mode::Pen => l.t("Kapatmak için ilk noktaya tıklayın", "Click the first point to close").to_string(),
        Mode::Cut => l.t("Kesilecek ikinci düğüme tıklayın", "Click the second node of the cut").to_string(),
        Mode::Adjust => {
            let insert = l.t("çift tıkla: düğüm ekle", "double-click: insert node");
            let nodes = l.t("düğüm", "nodes");
            match thickness(&profile::flatten(&editor.nodes)) {
                Some((t, x)) => l.digits(format!(
                    "{} {nodes} · {} {} (x = {x:.2} c) · {insert}",
                    editor.nodes.len(),
                    l.t("kalınlık", "thickness"),
                    l.percent(t * 100.0, 1)
                )),
                None => insert.to_string(),
            }
        }
    };
    let corner = rect.left_bottom() + vec2(8.0, -6.0);
    ui.painter().text(corner, Align2::LEFT_BOTTOM, text, FontId::proportional(12.0), theme::MUTED);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inserted_nodes_barely_change_the_outline() {
        let nodes = Profile::Naca("2412".into()).nodes();
        let before = profile::area(&profile::flatten(&nodes)).abs();
        for edge in 0..nodes.len() {
            let mut edited = nodes.clone();
            assert_eq!(insert_node(&mut edited, edge, 0.5), edge + 1);
            let after = profile::area(&profile::flatten(&edited)).abs();
            assert!((after / before - 1.0).abs() < 0.02, "edge {edge}: {before} {after}");
        }
    }

    #[test]
    fn deleting_a_held_node_lets_go_of_it() {
        let mut editor = SectionEditor::new(0, Section::Root, &Profile::Naca("2412".into()));
        let last = editor.nodes.len() - 1;
        (editor.selected, editor.dragged) = (Some(last), Some(Grip::Node(last)));
        assert!(editor.delete_node());
        assert!(editor.dragged.is_none() && editor.selected.is_none() && editor.nodes.len() == last);
    }

    #[test]
    fn nearest_edge() {
        let square = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(x, y)| Node::corner(x, y));
        let (edge, t, distance) = nearest_on_outline(&square, Point::new(1.1, 0.5));
        assert!(edge == 1 && (t - 0.5).abs() < 0.05 && (distance - 0.1).abs() < 1e-3);
    }

    #[test]
    fn thickness_of_a_known_section() {
        let (t, x) = thickness(&Profile::Naca("0012".into()).outline()).unwrap();
        assert!((t - 0.12).abs() < 0.002 && (x - 0.3).abs() < 0.03, "{t} {x}");
    }

    #[test]
    fn corners_toggle() {
        let mut nodes = Profile::Naca("0012".into()).nodes();
        nodes[2].h = Point::ZERO;
        toggle_corner(&mut nodes, 2);
        assert!(nodes[2].h != Point::ZERO);
        toggle_corner(&mut nodes, 2);
        assert!(nodes[2].h == Point::ZERO);
    }
}

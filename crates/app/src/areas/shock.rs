//! Faster than sound: a page of its own in place of the tunnel, with a flow of its own. Simple bodies, their shocks live, and
//! the exact answer beside every number that has one.

use crate::{
    panels::bars,
    shell::{
        app::Studio,
        theme::{self, DEGREES, PLAIN, Unit},
    },
};
use k3d_aero::{rocket::Nose, supersonic as exact};
use k3d_core::{
    analysis::supersonic::{self, Answers, Body, Case, MACHS, Pair, SHOWN, TALL, WIDE},
    text::Lang,
};
use k3d_gas::{Gas, Look, Picture, Shade};
use eframe::{egui::*, egui_wgpu::RenderState};
use serde_json::{Value, json};
use std::{
    sync::mpsc,
    time::{Duration, Instant},
};

/// Cells over the height that is calculated, and on a slow card.
const ROWS: [u32; 2] = [736, 368];
/// Steps of the flow in one frame: as many as the card finishes until the next one, within these limits.
const PACE: std::ops::RangeInclusive<f32> = 4.0..=160.0;
/// A card that does not come beyond this many in so many frames gets fewer cells, or a shock would take minutes to form.
const SLOW: f32 = 12.0;
const PATIENCE: u32 = 40;
const PERCENT_OF_CHORD: Unit = Unit { suffix: "%", decimals: 0, logarithmic: false };

/// The names under which the start screen and the menu know the bodies.
pub const SCENES: [&str; 5] = ["shock wedge", "shock cone", "shock sphere", "shock rocket", "shock section"];

struct Flow {
    gas: Gas,
    picture: Picture,
    texture: TextureId,
    /// The one that is drawn now.
    case: Case,
    /// `Gas::time` at the last change.
    since: f32,
    /// Hears when the steps on their way through the card are done.
    sent: Option<mpsc::Receiver<()>>,
    /// Steps per frame.
    pace: f32,
    /// Whether the last ones were not done a frame later, and for how many frames the card has been slow.
    late: bool,
    behind: u32,
    asked: Instant,
    answers: Option<Answers>,
}

pub struct ShockPage {
    case: Case,
    shade: Shade,
    running: bool,
    /// Index into `ROWS`.
    coarse: usize,
    /// The rocket of the scene, whatever becomes of it, in place of a nose alone.
    own: bool,
    flow: Option<Flow>,
}

impl Default for ShockPage {
    fn default() -> Self {
        ShockPage { case: Case::default(), shade: Shade::Shocks, running: true, coarse: 0, own: false, flow: None }
    }
}

/// From the start screen or the menu. Returns whether the name is one of these.
pub fn open(app: &mut Studio, name: &str) -> bool {
    let Some(i) = SCENES.iter().position(|s| *s == name) else { return false };
    app.shock_page.case.body = Body::ALL[i];
    (app.panels.shock, app.panels.start) = (true, false);
    true
}

/// The rocket of the scene, without its fins.
pub fn open_rocket(app: &mut Studio, mach: f32) {
    let page = &mut app.shock_page;
    page.own = true;
    (page.case.body, page.case.mach) = (Body::Rocket, mach.clamp(*MACHS.start(), *MACHS.end()));
    (app.panels.shock, app.panels.start, app.panels.analysis) = (true, false, false);
}

/// Take over the shape of the rocket of the scene, or go back to the nose alone.
fn follow_scene(app: &mut Studio) {
    let rocket = super::rocket::report(app).map(|r| r.rocket).filter(|r| r.check().is_ok());
    let page = &mut app.shock_page;
    let c = &mut page.case;
    match rocket.filter(|_| page.own && c.body == Body::Rocket) {
        Some(r) => {
            let real = Case::of_rocket(&r, c.mach);
            (c.nose, c.slender, c.whole) = (real.nose, real.slender, real.whole);
        }
        None => c.whole = None,
    }
}

pub fn is_current(app: &Studio, name: &str) -> bool {
    app.panels.shock && SCENES.iter().position(|s| *s == name).is_some_and(|i| Body::ALL[i] == app.shock_page.case.body)
}

impl Flow {
    fn new(window: &RenderState, case: Case, rows: u32) -> Flow {
        let grid = case.grid(rows);
        let mut gas = Gas::new(&window.device, &window.queue, grid, case.symmetry(), case.mach);
        gas.set_body(case.depths(&grid));
        let picture = Picture::new(&window.device, [16, 16]);
        let texture = window.renderer.write().register_native_texture(&window.device, &picture.view, wgpu::FilterMode::Linear);
        Flow { gas, picture, texture, case, since: 0.0, sent: None, pace: 10.0, late: false, behind: 0, asked: Instant::now(), answers: None }
    }

    fn change(&mut self, case: Case) {
        if case == self.case {
            return;
        }
        if !case.same_shape(&self.case) {
            self.gas.set_body(case.depths(&self.gas.grid));
        }
        if case.mach != self.case.mach {
            self.gas.set_mach(case.mach);
        }
        (self.case, self.since, self.answers) = (case, self.gas.time, None);
    }

    /// How many times the slowest wave could have crossed the picture since the last change.
    fn crossings(&self) -> f32 {
        (self.gas.time - self.since) * (self.case.mach - 1.0) / WIDE
    }

    fn is_settled(&self) -> bool {
        self.crossings() > 2.5
    }

    /// Behind a blunt body the flow never comes to rest.
    fn may_rest(&self) -> bool {
        !(matches!(self.case.body, Body::Sphere | Body::Section) || self.case.base().is_some()) && self.is_settled()
    }

    /// Advance as far as the card can in its share of a frame. Returns whether the flow goes on.
    fn advance(&mut self, window: &RenderState) -> bool {
        if let Some(done) = &self.sent {
            if done.try_recv() == Err(mpsc::TryRecvError::Empty) {
                self.late = true;
                return true;
            }
            self.sent = None;
            self.behind = if self.pace < SLOW { self.behind + 1 } else { 0 };
            self.pace = (self.pace * if self.late { 0.7 } else { 1.1 }).clamp(*PACE.start(), *PACE.end());
            self.late = false;
        }
        if self.may_rest() {
            return false;
        }
        let mut encoder = window.device.create_command_encoder(&Default::default());
        self.gas.run(&mut encoder, self.pace as u32);
        window.queue.submit([encoder.finish()]);
        let (tell, done) = mpsc::channel();
        window.queue.on_submitted_work_done(move || {
            let _ = tell.send(());
        });
        self.sent = Some(done);
        true
    }

    /// Numbers from the flow, a few times a second.
    fn measure(&mut self, moving: bool) {
        if let Some(s) = self.gas.take() {
            if s.is_sound() {
                // Before that they are half those of the flow before.
                if self.crossings() > 0.8 {
                    self.answers = Some(self.case.measure(&s));
                }
            } else {
                self.gas.restart();
                self.since = 0.0;
            }
        }
        if (moving || self.answers.is_none()) && self.asked.elapsed() > Duration::from_millis(250) {
            self.asked = Instant::now();
            self.gas.ask();
        }
    }
}

/// Before the window is drawn. Returns whether another frame is wanted soon.
fn follow(app: &mut Studio) -> bool {
    let window = app.render_state().clone();
    let page = &mut app.shock_page;
    let slow = page.flow.as_ref().is_some_and(|f| page.coarse == 0 && f.behind > PATIENCE);
    if slow {
        page.coarse = 1;
    }
    let rows = ROWS[page.coarse];
    if !page.flow.as_ref().is_some_and(|f| f.case.fits(&page.case) && f.gas.grid == page.case.grid(rows)) {
        if let Some(old) = page.flow.take() {
            window.renderer.write().free_texture(&old.texture);
        }
        page.flow = Some(Flow::new(&window, page.case, rows));
    }
    let Some(flow) = &mut page.flow else { return false };
    flow.change(page.case);
    let _ = window.device.poll(wgpu::PollType::Poll);
    let moving = page.running && flow.advance(&window);
    flow.measure(moving);
    moving || flow.answers.is_none()
}

/// In place of the tunnel and its panels.
pub fn show(app: &mut Studio, ui: &mut Ui) {
    follow_scene(app);
    let again = follow(app);
    let bar = theme::frame();
    Panel::top("shock bar").exact_size(46.0).frame(bar).show(ui, |ui| bars::small(app, ui));
    Panel::left("shock left").exact_size(theme::SIDE_PANEL_WIDTH).resizable(false).frame(bar).show(ui, |ui| {
        ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| controls(app, ui));
    });
    Panel::right("shock right").exact_size(theme::SIDE_PANEL_WIDTH).resizable(false).frame(bar).show(ui, |ui| {
        ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| numbers(app, ui));
    });
    CentralPanel::default().frame(Frame::NONE).show(ui, |ui| picture(app, ui));
    if again {
        ui.ctx().request_repaint();
    }
}

fn name(body: Body, l: Lang) -> &'static str {
    match body {
        Body::Wedge => l.t("Kama", "Wedge"),
        Body::Cone => l.t("Koni", "Cone"),
        Body::Sphere => l.t("Küre", "Sphere"),
        Body::Rocket => l.t("Roket", "Rocket"),
        Body::Section => l.t("Kanat kesiti", "Wing section"),
    }
}

/// What to look for.
fn story(case: &Case, l: Lang) -> &'static str {
    match case.body {
        Body::Rocket if case.whole.is_some() => l.t(
            "Senin roketin, kanatçıksız: bu akış bir eksen çevresinde dönel hesaplanır. Burunda bir şok, gövdeye geçişte genişleme; arkada hava tabanın ardına döner ve ikinci bir şokla düzelir.",
            "Your rocket without its fins: this flow is calculated around an axis. A shock at the nose, an expansion where the body begins; at the end the air turns in behind the base and a second shock straightens it.",
        ),
        Body::Wedge => l.t(
            "Hava kamadan önceden haber alamaz: uçta birden döner. O dönüş çizgisi şok dalgasıdır. Hız arttıkça şok geriye yatar.",
            "The air has no warning of the wedge and turns all at once at its tip. That line is the shock. The faster, the further it leans back.",
        ),
        Body::Cone => l.t(
            "Aynı açılı kamadan daha zayıf bir şok: hava koninin çevresine yayılacak yer bulur.",
            "A weaker shock than that of a wedge with the same angle: around a cone the air has room to spread.",
        ),
        Body::Sphere => l.t(
            "Küt cisimde şok yapışamaz, önünde durur. Arkasındaki hava ses altıdır ve çok ısınır: uzay kapsülleri bu yüzden küttür.",
            "At a blunt body the shock cannot touch, it stands ahead. The air behind it is slower than sound and very hot; that is why space capsules are blunt.",
        ),
        Body::Rocket => l.t(
            "Burun uzadıkça şok zayıflar ve dalga sürüklemesi hızla düşer. Uzunluğu değiştirip sağdaki sayıya bak.",
            "The longer the nose, the weaker the shock and the smaller the wave drag. Change its length and watch the number on the right.",
        ),
        Body::Section if case.round => l.t(
            "Ses altı için yapılmış yuvarlak burun, ses üstünde önünde güçlü bir şok taşır: sürüklemesi sivri kesitten kat kat fazladır.",
            "A round nose made for slow flight carries a strong shock ahead of it: many times the drag of a sharp section.",
        ),
        Body::Section => l.t(
            "Önde iki şok, ortada genişleme yelpazesi, arkada yine iki şok. Sürtünme olmasa bile sürükleme var: dalga sürüklemesi.",
            "Two shocks in front, a fan of expansion in the middle, two shocks behind. Even without friction there is drag: wave drag.",
        ),
    }
}

fn controls(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let has_rocket = app.scene().is_led_by_rocket();
    let page = &mut app.shock_page;
    let c = &mut page.case;
    ui.spacing_mut().item_spacing.y = 5.0;
    theme::caption(ui, l.t("Hız", "Speed"));
    theme::slider(ui, "Mach", &mut c.mach, MACHS, PLAIN);
    let w = supersonic::wind(c.mach);
    theme::note(ui, &l.digits(format!("{:.0} m/s, {:.0} km/{}", w.metres_per_second, 3.6 * w.metres_per_second, l.t("sa", "h"))));
    theme::caption(ui, l.t("Cisim", "Body"));
    ui.horizontal_wrapped(|ui| {
        for body in Body::ALL {
            if theme::toggle(ui, c.body == body, name(body, l)).clicked() {
                c.body = body;
            }
        }
    });
    ui.add_space(2.0);
    match c.body {
        Body::Wedge | Body::Cone => {
            let help = l.t("Yüzey ile rüzgâr arasındaki açı.", "Between the skin and the wind.");
            ui.scope(|ui| theme::slider(ui, l.t("Yarım açı", "Half angle"), &mut c.angle, 3.0..=40.0, DEGREES)).response.on_hover_text(help);
        }
        Body::Sphere => {}
        Body::Rocket => {
            if has_rocket {
                let help = l.t("Tüneldeki roketin gövdesi, burundan arkasına.", "The body of the rocket in the tunnel, from its nose to its end.");
                if theme::toggle(ui, page.own, l.t("Sahnedeki roket", "Rocket of the scene")).on_hover_text(help).clicked() {
                    page.own ^= true;
                }
            }
            if let Some(w) = c.whole {
                theme::row(ui, l.t("Burun boyu / çap", "Nose length / dia."), format!("{:.1}", c.slender));
                theme::row(ui, l.t("Boy / çap", "Length / dia."), format!("{:.1}", w.long));
            } else {
                ui.horizontal(|ui| {
                    for (nose, text) in [(Nose::Cone, l.t("Koni burun", "Conical")), (Nose::Ogive, l.t("Ojiv", "Ogive")), (Nose::Ellipse, l.t("Elips", "Elliptic"))] {
                        if theme::toggle(ui, c.nose == nose, text).clicked() {
                            c.nose = nose;
                        }
                    }
                });
                let help = l.t("Burnun boyu, çapın katı olarak.", "Length of the nose in diameters.");
                ui.scope(|ui| theme::slider(ui, l.t("Boy / çap", "Length / dia."), &mut c.slender, 1.0..=6.0, PLAIN)).response.on_hover_text(help);
            }
        }
        Body::Section => {
            ui.horizontal(|ui| {
                for (round, text) in [(false, l.t("Çift kama", "Double wedge")), (true, l.t("Yuvarlak burun", "Round nose"))] {
                    if theme::toggle(ui, c.round == round, text).clicked() {
                        c.round = round;
                    }
                }
            });
            theme::slider(ui, l.t("Kalınlık", "Thickness"), &mut c.thickness, 3.0..=18.0, PERCENT_OF_CHORD);
            theme::slider(ui, l.t("Hücum açısı", "Angle of attack"), &mut c.alpha, -8.0..=8.0, DEGREES);
        }
    }
    theme::caption(ui, l.t("Renkler", "Colours"));
    ui.horizontal_wrapped(|ui| {
        for (shade, text) in [
            (Shade::Shocks, l.t("Şok", "Shocks")),
            (Shade::Mach, l.t("Mach sayısı", "Mach number")),
            (Shade::Pressure, l.t("Basınç", "Pressure")),
            (Shade::Temperature, l.t("Sıcaklık", "Temperature")),
            (Shade::Entropy, l.t("Entropi", "Entropy")),
        ] {
            if theme::toggle(ui, page.shade == shade, text).clicked() {
                page.shade = shade;
            }
        }
    });
    ui.add_space(8.0);
    ui.horizontal(|ui| {
        let text = if page.running { l.t("Duraklat", "Pause") } else { l.t("Sürdür", "Resume") };
        if theme::button(ui, text).clicked() {
            page.running ^= true;
        }
        let help = l.t("Cisim sanki yeni belirmiş gibi: şokun oluşmasını izle.", "As if the body had just appeared: watch the shock form.");
        if theme::button(ui, l.t("Baştan", "Restart")).on_hover_text(help).clicked()
            && let Some(flow) = &mut page.flow
        {
            flow.gas.restart();
            (flow.since, flow.answers) = (0.0, None);
            page.running = true;
        }
    });
    ui.add_space(6.0);
    ui.separator();
    ui.label(story(&page.case, l));
}

/// A number of the flow, and below it the exact one.
fn pair(ui: &mut Ui, l: Lang, title: &str, p: Pair, source: &str, write: &dyn Fn(f64) -> String, help: &str) {
    if p.exact.is_none() && p.measured.is_none() {
        return;
    }
    ui.add_space(6.0);
    let block = ui.scope(|ui| {
        theme::number(ui, title, p.measured.map_or("…".into(), write));
        match p.exact {
            Some(e) => {
                let text = l.digits(format!("{source} {}", write(e)));
                ui.label(RichText::new(text).size(12.0).color(theme::ACCENT));
            }
            None => drop(theme::note(ui, l.t("yalnız akıştan, kesin formülü yok", "from the flow alone, there is no exact formula"))),
        }
    });
    if !help.is_empty() {
        block.response.on_hover_text(help);
    }
}

fn numbers(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let page = &app.shock_page;
    let case = &page.case;
    let flow = page.flow.as_ref();
    let a = flow.and_then(|f| f.answers).unwrap_or_else(|| case.exact());
    theme::caption(ui, l.t("Ölçümler", "Measurements"));
    let degrees = |v: f64| format!("{v:.1}°");
    let times = |v: f64| format!("{v:.2} ×");
    let coefficient = |v: f64| format!("{v:.4}");
    let exact = l.t("kesin kuram", "exact theory");
    if let Some(steepest) = a.detached {
        ui.label(RichText::new(l.t("Şok uçtan koptu", "The shock has left the tip")).size(19.0).color(theme::WARNING));
        theme::note(ui, &l.digits(match l {
            Lang::Turkish => format!("Bu hızda yarım açı en çok {steepest:.1}° iken şok uca yapışık kalır. Açıyı küçült ya da hızlan."),
            Lang::English => format!("At this speed it touches the tip up to a half angle of {steepest:.1}°. Make the angle smaller or fly faster."),
        }));
    }
    if a.escaped {
        theme::warning(ui, l.t(
            "Şok resmin önünden çıktı: bu hız bu cisim için fazla düşük. Görüntü yalnız fikir verir.",
            "The shock has left the picture in front: this speed is too low for this body. The picture gives an idea only.",
        ));
    }
    pair(ui, l, l.t("Şok açısı", "Shock angle"), a.shock, exact, &degrees, l.t("Şok çizgisi ile rüzgâr arasında.", "Between the shock and the wind."));
    pair(ui, l, l.t("Yüzeyde basınç", "Pressure on the skin"), a.pressure, exact, &times, l.t("Öndeki havanın basıncının katı.", "Times the pressure of the air ahead."));
    pair(ui, l, l.t("Şokun uzaklığı / yarıçap", "Shock distance / radius"), a.distance, l.t("Billig'in formülü", "formula of Billig"), &|v| format!("{v:.2}"), l.t("Formül ölçümlere uydurulmuştur, kesin çözüm değildir.", "The formula is a fit to measurements, not an exact solution."));
    pair(ui, l, l.t("Burunda basınç", "Pressure in front"), a.front, exact, &times, l.t("Havanın durduğu noktada, öndeki basıncın katı.", "Where the air comes to rest, times the pressure ahead."));
    if case.body == Body::Section {
        pair(ui, l, l.t("Kaldırma, cl", "Lift, cl"), a.lift, exact, &coefficient, "");
    }
    let over = if case.body == Body::Rocket {
        l.t("Yalnız burnun, ön kesit alanına göre. Sürtünme ve taban yok.", "Of the nose alone, over the frontal area. Without friction and base.")
    } else {
        l.t("Veterin birim alanına göre. Sürtünme yok.", "Over the chord. Without friction.")
    };
    pair(ui, l, l.t("Dalga sürüklemesi, CD", "Wave drag, CD"), a.drag, exact, &coefficient, over);
    if a.tail.is_some() {
        pair(ui, l, l.t("Kuyruk konisi, CD", "Tail cone, CD"), Pair { measured: a.tail, exact: None }, "", &coefficient, l.t("Daralan arkada basınç düşer ve geriye çeker.", "The pressure falls at the narrowing end and pulls back."));
    }
    if case.whole.is_some() {
        whole_drag(app, ui);
    }
    ui.add_space(10.0);
    ui.separator();
    let w = supersonic::wind(case.mach);
    theme::row(ui, l.t("Mach açısı", "Mach angle"), format!("{:.1}°", w.mach_angle)).on_hover_text(l.t("En zayıf dalganın açısı. Hiçbir şok bundan daha yatık olamaz.", "Of the weakest wave. No shock can lean further back."));
    if let Some(m) = a.skin_mach {
        theme::row(ui, l.t("Yüzeyde Mach", "Mach on the skin"), format!("{m:.2}"));
    }
    theme::row(ui, l.t("Duran havanın sıcaklığı", "Air brought to rest"), format!("{:.0} °C", w.stopped)).on_hover_text(l.t("15 °C'lik havada, burnun ucunda.", "At the very tip, in air of 15 °C."));
    ui.add_space(6.0);
    let state = match flow {
        Some(f) if !f.is_settled() => l.t("Akış oturuyor…", "The flow is settling…"),
        Some(_) => l.t("Akış oturdu", "The flow has settled"),
        None => "",
    };
    theme::note(ui, state);
    ui.add_space(6.0);
    theme::note(ui, l.t(
        "Sürtünmesiz hava: sınır tabaka, gerçek iz ve taban sürüklemesi yok. Kesiti sonsuz uzun kama ve kanat, dönel koni, küre ve roket.",
        "Air without friction: no boundary layer, no real wake, no drag of a base. Wedge and section are endless across the picture; cone, sphere and rocket are round.",
    ));
}

/// The whole drag of the rocket at this speed, which this flow alone cannot give.
fn whole_drag(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let air = k3d_aero::rotor::Air::default();
    let state = super::rocket::report(app).and_then(|r| r.rocket.at(f64::from(app.shock_page.case.mach) * air.sound, &air).ok());
    let Some(d) = state.map(|s| s.drag) else { return };
    ui.add_space(6.0);
    let block = ui.scope(|ui| {
        theme::number(ui, l.t("Tüm sürükleme, CD", "All of the drag, CD"), format!("{:.3}", d.total()));
        ui.label(RichText::new(l.t("hızlı hesap", "fast analysis")).size(12.0).color(theme::ACCENT));
    });
    let help = format!(
        "{} {:.3}\n{} {:.3}\n{} {:.3}\n{} {:.3}",
        l.t("Burun ve kuyruk:", "Nose and tail:"), d.nose + d.tail,
        l.t("Sürtünme:", "Friction:"), d.friction(),
        l.t("Kanatçık basıncı:", "Pressure on the fins:"), d.fins,
        l.t("Taban, motor sönük:", "Base, motor off:"), d.base,
    );
    block.response.on_hover_text(l.digits(help));
}

/// Entropy that counts as none: more than the rounding of the numbers makes, less than the weakest shock worth seeing.
const QUIET: f32 = 1e-4;

/// Ends of the scale: value, and as it is written.
fn scale(case: &Case, shade: Shade) -> [f32; 2] {
    let m = case.mach;
    match shade {
        Shade::Shocks => [0.0, 1.0],
        Shade::Mach => [0.0, 1.25 * m],
        Shade::Pressure => {
            let exact = case.exact();
            let or = |exact: Option<f64>, or: f32| exact.map_or(or, |v| v as f32);
            let most = match case.body {
                Body::Sphere => 0.7 * or(exact.front.exact, 5.0),
                Body::Wedge | Body::Cone => 1.25 * or(exact.pressure.exact, 1.0 + 0.8 * m * m),
                Body::Rocket | Body::Section => 1.0 + 0.35 * m,
            };
            [if matches!(case.body, Body::Wedge | Body::Cone) { 0.8 } else { 0.2 }, most]
        }
        Shade::Temperature => [0.6, 1.0 + 0.2 * m * m],
        // Up to a shock across the flow, the strongest there is.
        Shade::Entropy => [QUIET, exact::shock_entropy(f64::from(m)) as f32],
    }
}

fn picture(app: &mut Studio, ui: &mut Ui) {
    let (rect, _) = ui.allocate_exact_size(ui.available_size(), Sense::hover());
    theme::mark(ui, "shock picture", rect);
    let window = app.render_state().clone();
    let (l, page) = (app.lang, &mut app.shock_page);
    let Some(flow) = &mut page.flow else { return };
    let pixels = rect.size() * ui.pixels_per_point();
    if flow.picture.resize(&window.device, [pixels.x as u32, pixels.y as u32]) {
        window.renderer.write().update_egui_texture_from_wgpu_texture(&window.device, &flow.picture.view, wgpu::FilterMode::Linear, flow.texture);
    }
    // Fill the room; what does not fit is cut off above and below, or behind.
    let pixel = (WIDE / pixels.x).min(SHOWN / pixels.y);
    let tall = pixels.y * pixel;
    let middle = if flow.gas.symmetry == k3d_gas::Symmetry::Open { 0.5 * TALL } else { 0.0 };
    let ends = scale(&flow.case, page.shade);
    let look = Look { shade: page.shade, corner: [flow.case.left().min(WIDE - pixels.x * pixel).max(0.0), middle - 0.5 * tall], pixel, scale: ends };
    let mut encoder = window.device.create_command_encoder(&Default::default());
    flow.picture.draw(&window.device, &window.queue, &mut encoder, &flow.gas, &look);
    window.queue.submit([encoder.finish()]);
    let whole = Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0));
    ui.painter().image(flow.texture, rect, whole, Color32::WHITE);
    let title = match page.shade {
        Shade::Shocks => return,
        Shade::Mach => l.t("Mach sayısı", "Mach number"),
        Shade::Pressure => l.t("Basınç / öndeki", "Pressure / ahead"),
        Shade::Temperature => l.t("Sıcaklık / öndeki", "Temperature / ahead"),
        Shade::Entropy => return entropy_key(ui, rect, ends, l),
    };
    let numbers = [0.0, 0.5, 1.0].map(|t| format!("{:.1}", ends[0] + t * (ends[1] - ends[0])));
    key(ui, rect, 52.0, title, numbers, l);
}

/// The colours of `picture.wgsl`.
const RAMP: [[u8; 3]; 5] = [[23, 33, 92], [33, 107, 184], [82, 189, 168], [237, 204, 92], [219, 69, 46]];
const BELOW_ZERO: Color32 = Color32::from_rgb(204, 92, 219);

/// The entropy as what is lost by it: the share of the total pressure.
fn entropy_key(ui: &Ui, rect: Rect, ends: [f32; 2], l: Lang) {
    let numbers = [0.0, 0.5, 1.0].map(|t| {
        let lost = -100.0 * (-ends[0] * (ends[1] / ends[0]).powf(t)).exp_m1();
        let text = if lost < 0.1 { format!("{lost:.2}") } else if lost < 10.0 { format!("{lost:.1}") } else { format!("{lost:.0}") };
        match l {
            Lang::Turkish => format!("%{text}"),
            Lang::English => format!("{text}%"),
        }
    });
    let place = key(ui, rect, 70.0, l.t("Entropi: toplam basınç kaybı", "Entropy: loss of total pressure"), numbers, l);
    let row = place.left_bottom() + vec2(9.0, -12.0);
    ui.painter().rect_filled(Rect::from_center_size(row + vec2(4.0, 0.0), vec2(8.0, 8.0)), 1.0, BELOW_ZERO);
    ui.painter().text(row + vec2(14.0, 0.0), Align2::LEFT_CENTER, l.t("sıfırın altı: hesap hatası", "below zero: numerical error"), FontId::proportional(12.0), theme::MUTED);
    ui.interact(place, ui.scope_id().with("entropy key"), Sense::hover()).on_hover_text(l.t(
        "Havanın içinden geçtiği şoklarda geri gelmez biçimde kaybettiği basınç. Bu akışta sürtünme olmadığı için entropiyi yalnız şok artırır; genişleme artırmaz. Ölçek logaritmiktir, sağ ucu bu hızdaki dik şoktur.\n\nSivri uçlu bir cismin yüzeyine yapışık renkli şerit gerçek değildir: hücreler ucu küt görür. Hücreler inceldikçe incelir.",
        "What the air has lost for good in the shocks it came through. There is no friction in this flow, so only a shock adds entropy; an expansion does not. The scale is logarithmic and ends at a shock straight across the flow at this speed.\n\nThe coloured band on the skin behind a sharp tip is not real: the cells see the tip as a blunt one. It gets thinner with finer cells.",
    ));
}

/// Returns the place that it takes.
fn key(ui: &Ui, rect: Rect, high: f32, title: &str, numbers: [String; 3], l: Lang) -> Rect {
    let place = Rect::from_min_size(rect.right_top() + vec2(-226.0, 12.0), vec2(212.0, high));
    let p = ui.painter();
    p.rect_filled(place, 5.0, theme::PANEL.gamma_multiply(0.9));
    let font = FontId::proportional(12.0);
    p.text(place.min + vec2(9.0, 5.0), Align2::LEFT_TOP, title, font.clone(), theme::TEXT);
    let bar = Rect::from_min_size(place.min + vec2(9.0, 23.0), vec2(194.0, 7.0));
    let mut mesh = Mesh::default();
    for (i, c) in RAMP.iter().enumerate() {
        let (x, color) = (bar.left() + bar.width() * i as f32 / 4.0, Color32::from_rgb(c[0], c[1], c[2]));
        mesh.colored_vertex(pos2(x, bar.top()), color);
        mesh.colored_vertex(pos2(x, bar.bottom()), color);
        if i > 0 {
            let n = 2 * i as u32;
            mesh.add_triangle(n - 2, n - 1, n);
            mesh.add_triangle(n - 1, n, n + 1);
        }
    }
    p.add(Shape::mesh(mesh));
    for ((t, align), text) in [(0.0, Align2::LEFT_TOP), (0.5, Align2::CENTER_TOP), (1.0, Align2::RIGHT_TOP)].into_iter().zip(numbers) {
        p.text(pos2(bar.left() + t * bar.width(), bar.bottom() + 3.0), align, l.digits(text), font.clone(), theme::MUTED);
    }
    place
}

/// For test scripts.
pub fn is_busy(app: &Studio) -> bool {
    app.panels.shock && app.shock_page.flow.as_ref().is_none_or(|f| !f.is_settled() || f.answers.is_none())
}

pub fn state(app: &Studio) -> Value {
    if !app.panels.shock {
        return Value::Null;
    }
    let page = &app.shock_page;
    let numbers = page.flow.as_ref().and_then(|f| f.answers).map(|a| {
        let p = |p: Pair| json!([p.measured, p.exact]);
        json!({ "shock": p(a.shock), "pressure": p(a.pressure), "distance": p(a.distance), "front": p(a.front), "drag": p(a.drag), "tail": a.tail, "lift": p(a.lift), "detached": a.detached, "escaped": a.escaped })
    });
    json!({
        "body": format!("{:?}", page.case.body), "mach": page.case.mach, "numbers": numbers,
        "pace": page.flow.as_ref().map(|f| f.pace), "time": page.flow.as_ref().map(|f| f.gas.time), "rows": ROWS[page.coarse],
    })
}

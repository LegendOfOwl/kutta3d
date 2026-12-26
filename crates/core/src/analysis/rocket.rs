//! The fast analysis of the rocket in the scene, and what to know before trusting it. It takes microseconds, so whoever needs it asks for it anew
//! and nothing can be late.

use k3d_aero::{
    rocket::{FAST, Flight, Grounded, Launch, MAX_ANGLE, MAX_MACH, Moment, Motor, Nose, ONE_CALIBRE, Problem, Rocket, SUBSONIC, SUPERSONIC, State, Verdict, allowance},
    rotor::Air,
};
use k3d_geom::{
    rocket::RocketParams,
    scene::{Scene, attitude},
};
use crate::text::Lang;
use glam::{Vec3, Vec4};

/// Drag over speed starts here, m/s: slower than a rocket flies.
const SLOWEST: f64 = 10.0;

#[derive(Clone, Debug)]
pub struct RocketReport {
    /// In the scene.
    pub(crate) object: usize,
    /// In metres.
    pub rocket: Rocket,
    /// Centre of gravity from the tip of the nose, metres; and kilograms.
    pub gravity: f64,
    pub mass: f64,
    /// Metres of a unit of the object.
    pub(crate) metres: f64,
    /// Between the axis and the wind, degrees.
    pub angle: f64,
    pub state: Result<State, Problem>,
    pub start: Launch,
    pub motor: Motor,
}

impl RocketReport {
    /// Of a scene that a rocket leads, with its real length and speed.
    pub fn of(scene: &Scene, real_length: f32, speed: f32, alpha: f32, beta: f32) -> Option<Self> {
        let (object, p, pose) = scene.main_rocket().filter(|_| scene.is_led_by_rocket())?;
        let metres = f64::from(crate::analysis::rotor::metres(real_length, p.full_length()));
        let axis = (attitude(alpha, beta, Vec3::ZERO) * pose.matrix()).transform_vector3(Vec3::X).normalize_or_zero();
        let rocket = p.rocket(metres);
        let speed = f64::from(speed);
        Some(RocketReport {
            object,
            rocket,
            gravity: f64::from(p.cg) * metres,
            mass: f64::from(p.mass),
            metres,
            angle: f64::from(axis.x.clamp(-1.0, 1.0)).acos().to_degrees(),
            state: rocket.at(speed, &Air::default()),
            start: p.launch(metres),
            motor: p.launch.motor(),
        })
    }

    /// Nothing near and no wing: the only case in which the numbers are those of the picture.
    pub fn is_alone(scene: &Scene) -> bool {
        scene.is_led_by_rocket() && !scene.ground && scene.objects.iter().filter(|o| o.visible && o.shape.is_solid()).count() == 1
    }

    /// Whether the centre of gravity can be where it was entered.
    pub(crate) fn is_balanced(&self) -> bool {
        (0.0..=self.rocket.length * (1.0 + 1e-6)).contains(&self.gravity)
    }

    fn margin_at(&self, degrees: f64) -> Option<f64> {
        let s = self.state.as_ref().ok().filter(|_| self.is_balanced())?;
        s.lift.margin(self.gravity, self.rocket.diameter, degrees)
    }

    /// From the centre of gravity back to the centre of pressure at zero angle, in calibres.
    pub fn margin(&self) -> Option<f64> {
        self.margin_at(0.0)
    }

    pub fn verdict(&self) -> Option<Verdict> {
        let mach = self.state.as_ref().ok()?.mach;
        self.margin().map(|m| Verdict::of(m, mach))
    }

    /// Centre of pressure from the tip of the nose at the present angle, metres. None beyond the range.
    pub fn centre(&self) -> Option<f64> {
        self.state.as_ref().ok()?.lift.at(self.angle).map(|(_, x)| x)
    }

    /// Lift coefficient at an angle, across the wind.
    pub fn lift_at(&self, degrees: f64) -> Option<f64> {
        let s = self.state.as_ref().ok()?;
        let (sin, cos) = degrees.to_radians().sin_cos();
        s.lift.at(degrees).map(|(cn, _)| cn * cos - s.drag.total() * sin)
    }

    pub fn drag_newtons(&self) -> Option<f64> {
        self.state.as_ref().ok().map(|s| s.drag.total() * self.rocket.area() * s.dynamic_pressure())
    }

    /// Speed, friction, friction and pressure, all of the drag.
    pub fn drag_over_speed(&self) -> Vec<[f64; 4]> {
        const N: usize = 40;
        let air = Air::default();
        // As far as slow flight goes, or well beyond the present speed.
        let now = self.state.as_ref().map_or(0.0, |s| s.mach);
        let fastest = SUBSONIC.max(1.25 * now).min(MAX_MACH) * air.sound * 0.9999;
        let speeds = (0..=N).map(|i| SLOWEST + (fastest - SLOWEST) * i as f64 / N as f64);
        speeds
            .filter_map(|v| self.rocket.at(v, &air).ok().map(|s| (v, s.drag)))
            .map(|(v, d)| [v, d.friction(), d.total() - d.base, d.total()])
            .collect()
    }

    /// Mach number, friction, that and the pressure on nose and tail cone, that and the fins, all of the drag. At sea level.
    pub fn drag_over_mach(&self, fastest: f64) -> Vec<[f64; 5]> {
        const N: usize = 100;
        let air = Air::default();
        (1..=N)
            // Slower than this the friction grows without a meaning for a flight.
            .filter_map(|i| self.rocket.at((0.05 + (fastest - 0.05) * i as f64 / N as f64) * air.sound, &air).ok())
            .map(|s| {
                let d = s.drag;
                let along = [d.friction(), d.nose + d.tail, d.fins, d.base];
                let sums = [1, 2, 3, 4].map(|n| along[..n].iter().sum());
                [s.mach, sums[0], sums[1], sums[2], sums[3]]
            })
            .collect()
    }

    /// Up to the highest point, with its motor. Takes about a hundredth of a second.
    pub fn launch(&self) -> Result<Flight, Grounded> {
        self.rocket.launch(&self.start, &self.motor)
    }

    /// Angle and margin in calibres.
    pub fn margin_over_angle(&self) -> Vec<[f64; 2]> {
        const N: usize = 40;
        (0..=N)
            .map(|i| MAX_ANGLE * i as f64 / N as f64)
            .filter_map(|a| self.margin_at(a).map(|m| [a, m]))
            .collect()
    }

    /// A place on the axis at a distance in metres from the tip of the nose, in the frame of the object.
    pub(crate) fn on_axis(&self, metres: f64) -> Vec3 {
        Vec3::X * ((metres - 0.5 * self.rocket.length) / self.metres) as f32
    }
}

/// The margin that is needed at a Mach number, calibres.
fn needed(mach: f64) -> f64 {
    ONE_CALIBRE + allowance(mach)
}

/// The moment after the rail at which the margin has the least in reserve.
fn weakest(f: &Flight) -> Moment {
    let flying = f.path.iter().filter(|m| m.time >= f.departure.time && m.mach > 0.1);
    let reserve = |m: &Moment| m.margin - needed(m.mach);
    *flying.min_by(|a, b| reserve(a).total_cmp(&reserve(b))).unwrap_or(&f.departure)
}

/// Of a whole flight: the worst that it meets after the rail. Turning into the wind is no matter here, there is none.
pub fn steadiness(f: &Flight) -> Verdict {
    let m = weakest(f);
    match Verdict::of(f.least_margin.margin, f.least_margin.mach) {
        Verdict::Unstable => Verdict::Unstable,
        _ if m.margin < needed(m.mach) => Verdict::Marginal,
        _ => Verdict::Stable,
    }
}

/// Speed at the end of the rail from which fins hold a rocket against a light wind, m/s: the usual rule of 50 feet per second.
pub const HOLDS: f64 = 15.0;

// ---- in words ----

pub fn grounded_text(g: Grounded, r: &RocketReport, l: Lang) -> String {
    match g {
        Grounded::Rocket(p) => problem_text(p, l),
        Grounded::TooHeavy => l.t("Motor roketi kaldıramıyor: itki ağırlıktan küçük.", "The motor cannot lift the rocket: its thrust is less than the weight.").into(),
        Grounded::Motor => {
            let [d, long, body, all] = [r.motor.diameter, r.motor.length, r.rocket.diameter, r.rocket.length].map(|v| 1000.0 * v);
            match l {
                Lang::Turkish => format!("Motor ({d:.0} × {long:.0} mm) gövdeye ({body:.0} × {all:.0} mm) sığmıyor. Daha küçük bir motor seçin ya da roketi büyütün."),
                Lang::English => format!("The motor ({d:.0} × {long:.0} mm) does not fit into the body ({body:.0} × {all:.0} mm). Choose a smaller one or enlarge the rocket."),
            }
        }
    }
}

/// What to know about a flight, the gravest first; true: a danger, false: a remark.
pub fn flight_notes(r: &RocketReport, f: &Flight, l: Lang) -> Vec<(bool, String)> {
    let mut out = vec![];
    let mut say = |danger: bool, tr: String, en: String| out.push((danger, l.digits(if l == Lang::Turkish { tr } else { en })));
    let least = f.least_margin;
    if r.is_balanced() {
        match steadiness(f) {
            Verdict::Unstable => say(
                true,
                format!("Uçarken kararsız: marj Mach {:.2} hızda {:.1} kalibre. Roket takla atar, bu yükseklik gerçekleşmez.", least.mach, least.margin),
                format!("Unstable in flight: the margin is {1:.1} calibres at Mach {0:.2}. The rocket tumbles and never gets this high.", least.mach, least.margin),
            ),
            Verdict::Marginal => {
                let m = weakest(f);
                say(
                    true,
                    format!("Pay az: Mach {:.2} hızda marj {:.1} kalibre, orada en az {:.1} gerekir. Kanatçıkları büyütün ya da burna ağırlık ekleyin.", m.mach, m.margin, needed(m.mach)),
                    format!("Little in reserve: at Mach {:.2} the margin is {:.1} calibres, and there it takes at least {:.1}. Enlarge the fins or add weight to the nose.", m.mach, m.margin, needed(m.mach)),
                );
            }
            _ => {}
        }
    }
    if f.departure.speed < HOLDS {
        say(
            true,
            format!("Rampadan {:.0} m/s ile çıkıyor. {HOLDS:.0} m/s altında kanatçıklar tutmaz, rüzgâr roketi yatırır. Rampayı uzatın ya da itkiyi artırın.", f.departure.speed),
            format!("It leaves the rail at {:.0} m/s. Below {HOLDS:.0} m/s the fins do not hold and wind tips it over. Use a longer rail or more thrust.", f.departure.speed),
        );
    }
    let exhaust = r.motor.impulse() / r.motor.propellant.max(1e-9);
    if !(500.0..=2800.0).contains(&exhaust) {
        say(
            true,
            format!("Yakıtın her kilosu {exhaust:.0} Ns veriyor; katı yakıtlı motorlarda 800-2500 arasıdır. Toplam itkiyi ya da yakıtı denetleyin."),
            format!("Every kilogram of propellant gives {exhaust:.0} Ns; solid motors give 800 to 2500. Check the impulse or the propellant."),
        );
    }
    if f.beyond {
        say(true, format!("Mach {MAX_MACH:.0} aşılıyor: oradan sonra sürükleme katsayısı sabit sayılır."), format!("It passes Mach {MAX_MACH:.0}; from there on the drag coefficient is taken as constant."));
    } else if f.fastest.mach > 2.5 {
        say(false, "Bu hızda burun ve kanatçık kenarları çok ısınır; dayanıklılık hesaba katılmaz.".into(), "At this speed the nose and the edges of the fins get very hot; strength is not looked at.".into());
    }
    if (SUBSONIC..SUPERSONIC + 0.1).contains(&f.fastest.mach) {
        say(
            false,
            "En yüksek hız ses hızı çevresinde kalıyor: sürüklemenin en belirsiz olduğu yer.".into(),
            "The top speed stays around the speed of sound, where the drag is the least certain.".into(),
        );
    }
    out
}

/// A few words that tell one rocket from another.
pub(crate) fn describe(p: &RocketParams, l: Lang) -> String {
    let nose = match p.nose {
        Nose::Ogive => l.t("ogiv", "ogive"),
        Nose::Cone => l.t("koni", "cone"),
        Nose::Ellipse => l.t("elips", "ellipse"),
    };
    l.digits(format!(
        "{} {} · {nose} · {} {:.1} · {} {:.2}",
        p.fins,
        l.t("kanatçık", "fins"),
        l.t("boy/çap", "length/diameter"),
        p.length / p.diameter,
        l.t("açıklık/çap", "span/diameter"),
        p.span / p.diameter,
    ))
}

pub fn problem_text(p: Problem, l: Lang) -> String {
    match p {
        Problem::TooFast(mach) => l.digits(match l {
            Lang::Turkish => format!("Mach {mach:.2}: hızlı hesap Mach {MAX_MACH} üstünde geçerli değil, bu yüzden sayı gösterilmez. Hızı düşürün."),
            Lang::English => format!("Mach {mach:.2}: the fast analysis does not hold beyond Mach {MAX_MACH}, so no numbers are shown. Lower the speed."),
        }),
        Problem::NoSpeed => l.t("Hız sıfır. Soldan bir uçuş hızı girin.", "The speed is zero. Enter a speed of flight on the left.").into(),
        Problem::TooShort => l.t("Burun ile kuyruk konisi roketten uzun. Boyu artırın.", "Nose and boat tail are longer than the rocket. Raise its length.").into(),
        Problem::FinPlace => l.t("Kanatçıklar gövdeye sığmıyor. Kök veterini ya da arkaya uzaklığı azaltın.", "The fins do not fit on the body. Reduce their root chord or the distance to the rear end.").into(),
        Problem::FinCount => l.t("Üç ile altı arasında kanatçık gerekir.", "It needs three to six fins.").into(),
        Problem::Size => l.t("Bir ölçü sıfır ya da geçersiz.", "A dimension is zero or not valid.").into(),
    }
}

/// Things the reader has to know before trusting the numbers.
pub fn warnings(r: &RocketReport, scene: &Scene, l: Lang) -> Vec<String> {
    let mut out: Vec<String> = vec![];
    if !RocketReport::is_alone(scene) {
        out.push(l.t("Hızlı hesap yalnız roketi sayar; zemin ve öteki cisimler hesapta yok.", "The fast analysis counts the rocket only; the ground and other bodies are left out.").into());
    }
    if r.angle > MAX_ANGLE {
        out.push(l.digits(match l {
            Lang::Turkish => format!("Rüzgârla açı {:.0}°: hızlı hesap {MAX_ANGLE:.0}°'ye kadar geçerli. Marj ve sürükleme 0° içindir.", r.angle),
            Lang::English => format!("{:.0}° to the wind: the fast analysis holds up to {MAX_ANGLE:.0}°. Margin and drag are those at 0°.", r.angle),
        }));
    }
    if !r.is_balanced() {
        out.push(l.t("Ağırlık merkezi roketin dışında, bu yüzden marj yazılmıyor. Soldan düzeltin.", "The centre of gravity lies outside the rocket, so no margin is given. Correct it on the left.").into());
    }
    if r.state.as_ref().is_ok_and(|s| s.mach > SUBSONIC) {
        out.push(l.t(
            "Ses hızına yakın: şoklar başlar, sürükleme hızla artar ve en belirsiz yerindedir. Gerçek marj 1 kalibre kadar daha küçük olabilir. Tünelin akışında şok yoktur.",
            "Near the speed of sound: shocks appear, the drag grows fast and is the least certain here. The real margin can be a calibre smaller. The flow of the tunnel has no shocks.",
        ).into());
    } else if r.state.as_ref().is_ok_and(|s| s.mach > FAST) {
        out.push(l.digits(match l {
            Lang::Turkish => format!("Mach {FAST} üstünde gerçek marj daha küçük olabilir: NASA'nın Arcas ölçümünde Mach 0.8'de 1.2 kalibreye kadar. Hüküm bu yüzden daha çok pay ister."),
            Lang::English => format!("Above Mach {FAST} the real margin can be smaller: by up to 1.2 calibres at Mach 0.8 in NASA's Arcas test. The verdict therefore asks for more."),
        }));
    }
    let f = r.rocket.nose_length / r.rocket.diameter;
    if f < *Rocket::NOSES.start() - 1e-3 {
        out.push(l.t("Burun çok küt: sürükleme kaba bir tahmindir.", "A very blunt nose: the drag is a rough guess.").into());
    }
    if r.rocket.tail_angle() > Rocket::STEEP_TAIL {
        out.push(l.t("Kuyruk konisi dik: akış kopar, taban sürüklemesi gerçekte daha yüksektir.", "A steep boat tail: the flow separates, the real base drag is higher.").into());
    }
    out
}

/// Normal force coefficient and centre of pressure of the flow, as a share of the length from the tip of the
/// nose. The moment is about the middle of the axis.
pub fn flow_values(mean: Vec4, degrees: f32) -> (f32, Option<f32>) {
    let (sin, cos) = degrees.to_radians().sin_cos();
    let cn = mean.x * cos + mean.y * sin;
    let x = 0.5 - mean.z / cn;
    // With little force the quotient is only noise.
    (cn, (cn.abs() > 0.15 && (-0.2..=1.2).contains(&x)).then_some(x))
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::{presets, scene::Shape};

    fn preset() -> (Scene, [f32; 2]) {
        let setup = crate::project::setup::of_preset("rocket").setup.unwrap();
        (presets::get("rocket").unwrap(), [setup.real_chord, setup.real_speed])
    }

    #[test]
    fn the_preset_flies_well() {
        let (scene, [length, speed]) = preset();
        let r = RocketReport::of(&scene, length, speed, 4.0, 0.0).unwrap();
        assert_eq!(r.verdict(), Some(Verdict::Stable));
        assert!((r.rocket.length - 0.9).abs() < 1e-6 && (r.angle - 4.0).abs() < 1e-3 && RocketReport::is_alone(&scene));
        let newtons = r.drag_newtons().unwrap();
        assert!((5.0..15.0).contains(&newtons), "{newtons}");
        // The curves pass through the numbers.
        let m = r.margin_over_angle();
        assert!((m[0][1] - r.margin().unwrap()).abs() < 1e-9 && m.len() == 41 && m[40][0] == 10.0);
        let d = r.drag_over_speed();
        assert!(d.len() == 41 && d.iter().all(|p| p[1] < p[2] && p[2] < p[3]));
        // The marks lie on the axis: tip and base.
        assert!((r.on_axis(0.0).x + 0.45).abs() < 1e-5 && (r.on_axis(0.9).x - 0.45).abs() < 1e-5);
        assert!(RocketReport::of(&scene, length, speed, 12.0, 0.0).is_some_and(|r| r.centre().is_none() && r.margin().is_some()));
        assert!((r.lift_at(4.0).unwrap() - 0.91).abs() < 0.03);
    }

    #[test]
    fn scale_and_attitude_count() {
        let (mut scene, [length, speed]) = preset();
        let small = RocketReport::of(&scene, length, speed, 0.0, 3.0).unwrap();
        assert!((small.angle - 3.0).abs() < 1e-3);
        // An object of twice the size in a scene with the same real length is the same rocket.
        scene.objects[0].base.scale = 2.0;
        scene.objects[0].base.rot.z = 3.0;
        let large = RocketReport::of(&scene, length, speed, 3.0, 0.0).unwrap();
        assert!((large.rocket.diameter - small.rocket.diameter).abs() < 1e-8 && large.angle < 0.05);
        assert!((large.margin().unwrap() - small.margin().unwrap()).abs() < 1e-5);
    }

    #[test]
    fn too_fast_or_impossible_gives_no_number() {
        let (mut scene, [length, _]) = preset();
        let r = RocketReport::of(&scene, length, 290.0, 0.0, 0.0).unwrap();
        assert!(r.state.as_ref().is_ok_and(|s| (0.84..0.87).contains(&s.mach)) && warnings(&r, &scene, Lang::English).len() == 1);
        assert!(r.drag_over_speed().last().unwrap()[0] > 350.0);
        let r = RocketReport::of(&scene, length, 1800.0, 0.0, 0.0).unwrap();
        assert!(matches!(r.state, Err(Problem::TooFast(m)) if (5.2..5.4).contains(&m)));
        assert!(r.margin().is_none() && r.centre().is_none() && r.drag_newtons().is_none() && r.lift_at(1.0).is_none());
        // Its drag at lower speeds is known all the same.
        assert_eq!(r.drag_over_speed().len(), 41);
        assert_eq!(RocketReport::of(&scene, length, 0.0, 0.0, 0.0).unwrap().state.err(), Some(Problem::NoSpeed));
        let Shape::Rocket(p) = &mut scene.objects[0].shape else { panic!() };
        // Balanced somewhere behind the base: a slip, so no margin, but the drag stays.
        p.cg = 1.1;
        let r = RocketReport::of(&scene, length, 50.0, 0.0, 0.0).unwrap();
        assert!(r.margin().is_none() && r.verdict().is_none() && r.margin_over_angle().is_empty() && r.drag_newtons().is_some());
        let Shape::Rocket(p) = &mut scene.objects[0].shape else { panic!() };
        p.nose_length = 2.0;
        let r = RocketReport::of(&scene, length, 50.0, 0.0, 0.0).unwrap();
        assert_eq!(r.state.err(), Some(Problem::TooShort));
        assert!(RocketReport::of(&presets::get("wing").unwrap(), 0.15, 10.0, 0.0, 0.0).is_none());
    }

    #[test]
    fn the_flow_gives_a_centre_only_with_a_force() {
        // A force of 1 across the wind, a quarter of the length behind the middle.
        let mean = glam::vec4(1.0, 0.0, -0.25, 0.0);
        let (cn, x) = flow_values(mean, 0.0);
        assert!(cn == 1.0 && (x.unwrap() - 0.75).abs() < 1e-6);
        let mean = glam::vec4(0.05, 0.4, -0.01, 0.0);
        assert!(flow_values(mean, 0.0).1.is_none());
    }

    #[test]
    fn the_preset_goes_up_and_stays_steady() {
        let (mut scene, [length, speed]) = preset();
        let of = |scene: &Scene| RocketReport::of(scene, length, speed, 4.0, 0.0).unwrap();
        let r = of(&scene);
        let begin = std::time::Instant::now();
        let f = r.launch().unwrap();
        println!("{} m, {} m/s, rail {} m/s, margins {} {}, {:?}", f.top.height, f.fastest.speed, f.departure.speed, f.departure.margin, f.least_margin.margin, begin.elapsed());
        assert!((300.0..700.0).contains(&f.top.height) && steadiness(&f) == Verdict::Stable && f.departure.speed > HOLDS);
        assert!(flight_notes(&r, &f, Lang::Turkish).is_empty());
        // With the full motor the centre of gravity lies further back.
        assert!(f.path[0].margin < f.top.margin && f.path[0].mass > f.top.mass);
        let all = r.drag_over_mach(2.0);
        assert!(all.len() == 100 && all.iter().all(|p| p.windows(2).skip(1).all(|w| w[0] <= w[1])));
        let Shape::Rocket(p) = &mut scene.objects[0].shape else { panic!() };
        (p.launch.rail, p.cg) = (0.3, 0.72);
        let r = of(&scene);
        let notes = flight_notes(&r, &r.launch().unwrap(), Lang::English);
        assert!(notes.len() == 2 && notes.iter().all(|n| n.0), "{notes:?}");
        let Shape::Rocket(p) = &mut scene.objects[0].shape else { panic!() };
        p.launch.motor_diameter = 0.1;
        assert_eq!(of(&scene).launch().err(), Some(Grounded::Motor));
        let Shape::Rocket(p) = &mut scene.objects[0].shape else { panic!() };
        (p.launch.motor_diameter, p.mass) = (0.03, 50.0);
        assert_eq!(of(&scene).launch().err(), Some(Grounded::TooHeavy));
        for g in [Grounded::Motor, Grounded::TooHeavy, Grounded::Rocket(Problem::Size)] {
            assert!(grounded_text(g, &r, Lang::Turkish) != grounded_text(g, &r, Lang::English));
        }
    }

    #[test]
    fn every_problem_has_words() {
        for l in [Lang::Turkish, Lang::English] {
            for p in [Problem::Size, Problem::TooShort, Problem::FinPlace, Problem::FinCount, Problem::NoSpeed, Problem::TooFast(0.9)] {
                assert!(problem_text(p, l).len() > 20);
            }
        }
        assert!(problem_text(Problem::TooFast(0.91), Lang::Turkish).starts_with("Mach 0,91"));
    }

    #[test]
    fn descriptions_differ() {
        let p = RocketParams::default();
        assert_eq!(describe(&p, Lang::Turkish), "4 kanatçık · ogiv · boy/çap 13,6 · açıklık/çap 1,06");
        assert_eq!(describe(&RocketParams { fins: 3, nose: Nose::Cone, ..p }, Lang::English), "3 fins · cone · length/diameter 13.6 · span/diameter 1.06");
    }
}

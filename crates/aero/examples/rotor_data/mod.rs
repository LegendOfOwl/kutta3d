//! Measured values for `rotor_compare`, with their sources. Small excerpts, not whole data sets.

/// F. X. Caradonna, C. Tung, NASA TM 81232 (1981): two untwisted NACA 0012 blades, radius over
/// chord 6, hover, 1250 rpm (tip Mach number 0.433 to 0.439). Radius 45 in (fig. 1).
/// Collective, tip Mach number, CT (figs. 3 to 5), section lift at `CT_R` (tables 10, 17, 28).
pub const CT_R: [f64; 5] = [0.50, 0.68, 0.80, 0.89, 0.96];
pub const CARADONNA: [(f64, f64, f64, [f64; 5]); 3] = [
    (5.0, 0.434, 0.00213, [0.1028, 0.1246, 0.1537, 0.1183, 0.1500]),
    (8.0, 0.439, 0.00459, [0.2345, 0.2815, 0.2886, 0.3143, 0.2683]),
    (12.0, 0.433, 0.00796, [0.4253, 0.5455, 0.4226, 0.5023, 0.5090]),
];

/// The propeller of NACA Report 640 itself: 10 ft, two blades 5868-9, 15 degrees, Reynolds
/// number 1.8 million, measured in front of a nacelle (E. P. Hartman, D. Biermann, 1938). The numbers of the
/// report as plotted by Deters, Ananda and Selig, AIAA 2014-2151, figs. 62 and 63.
pub const NACA640_CT: [(f64, f64); 13] = [
    (0.199, 0.0877), (0.248, 0.0829), (0.295, 0.0773), (0.339, 0.0720), (0.397, 0.0641), (0.446, 0.0568), (0.496, 0.0496),
    (0.550, 0.0411), (0.599, 0.0342), (0.653, 0.0257), (0.701, 0.0187), (0.748, 0.0113), (0.802, 0.0033),
];
pub const NACA640_CP: [(f64, f64); 13] = [
    (0.198, 0.0410), (0.252, 0.0407), (0.298, 0.0401), (0.344, 0.0392), (0.399, 0.0374), (0.445, 0.0351), (0.500, 0.0322),
    (0.544, 0.0292), (0.601, 0.0255), (0.649, 0.0209), (0.696, 0.0166), (0.755, 0.0101), (0.795, 0.0056),
];

/// A measured propeller: J, CT, CP.
#[derive(Clone, serde::Deserialize)]
pub struct Run {
    pub name: String,
    pub blades: u32,
    pub rpm: f64,
    /// Added to the angles of the design.
    pub turn: f64,
    pub points: Vec<(f64, f64, f64)>,
}

/// Models measured at the University of Illinois. Their page names no licence, so the numbers are not
/// part of the repository: `None` without the file, and the example leaves the comparison out.
#[derive(serde::Deserialize)]
pub struct Uiuc {
    /// r/R, c/R, degrees, t/c.
    pub nr640: Vec<(f64, f64, f64, f64)>,
    pub nr640_runs: Vec<Run>,
    pub nr640_built: Vec<f64>,
    /// r/R, degrees; the measured one with c/R between them.
    pub da4002: Vec<(f64, f64)>,
    pub da4002_run: Run,
    pub da4002_built: Vec<(f64, f64, f64)>,
    pub sda1075: Vec<[f64; 2]>,
    pub clark_y: Vec<[f64; 2]>,
}

pub fn uiuc() -> Option<Uiuc> {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../.work/rotor/uiuc/propellers.json")).ok()?;
    serde_json::from_str(&text).ok()
}

/// NASA TN D-4632 as tabulated by F. D. Harris, NASA CR-2008-215370, appendix 11.6: full-scale
/// H-34 rotor with untwisted NACA 0012 blades, 56 ft, chord 1.337 ft, four blades, hinge at
/// 1 ft, 1264 slug ft^2; flapping trimmed to zero. Tip speeds from table 3.
/// Advance ratio, collective, shaft angle (nose up), longitudinal and lateral cyclic
/// (degrees), CL, CD, CQ over solidity.
pub const H34: [[f64; 8]; 25] = [
    [0.307, -2.0, 5.0, 0.4, -0.5, 0.013741, 0.002668, 0.000689],
    [0.305, 0.0, 0.0, 1.3, -0.9, 0.011576, 0.001281, 0.001135],
    [0.305, 0.0, 5.0, 1.9, -1.0, 0.037296, 0.004846, 0.000206],
    [0.305, 2.0, 0.0, 2.8, -1.7, 0.035131, 0.001256, 0.001259],
    [0.306, 2.0, 5.0, 3.5, -1.7, 0.061393, 0.006773, -0.000038],
    [0.306, 4.0, -5.0, 3.6, -2.0, 0.032069, -0.001797, 0.002213],
    [0.304, 4.0, 0.0, 4.4, -2.4, 0.058405, 0.000996, 0.001616],
    [0.303, 6.0, -10.0, 4.3, -2.4, 0.025630, -0.003840, 0.002837],
    [0.304, 6.0, -5.0, 5.3, -2.7, 0.055523, -0.004266, 0.003273],
    [0.304, 6.0, 0.0, 6.1, -3.2, 0.082647, 0.000384, 0.002450],
    [0.305, 8.0, -10.0, 5.6, -3.1, 0.049258, -0.008496, 0.004587],
    [0.305, 8.0, -5.0, 6.8, -3.6, 0.075162, -0.006604, 0.004482],
    [0.304, 8.0, 0.0, 8.1, -4.3, 0.097650, -0.001206, 0.004149],
    [0.304, 10.0, -10.0, 7.1, -4.2, 0.071694, -0.013409, 0.006595],
    [0.402, 0.0, 0.0, 2.1, -1.2, 0.010644, 0.001797, 0.001190],
    [0.402, 2.0, 0.0, 4.2, -1.8, 0.028737, 0.001692, 0.001333],
    [0.401, 4.0, -5.0, 4.4, -2.3, 0.017354, 0.000037, 0.002058],
    [0.401, 4.0, 0.0, 6.0, -2.5, 0.049499, 0.001610, 0.001687],
    [0.401, 6.0, -5.0, 6.4, -3.0, 0.037980, -0.002143, 0.003302],
    [0.401, 6.0, 0.0, 8.1, -3.6, 0.066657, 0.000770, 0.002576],
    [0.403, 8.0, -10.0, 6.4, -3.3, 0.024990, -0.003336, 0.003773],
    [0.402, 8.0, -5.0, 8.3, -3.8, 0.055746, -0.004134, 0.004439],
    [0.404, 10.0, -10.0, 8.3, -4.3, 0.042669, -0.007136, 0.005773],
    [0.401, 10.0, -5.0, 10.1, -5.5, 0.068526, -0.006636, 0.006264],
    [0.401, 11.0, -10.0, 9.1, -4.9, 0.052771, -0.009500, 0.007093],
];
/// Tip speed in ft/s for the advance ratios 0.305 and 0.401.
pub const H34_TIP: [f64; 2] = [629.34, 664.57];

type Points = [(f64, f64, f64); 4];

/// M. Knight, R. A. Hefner, NACA TN 626 (1937), tables I to IV: untwisted NACA 0015 blades,
/// radius 2.5 ft, chord 2 in, 960 rpm, hover. Blades, then angle, CT, CQ in the usual
/// definition (rho A (Omega R)^2). The report puts 1/2 in front; for the torque the scan is
/// unreadable there and the same 1/2 is inferred from the drag at zero lift.
pub const KNIGHT: [(u32, Points); 3] = [
    (2, [(4.0, 0.00124, 0.0000955), (6.0, 0.00221, 0.000158), (8.0, 0.00325, 0.000247), (10.0, 0.004235, 0.0003455)]),
    (3, [(4.0, 0.00149, 0.000150), (6.0, 0.00274, 0.000237), (8.0, 0.004165, 0.0003675), (10.0, 0.005625, 0.000524)]),
    (5, [(4.0, 0.00181, 0.000198), (6.0, 0.00347, 0.000340), (8.0, 0.005515, 0.000543), (10.0, 0.00774, 0.0008175)]),
];

/// W. Castles, R. B. Gray, NACA TN 2474 (1951): three untwisted NACA 0015 blades, radius 3 ft,
/// solidity 0.05. Hover, 1600 rpm, table V, runs 16 and 41: angle, CT, CQ less that at zero thrust.
pub const CASTLES_HOVER: [(f64, f64, f64); 6] = [
    (3.96, 0.00160, 0.000053),
    (4.81, 0.00187, 0.000050),
    (5.55, 0.00255, 0.000108),
    (6.45, 0.00278, 0.000114),
    (7.18, 0.00346, 0.000194),
    (8.02, 0.00374, 0.000199),
];
/// Vertical descent at CT 0.004, 1600 rpm, table I, run 35: speed over tip speed, angle, and
/// induced speed over that of hover derived from the thrust.
pub const CASTLES_DESCENT: [(f64, f64, f64); 9] = [
    (0.0, 8.68, 1.08),
    (0.0098, 8.64, 1.29),
    (0.0215, 8.50, 1.52),
    (0.0295, 8.45, 1.69),
    (0.0411, 8.30, 1.92),
    (0.0513, 8.30, 2.15),
    (0.0624, 8.30, 2.41),
    (0.0739, 4.36, 1.64),
    (0.0881, 2.46, 1.47),
];

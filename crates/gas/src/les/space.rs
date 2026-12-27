//! Cells whose widths change along each axis on its own, and what a body does to them.

use super::body::{Body, Found, Skin};
use rayon::prelude::*;

/// Points between the cells along one axis, rising.
#[derive(Clone, PartialEq, Debug)]
pub struct Axis(pub Vec<f64>);

impl Axis {
    pub fn even(from: f64, to: f64, cells: usize) -> Axis {
        Axis((0..=cells).map(|i| from + (to - from) * i as f64 / cells as f64).collect())
    }

    /// Cells of width `dx` in the core, each beyond it wider than the last by the factor `growth` until the ends are reached.
    pub fn stretched(dx: f64, core: [f64; 2], ends: [f64; 2], growth: f64) -> Axis {
        let n = ((core[1] - core[0]) / dx).round() as usize;
        let mut faces: Vec<f64> = (0..=n).map(|i| core[0] + i as f64 * dx).collect();
        let mut out = |sign: f64, end: f64| {
            let (mut width, mut more) = (dx, vec![]);
            let mut x = if sign > 0.0 { faces[faces.len() - 1] } else { faces[0] };
            while sign * (end - x) > 1e-9 * dx.max(end.abs()) {
                width *= growth;
                x += sign * width;
                more.push(x);
            }
            if sign > 0.0 {
                faces.extend(more);
            } else {
                more.reverse();
                more.append(&mut faces);
                faces = more;
            }
        };
        out(1.0, ends[1]);
        out(-1.0, ends[0]);
        Axis(faces)
    }

    pub fn cells(&self) -> usize {
        self.0.len() - 1
    }

    pub fn width(&self, i: usize) -> f64 {
        self.0[i + 1] - self.0[i]
    }

    pub fn centre(&self, i: usize) -> f64 {
        0.5 * (self.0[i + 1] + self.0[i])
    }

    /// The cell that holds this place, or the nearest one.
    pub fn find(&self, x: f64) -> usize {
        self.0.partition_point(|f| *f <= x).clamp(1, self.cells()) - 1
    }

    /// The lower of the two centres around a place, and how far the place is from it to the other.
    pub fn between(&self, x: f64) -> (usize, f64) {
        let i = self.find(x);
        let i = if x < self.centre(i) { i.saturating_sub(1) } else { i }.min(self.cells() - 2);
        (i, ((x - self.centre(i)) / (self.centre(i + 1) - self.centre(i))).clamp(0.0, 1.0))
    }

    /// Three vec4 per cell for the card, see `rows` in the shader. `reach` 1: third order, 2: fifth.
    pub(super) fn rows(&self, reach: usize) -> Vec<[f32; 4]> {
        let n = self.cells() as isize;
        let width = |i: isize| self.width(i.clamp(0, n - 1) as usize);
        let mut all = vec![];
        for i in 0..n {
            let r = reach as isize;
            let mut faces = vec![0.0];
            (i - r..=i + r).for_each(|j| faces.push(faces[faces.len() - 1] + width(j)));
            let weights = |x: f64| {
                let mut five = [0.0f32; 5];
                for (j, w) in at_face(&faces, x).into_iter().enumerate() {
                    five[2 - reach + j] = w as f32;
                }
                five
            };
            let (up, down) = (weights(faces[reach + 1]), weights(faces[reach]));
            all.push([up[0], up[1], up[2], up[3]]);
            all.push([up[4], down[0], down[1], down[2]]);
            all.push([down[3], down[4], (1.0 / width(i)) as f32, self.centre(i as usize) as f32]);
        }
        all
    }
}

/// Weights of the means of cells between these faces for the value at x of the polynomial that has those means.
fn at_face(faces: &[f64], x: f64) -> Vec<f64> {
    let k = faces.len();
    // The derivative of the Lagrange polynomial that is 1 at face m.
    let slope = |m: usize| {
        let below: f64 = (0..k).filter(|l| *l != m).map(|l| faces[m] - faces[l]).product();
        (0..k).filter(|l| *l != m).map(|l| (0..k).filter(|q| *q != m && *q != l).map(|q| x - faces[q]).product::<f64>()).sum::<f64>() / below
    };
    (0..k - 1).map(|j| (faces[j + 1] - faces[j]) * (j + 1..k).map(slope).sum::<f64>()).collect()
}

#[derive(Clone, PartialEq, Debug)]
pub struct Space {
    pub axes: [Axis; 3],
}

/// Words per wall in `Cut::mirror`: normal, the cells whose images stand one and two cells deep, height of the centre over the skin, and
/// the skin that belongs to this wall over the volume of the cell.
pub(super) const WALL: usize = 7;
/// `kind` of a cell in the body, and of one that has a wall within three cells along an axis.
pub(super) const SOLID: u32 = u32::MAX;
const NEAR: u32 = 64;

/// What a body makes of the cells. A wall belongs to one free cell and one of its six sides: the way to the next centre meets the
/// body, whether that centre lies in it or beyond it.
pub(super) struct Cut {
    /// Per cell, see `kind` in the shader.
    pub kind: Vec<u32>,
    pub mirror: Vec<u32>,
    /// Walls between two free cells, where the body is thinner than the way.
    pub thin: usize,
    pub walls: Vec<Wall>,
}

/// A side of a free cell that is a wall.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Wall {
    pub cell: usize,
    /// To and from along x, y, z.
    pub side: usize,
    /// Of the side of the cell, not of the skin.
    pub area: f64,
    /// Of the skin, out of the body.
    pub normal: [f64; 3],
    pub part: u8,
}

impl Space {
    pub fn n(&self) -> [usize; 3] {
        [0, 1, 2].map(|a| self.axes[a].cells())
    }

    pub fn cells(&self) -> usize {
        self.n().into_iter().product()
    }

    /// Cells follow each other along y, then z, then x: a slice across the wind is one piece of memory.
    pub fn place(&self, c: [usize; 3]) -> usize {
        let [_, ny, nz] = self.n();
        c[1] + ny * (c[2] + nz * c[0])
    }

    pub fn cell(&self, i: usize) -> [usize; 3] {
        let [_, ny, nz] = self.n();
        [i / (ny * nz), i % ny, i / ny % nz]
    }

    pub fn centre(&self, c: [usize; 3]) -> [f64; 3] {
        [0, 1, 2].map(|a| self.axes[a].centre(c[a]))
    }

    /// The cell `by` further along an axis.
    pub(super) fn next(&self, mut c: [usize; 3], axis: usize, by: isize) -> Option<[usize; 3]> {
        c[axis] = c[axis].checked_add_signed(by).filter(|v| *v < self.axes[axis].cells())?;
        Some(c)
    }

    /// From the centre of a cell to the next one on a side.
    pub(super) fn way(&self, c: [usize; 3], side: usize) -> f64 {
        let (axis, by) = (side / 2, if side % 2 == 1 { 1 } else { -1 });
        let here = &self.axes[axis];
        self.next(c, axis, by).map_or(by as f64 * here.width(c[axis]), |d| here.centre(d[axis]) - here.centre(c[axis]))
    }

    /// The smallest width of a cell.
    pub(super) fn narrow(&self, c: [usize; 3]) -> f64 {
        (0..3).map(|a| self.axes[a].width(c[a])).fold(f64::MAX, f64::min)
    }

    pub(super) fn cut(&self, body: &dyn Body) -> Cut {
        let Found { inside, ahead, skin } = body.find(self);
        let sides = |i: usize| {
            let c = self.cell(i);
            let wall = |side: usize| if side % 2 == 1 { ahead[i][side / 2] } else { self.next(c, side / 2, -1).is_some_and(|d| ahead[self.place(d)][side / 2]) };
            if inside[i] { 0 } else { (0..6).filter(|s| wall(*s)).map(|s| 1u32 << s).sum() }
        };
        let own: Vec<u32> = (0..self.cells()).into_par_iter().map(sides).collect();
        let (mut kind, mut count) = (vec![0; own.len()], 0);
        for (k, sides) in kind.iter_mut().zip(&own) {
            *k = if *sides > 0 { sides | NEAR | count << 7 } else { 0 };
            count += sides.count_ones();
        }
        kind.par_iter_mut().enumerate().for_each(|(i, k)| {
            let c = self.cell(i);
            if inside[i] {
                *k = SOLID;
            } else if (0..3).any(|a| (-3..=3).any(|by| self.next(c, a, by).is_some_and(|d| own[self.place(d)] > 0))) {
                *k |= NEAR;
            }
        });
        let all: Vec<(usize, usize)> = own.iter().enumerate().filter(|o| *o.1 > 0).flat_map(|(i, sides)| (0..6).filter(move |s| sides >> s & 1 == 1).map(move |s| (i, s))).collect();
        let beyond = |&(i, side): &(usize, usize)| self.next(self.cell(i), side / 2, if side % 2 == 1 { 1 } else { -1 }).is_some_and(|d| !inside[self.place(d)]);
        let walls: Vec<([u32; WALL], Wall)> = all.par_iter().map(|&(i, side)| self.wall(i, side, skin(i, side), &own)).collect();
        Cut {
            kind,
            thin: all.par_iter().filter(|w| beyond(w)).count() / 2,
            mirror: walls.iter().flat_map(|w| w.0).collect(),
            walls: walls.into_iter().map(|w| w.1).collect(),
        }
    }

    /// The wall of a free cell on one of its sides, as the shader wants it and for those who ask later.
    fn wall(&self, i: usize, side: usize, skin: Skin, own: &[u32]) -> ([u32; WALL], Wall) {
        let (c, axis) = (self.cell(i), side / 2);
        let normal = skin.normal;
        // One and two cells deep stand the cell itself and the one before it, turned over at the wall: that way nothing passes a wall
        // along the cells wherever between the centres it lies. Images at the true distance let up to 2% through a sphere, this 0.3%.
        let before = if own[i] >> (side ^ 1) & 1 == 0 { self.next(c, axis, if side % 2 == 1 { -1 } else { 1 }).unwrap_or(c) } else { c };
        let [x, y, z] = normal.map(|v| (v as f32).to_bits());
        let height = (skin.gone * normal[axis].abs()).max(0.25 * self.narrow(c));
        let share = normal[axis].abs() / self.axes[axis].width(c[axis]);
        let area = (0..3).filter(|a| *a != axis).map(|a| self.axes[a].width(c[a])).product();
        ([x, y, z, i as u32, self.place(before) as u32, (height as f32).to_bits(), (share as f32).to_bits()], Wall { cell: i, side, area, normal, part: skin.part })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn weights_of_even_cells_are_those_of_the_books() {
        let axis = Axis::even(0.0, 20.0, 20);
        let r = axis.rows(2);
        let up = [r[30][0], r[30][1], r[30][2], r[30][3], r[31][0]];
        for (a, b) in up.iter().zip([2.0, -13.0, 47.0, 27.0, -3.0]) {
            assert!((a - b / 60.0).abs() < 1e-6, "{up:?}");
        }
        let r = axis.rows(1);
        for (a, b) in [r[30][1], r[30][2], r[30][3]].iter().zip([-1.0, 5.0, 2.0]) {
            assert!((a - b / 6.0).abs() < 1e-6);
        }
    }

    /// The means of a quartic give its value at a face between any cells.
    #[test]
    fn weights_of_stretched_cells_are_exact_for_polynomials() {
        let axis = Axis::stretched(0.1, [0.0, 1.0], [-1.0, 3.0], 1.1);
        let whole = |x: f64| 0.2 * x.powi(5) - 0.5 * x * x + x;
        let value = |x: f64| x.powi(4) - x + 1.0;
        let r = axis.rows(2);
        for i in 2..axis.cells() - 2 {
            let mean = |j: usize| (whole(axis.0[j + 1]) - whole(axis.0[j])) / axis.width(j);
            let up = [r[3 * i][0], r[3 * i][1], r[3 * i][2], r[3 * i][3], r[3 * i + 1][0]];
            let down = [r[3 * i + 1][1], r[3 * i + 1][2], r[3 * i + 1][3], r[3 * i + 2][0], r[3 * i + 2][1]];
            for (w, x) in [(up, axis.0[i + 1]), (down, axis.0[i])] {
                let got: f64 = (0..5).map(|j| f64::from(w[j]) * mean(i + j - 2)).sum();
                assert!((got - value(x)).abs() < 1e-4 * value(x).abs().max(1.0), "{got} {}", value(x));
            }
        }
    }
}

//! A flow that a test can run and look into.

use k3d_gas::les::{Air, Body, Les, Scheme, Space, Wind, primitive};

pub struct Flow {
    pub les: Les,
    pub state: Vec<f32>,
    free: Vec<bool>,
}

impl Flow {
    pub fn new(space: Space, scheme: Scheme, wind: Wind, body: &dyn Body, start: &(dyn Fn([f64; 3]) -> Air + Sync)) -> Flow {
        let gpu = k3d_sim::gpu::headless().unwrap();
        let les = Les::new(&gpu.device, &gpu.queue, space, scheme, wind, body, start).unwrap();
        let free = body.find(&les.space).inside.iter().map(|i| !i).collect();
        Flow { state: les.state(), free, les }
    }

    pub fn run(&mut self, until: f64) -> [u64; 2] {
        let mut helped = [0, 0];
        while self.les.time < until * (1.0 - 1e-9) {
            let b = self.les.advance(until, 0, &[]);
            helped[0] += b.helped.faces;
            helped[1] += b.helped.cells;
        }
        self.state = self.les.state();
        helped
    }

    /// Mass in the free cells.
    pub fn mass(&self) -> f64 {
        let space = &self.les.space;
        let size = |c: [usize; 3]| (0..3).map(|a| space.axes[a].width(c[a])).product::<f64>();
        self.state.chunks_exact(5).zip(&self.free).enumerate().filter(|(_, (_, free))| **free).map(|(i, (u, _))| f64::from(u[0]) * size(space.cell(i))).sum()
    }

    /// What leaves now through the walls and through the edges.
    pub fn losses(&mut self) -> [f64; 2] {
        self.les.budget().iter().fold([0.0; 2], |a, b| [a[0] + f64::from(b[0]), a[1] + f64::from(b[1])])
    }

    /// Over some steps, one at a time: mass that left through the walls, through the edges, and what the cells lost more than that.
    pub fn budget(&mut self, steps: u32) -> [f64; 3] {
        self.les.batch = Some(1);
        let (before, begin) = (self.mass(), self.les.time);
        let (mut left, mut last, mut then) = ([0.0; 2], self.losses(), begin);
        for _ in 0..steps {
            self.les.advance(1e9, 0, &[]);
            let now = self.losses();
            (0..2).for_each(|k| left[k] += 0.5 * (last[k] + now[k]) * (self.les.time - then));
            (last, then) = (now, self.les.time);
        }
        self.les.batch = None;
        self.state = self.les.state();
        let time = self.les.time - begin;
        [left[0] / time, left[1] / time, (before - self.mass() - left[0] - left[1]) / time]
    }

    pub fn air(&self, c: [usize; 3]) -> [f32; 5] {
        let k = 5 * self.les.space.place(c);
        primitive(&self.state[k..k + 5])
    }

    /// Between the cells; the body's own must not be near.
    pub fn at(&self, x: [f64; 3]) -> [f64; 5] {
        let s = [0, 1, 2].map(|a| self.les.space.axes[a].between(x[a]));
        let mut sum = [0.0; 5];
        for k in 0..8 {
            let o = [k & 1, k >> 1 & 1, k >> 2];
            let w: f64 = (0..3).map(|a| if o[a] == 1 { s[a].1 } else { 1.0 - s[a].1 }).product();
            let air = self.air([0, 1, 2].map(|a| s[a].0 + o[a]));
            (0..5).for_each(|q| sum[q] += w * f64::from(air[q]));
        }
        sum
    }
}

//! Vortices as a surface, as vapour or as smoke, and the light on them. `occupancy.wgsl` gathers what
//! is to be shown, `peak.wgsl` finds the empty blocks, `light.wgsl` lights it, `volume.wgsl` marches through it.
//! The smoke is a density on the grid of the flow that `cloud.wgsl` carries along. The dye is lit the same way.

use crate::{
    Frame, MAX_SPINNERS, Moment,
    gpu::{Card, Draw, HDR, HIT, MSAA, Maker, OVER, Targets, cleared, group, over_cells, volume_texture},
    view::{VortexMode, Vortices},
};
use glam::Vec4;
use wgpu::*;

/// Cells of flow between two moves of the cloud.
const CLOUD_STEP: f32 = 1.2;
/// See `Renderer::economy`.
const ECONOMY_LIGHT: u32 = 4;
const ECONOMY_STRIDE: f32 = 1.75;

pub(crate) struct Pipes {
    show: ComputePipeline,
    peak: ComputePipeline,
    light: ComputePipeline,
    guess: ComputePipeline,
    carry: ComputePipeline,
    march: RenderPipeline,
    composite: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        Pipes {
            show: m.compute("cs_show", "occupancy", &m.l.show_w),
            peak: m.compute("cs_peak", "peak", &m.l.peak_w),
            light: m.compute("cs_light", "light", &m.l.light_w),
            guess: m.compute("cs_guess", "cloud", &m.l.cloud_w),
            carry: m.compute("cs_carry", "cloud", &m.l.cloud_w),
            march: m.draw(Draw::full("volume", "volume", "fs_volume", &m.l.volume, &[(HDR, None), (HIT, None)])),
            composite: m.draw(Draw {
                depth: Some((CompareFunction::Always, false)),
                samples: MSAA,
                ..Draw::full("composite", "volume", "fs_composite", &m.l.composite, &[(HDR, Some(OVER))])
            }),
        }
    }
}

/// Smoke density on the grid of the flow, two generations and a scratch copy.
struct Cloud {
    density: [TextureView; 2],
    now: usize,
    guess: [BindGroup; 2],
    carry: [BindGroup; 2],
}

impl Cloud {
    fn new(card: &Card, n: [u32; 3]) -> Cloud {
        // New textures are zero: clean air.
        let make = |label| volume_texture(&card.dev, label, n, TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING);
        let (density, scratch) = ([make("cloud 0"), make("cloud 1")], make("cloud guess"));
        let bind = |old: &TextureView, guess: &TextureView, next: &TextureView| {
            let v = |v| BindingResource::TextureView(v);
            group(&card.dev, &card.l.cloud_w, &[(0, v(old)), (1, v(guess)), (2, v(next))])
        };
        Cloud {
            guess: [0, 1].map(|i| bind(&density[i], &density[i], &scratch)),
            carry: [0, 1].map(|i| bind(&density[i], &scratch, &density[1 - i])),
            density,
            now: 0,
        }
    }
}

/// What is marched through, for one grid.
struct Volume {
    show: TextureView,
    peak: TextureView,
    light: TextureView,
    peak_size: [u32; 3],
    light_size: [u32; 3],
    peak_group: BindGroup,
    light_group: BindGroup,
}

impl Volume {
    fn new(card: &Card, n: [u32; 3], symmetric: bool) -> Volume {
        let (dev, l) = (&card.dev, &card.l);
        let peak_size = n.map(|n| n.div_ceil(8).max(1));
        // Half the grid, over both mirror halves.
        let light_size = [n[0], n[1], if symmetric { 2 * n[2] } else { n[2] }].map(|n| n.div_ceil(2));
        let usage = TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING;
        let show = volume_texture(dev, "show", n, usage);
        let peak = volume_texture(dev, "peak", peak_size, usage);
        let light = volume_texture(dev, "light", light_size, usage);
        let view = |v| BindingResource::TextureView(v);
        Volume {
            light_group: group(dev, &l.light_w, &[(0, view(&light)), (1, view(&show))]),
            peak_group: group(dev, &l.peak_w, &[(0, view(&peak)), (1, view(&show))]),
            show,
            peak,
            light,
            peak_size,
            light_size,
        }
    }

    fn march_group(&self, card: &Card, t: &Targets) -> BindGroup {
        let view = |v| BindingResource::TextureView(v);
        group(&card.dev, &card.l.volume, &[(0, view(&self.peak)), (1, view(&t.depth)), (4, view(&self.show)), (5, view(&self.light))])
    }
}

pub(crate) struct Layer {
    volume: Volume,
    march_group: BindGroup,
    show_group: BindGroup,
    /// Stands in for the cloud while there is none.
    blank: TextureView,
    /// Only while the smoke is shown.
    cloud: Option<Cloud>,
    /// Cells of flow since the cloud was last carried.
    cloud_lag: f32,
    /// What every rotor turned meanwhile.
    swept: [f32; MAX_SPINNERS],
    light_age: u32,
    /// The flow itself tells its smoke, so none has to be carried.
    pub told: bool,
    /// Pictures since `show` was made, None before the first.
    show_age: Option<u32>,
}

/// What one picture has to do.
pub(crate) struct Work {
    pub on: bool,
    /// `show` comes from a recording, see tape_cloud.rs.
    tape: bool,
    /// Cells by which the cloud is carried, mostly 0.
    carry: f32,
    /// Angles over which the blades leave smoke with that.
    pub swept: [f32; MAX_SPINNERS],
}

impl Layer {
    pub fn new(card: &Card, t: &Targets, blank: TextureView) -> Layer {
        let volume = Volume::new(card, [1; 3], false);
        Layer {
            march_group: volume.march_group(card, t),
            show_group: show_group(card, &volume.show, &blank),
            volume,
            blank,
            cloud: None,
            cloud_lag: 0.0,
            swept: [0.0; MAX_SPINNERS],
            light_age: 0,
            show_age: None,
            told: false,
        }
    }

    /// The depth buffer is new.
    pub fn rebind(&mut self, card: &Card, t: &Targets) {
        self.march_group = self.volume.march_group(card, t);
    }

    pub fn resize_grid(&mut self, card: &Card, t: &Targets, n: [u32; 3], symmetric: bool) {
        self.volume = Volume::new(card, n, symmetric);
        (self.light_age, self.show_age) = (0, None);
        self.rebind(card, t);
        self.bind_cloud(card);
    }

    /// Clean air.
    pub fn forget(&mut self, card: &Card) {
        (self.cloud, self.show_age) = (None, None);
        self.bind_cloud(card);
    }

    fn bind_cloud(&mut self, card: &Card) {
        let density = self.cloud.as_ref().map_or(&self.blank, |c| &c.density[c.now]);
        self.show_group = show_group(card, &self.volume.show, density);
    }

    /// Whether `show` holds the smoke of the flow.
    pub fn has_smoke(&self) -> bool {
        self.cloud.is_some() && self.show_age.is_some()
    }

    /// What there is to show per cell, see occupancy.wgsl.
    pub fn show(&self) -> &TextureView {
        &self.volume.show
    }

    pub fn light(&self) -> &TextureView {
        &self.volume.light
    }

    /// Nothing wants the light now. It would be stale later, so the next one is made at once.
    pub fn drop_light(&mut self) {
        self.light_age = 0;
    }

    /// The cloud moves by whole cells: many tiny steps would blur it. What is left over is
    /// made up for when it is shown. `recorded`: a recording is shown, and whether it has smoke.
    pub fn prepare(&mut self, card: &Card, m: &Moment, f: &Frame, recorded: Option<bool>) -> Work {
        let on = m.flow && f.view.vortices.on && f.view.vortices.opacity > 0.0 && recorded != Some(false);
        let mut work = Work { on, tape: recorded.is_some(), carry: 0.0, swept: [0.0; MAX_SPINNERS] };
        if on && !work.tape && !self.told && f.view.vortices.mode == VortexMode::Smoke {
            if self.cloud.is_none() {
                self.cloud = Some(Cloud::new(card, m.d.n));
                self.cloud_lag = 0.0;
                self.swept = [0.0; MAX_SPINNERS];
                self.bind_cloud(card);
            }
            self.cloud_lag += m.advance;
            self.swept.iter_mut().zip(f.spinners).for_each(|(sum, s)| *sum += s.turned.abs());
            if self.cloud_lag >= CLOUD_STEP {
                work.carry = self.cloud_lag.min(4.0);
                self.cloud_lag = 0.0;
                work.swept = std::mem::take(&mut self.swept);
            }
        } else if self.cloud.is_some() {
            // It would be stale when it is wanted again, and it is large.
            self.forget(card);
        }
        work
    }

    /// The last place is free, for the mean flow.
    pub fn uniforms(&self, w: &Work, m: &Moment, v: &Vortices) -> [Vec4; 3] {
        let mode = match v.mode {
            _ if !w.on => 0.0,
            _ if w.tape || self.told => 3.0,
            VortexMode::Surface => 1.0,
            VortexMode::Vapour => 2.0,
            VortexMode::Smoke => 3.0,
        };
        let fog_floor = if self.cloud.is_some() || w.tape || self.told { 0.02 } else { v.fog_floor.max(0.0) };
        [
            Vec4::new(v.threshold.max(1e-3), v.opacity.clamp(0.0, 1.0), fog_floor, mode),
            Vec4::new(v.weak.clamp(0.0, 1.0), v.tint.clamp(0.0, 1.0), if m.economy { ECONOMY_STRIDE } else { 1.0 }, f32::from(u8::from(self.told))),
            Vec4::new(w.carry, self.cloud_lag, (-w.carry / (3.0 * m.d.n[0] as f32)).exp(), 0.0),
        ]
    }

    /// `lit`: something else wants the light too. `rests`: for so many pictures the old one will do.
    pub fn compute(&mut self, p: &mut ComputePass, card: &Card, m: &Moment, w: &Work, lit: bool, rests: u32) {
        let pipes = &card.p.vortices;
        if w.carry > 0.0
            && let Some(c) = &mut self.cloud
        {
            p.set_pipeline(&pipes.guess);
            p.set_bind_group(1, &c.guess[c.now], &[]);
            over_cells(p, m.d.n);
            p.set_pipeline(&pipes.carry);
            p.set_bind_group(1, &c.carry[c.now], &[]);
            over_cells(p, m.d.n);
            c.now ^= 1;
            self.bind_cloud(card);
        }
        if !w.on && !lit {
            return;
        }
        if let Some(age) = self.show_age.as_mut().filter(|age| **age < rests) {
            *age += 1;
            return;
        }
        self.show_age = Some(0);
        if !w.tape {
            p.set_pipeline(&pipes.show);
            p.set_bind_group(1, &self.show_group, &[]);
            over_cells(p, m.d.n);
        }
        p.set_pipeline(&pipes.peak);
        p.set_bind_group(1, &self.volume.peak_group, &[]);
        let [x, y, z] = self.volume.peak_size.map(|n| n.div_ceil(4));
        p.dispatch_workgroups(x, y, z);
        if !m.economy || self.light_age.is_multiple_of(ECONOMY_LIGHT) || m.paused {
            p.set_pipeline(&pipes.light);
            p.set_bind_group(1, &self.volume.light_group, &[]);
            let [x, y, z] = self.volume.light_size.map(|n| n.div_ceil(4));
            p.dispatch_workgroups(x, y, z);
        }
        self.light_age = self.light_age.wrapping_add(1);
    }

    /// Into a target of its own.
    pub fn march(&self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, t: &Targets) {
        let mut p = enc.begin_render_pass(&RenderPassDescriptor {
            label: Some("vortices"),
            color_attachments: &[cleared(&t.vol), cleared(&t.hit)],
            ..Default::default()
        });
        p.set_bind_group(0, globals, &[]);
        p.set_bind_group(1, &self.march_group, &[]);
        p.set_pipeline(&card.p.vortices.march);
        p.draw(0..3, 0..1);
    }

    pub fn composite(&self, p: &mut RenderPass, pipes: &Pipes, w: &Work, t: &Targets) {
        if w.on {
            p.set_pipeline(&pipes.composite);
            p.set_bind_group(1, &t.composite, &[]);
            p.draw(0..3, 0..1);
        }
    }
}

fn show_group(card: &Card, show: &TextureView, cloud: &TextureView) -> BindGroup {
    let view = |v| BindingResource::TextureView(v);
    group(&card.dev, &card.l.show_w, &[(0, view(show)), (1, view(cloud))])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DropMotion, Renderer, Spinner, ViewSettings, tests};
    use glam::Vec3;

    /// What the blades turned and how old the light is count from when the smoke is shown again.
    #[test]
    #[ignore = "needs a graphics card"]
    fn smoke_that_was_off_starts_afresh() {
        let gpu = tests::gpu();
        let mut r = Renderer::new(&gpu.dev, &gpu.q);
        r.resize(64, 48);
        gpu.blow(&mut r, tests::domain());
        r.economy = true;
        let mut view = ViewSettings::default();
        (view.dye.on, view.vortices.mode) = (false, VortexMode::Smoke);
        let spinner = Spinner { part: 0, centre: Vec3::ZERO, axis: Vec3::X, blade: Vec3::Y, radius: 0.2, blades: 2, turned: 0.1 };
        let mut picture = |on: bool| {
            view.vortices.on = on;
            let f = Frame {
                camera: Default::default(), view: &view, world: &[], visible: &[], selected: None, flow_cells: 0.5, time: 0.0, arrows: &[],
                friction_range: 0.015, drops: DropMotion::default(), wind: 1.0, spinners: &[spinner],
            };
            let mut enc = gpu.dev.create_command_encoder(&Default::default());
            r.render(&mut enc, &f);
            gpu.q.submit([enc.finish()]);
            (r.vortices.swept[0], r.vortices.light_age)
        };
        let first = [picture(true), picture(true)];
        assert_eq!(first, [(0.1, 1), (0.2, 2)]);
        picture(false);
        assert_eq!([picture(true), picture(true)], first);
    }
}

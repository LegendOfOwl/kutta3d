//! A recording of such a flow without its solver.

use super::{run::suitable_view, stage::Stage};
use crate::flow::{headless, tape::Tape};
use k3d_geom::scene::BakeCache;
use k3d_render::{Camera, Play, Renderer, ViewSettings};
use std::sync::Arc;
use wgpu::*;

pub struct Show {
    stage: Stage,
    pub tape: Arc<Tape>,
    pub view: ViewSettings,
    pub camera: Camera,
    /// What the picture on the card shows.
    drawn: Option<(f32, Camera, ViewSettings, (u32, u32))>,
}

impl Show {
    /// Takes a second or so. `render`: a new one, perhaps the twin of another. Nothing if the recording is not of such a flow.
    pub fn new(device: &Device, queue: &Queue, render: Renderer, tape: Arc<Tape>) -> Option<Show> {
        let about = &tape.about;
        let scene = &about.scene;
        let parts = scene.build(about.domain.dx, &mut BakeCache::default());
        let world = scene.transforms(0.0, about.fast?.alpha, 0.0, scene.pivot());
        let mut stage = Stage::new((device, queue, render), about.domain, scene, parts, world);
        let d = about.domain.n;
        let texture = || {
            let size = Extent3d { width: d[0], height: d[1], depth_or_array_layers: d[2] };
            let usage = TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING;
            let format = TextureFormat::Rgba16Float;
            let all = TextureDescriptor { label: Some("fast field"), size, mip_level_count: 1, sample_count: 1, dimension: TextureDimension::D3, format, usage, view_formats: &[] };
            device.create_texture(&all).create_view(&Default::default())
        };
        // The pressure on the walls is written into the first, the other stays empty.
        stage.bind(&texture(), &texture());
        if let Some(wide) = about.shocks {
            stage.render.bind_shocks(wide, None);
        }
        Some(Show::on(stage, tape))
    }

    /// On the stage where it was made.
    pub(super) fn on(stage: Stage, tape: Arc<Tape>) -> Show {
        let about = &tape.about;
        let mut view = ViewSettings { smoke: about.smoke.clone(), rake: about.rake.clone(), ..suitable_view() };
        if let Some(v) = &about.vortices {
            view.vortices = v.clone();
        }
        let camera = stage.look_from(-0.75, 0.30);
        Show { stage, tape, view, camera, drawn: None }
    }

    pub fn render(&mut self) -> &mut Renderer {
        &mut self.stage.render
    }

    pub(super) fn parts(&mut self) -> (&mut Renderer, &mut Camera, &mut ViewSettings) {
        (&mut self.stage.render, &mut self.camera, &mut self.view)
    }

    /// Of the bodies along the wind, in the scene.
    pub fn length(&self) -> f32 {
        let (lo, hi) = self.stage.bounds();
        hi.x - lo.x
    }

    /// Everything in view, from a direction in radians.
    pub fn look_from(&self, yaw: f32, pitch: f32) -> Camera {
        self.stage.look_from(yaw, pitch)
    }

    /// One picture as RGBA, row by row, finished when this returns.
    pub fn picture(&mut self, second: f32) -> Result<Vec<u8>, String> {
        self.draw(second);
        headless::pixels_of(&self.stage.device, &self.stage.queue, &self.stage.render)
    }

    /// The same, left on the card. Returns whether there was anything to do.
    pub fn draw(&mut self, second: f32) -> bool {
        let wanted = Some((second, self.camera, self.view.clone(), self.stage.render.size()));
        if self.drawn == wanted {
            return false;
        }
        self.drawn = wanted;
        let b = self.tape.between(second);
        let shots = &self.tape.shots;
        self.stage.render.play(Some(Play { first: shots[b.first].clone(), second: shots[b.first + 1].clone(), mix: b.mix, span: b.span * self.tape.about.pace }));
        let mut encoder = self.stage.device.create_command_encoder(&Default::default());
        self.stage.draw(&mut encoder, &self.view, self.camera, 0.0);
        self.stage.queue.submit([encoder.finish()]);
        true
    }
}

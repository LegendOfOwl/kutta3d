//! Two designs side by side: A is the scene that is edited, B a frozen copy of an earlier state. B
//! has a flow, a renderer and a fast analysis of its own; everything else (air, angle, camera,
//! layers) is that of A. Both flows have the same box and cells and take the same steps.

use crate::shell::app::Studio;
use k3d_core::{
    analysis::{
        compare::Table,
        readout::Readout,
        wing::{self, Analysis},
    },
    flow::{
        engine::Engine,
        pair::{self, Pair, Side, follow_analysis},
        tuning::{self, TooWeak},
    },
    text::Message,
};
use eframe::{egui::TextureId, egui_wgpu::RenderState};
use k3d_geom::scene::Scene;
use k3d_render::Camera;
use std::sync::Arc;

/// A comparison in the window.
pub struct Comparison {
    pub pair: Pair,
    pub analysis: Analysis,
    pub readout: Readout,
    pub texture: TextureId,
    /// Cells and memory of the tunnel before.
    tunnel: (u32, u64),
    /// Both flows advanced in this frame.
    pub running: bool,
    /// The camera before, and as it was set for the two pictures.
    camera: [Camera; 2],
    /// B is another model than A: look again when it is there.
    look_again: bool,
}

impl Comparison {
    fn new(first: &mut Engine, design: Arc<Scene>, million_cells: u32, render_state: &RenderState) -> Self {
        let tunnel = (first.tunnel.million_cells, first.tunnel.memory_budget);
        let mut pair = Pair::new(first, design, million_cells);
        let (w, h) = first.render.size();
        pair.engine.render.resize(w, h);
        let texture = render_state.renderer.write().register_native_texture(
            &render_state.device,
            pair.engine.render.output(),
            wgpu::FilterMode::Linear,
        );
        let look_again = **pair.design() != *first.scene;
        Comparison {
            pair,
            analysis: Analysis::spawn(),
            readout: Readout::default(),
            texture,
            tunnel,
            running: false,
            camera: [first.camera; 2],
            look_again,
        }
    }
}

impl Studio {
    /// The flow of the design B.
    pub fn engine_b(&self) -> Option<&Engine> {
        self.compare.as_ref().map(|c| &c.pair.engine)
    }

    /// Why two flows cannot run on this card, or the cells for each of them.
    pub fn comparable(&self) -> Result<u32, TooWeak> {
        if self.software {
            return Err(TooWeak::Speed);
        }
        let e = &self.engine;
        let cells = e.sim.as_ref().map(|s| s.domain().cells() as f32 / 1e6);
        let per_million = e.controller.step_ms().zip(cells).map(|(ms, cells)| ms / cells);
        tuning::common(&e.tunnel, per_million)
    }

    /// Freeze the present design as B, or end the comparison.
    pub fn toggle_comparison(&mut self) {
        let design = self.history.beside.is_none().then(|| self.history.scene.clone());
        self.compare_with(design);
    }

    /// B becomes this design; None ends the comparison. One step of undo.
    pub fn compare_with(&mut self, design: Option<Arc<Scene>>) {
        if design.is_none() && self.history.beside.is_none() {
            return;
        }
        if self.compare.is_none()
            && let Err(why) = self.comparable()
        {
            return self.show_message(why.message());
        }
        self.engine.go_live();
        self.note_setup();
        self.history.set_beside(design);
    }

    /// A becomes the present design as B again.
    pub fn update_beside(&mut self) {
        self.compare_with(Some(self.history.scene.clone()));
    }

    /// Edit B and keep A.
    pub fn swap_designs(&mut self) {
        self.end_sweep();
        self.note_setup();
        // The size that the other design has in the comparison, see `Engine::mirror`.
        let before = self.history.scene.lead_length();
        if self.history.swap() {
            self.keep_real_size(before);
            // The open file holds the other design; saving must not write this one over it.
            self.file = None;
            self.after_history_jump();
        }
    }

    /// Bring the second flow in line with the undo history, which decides whether there is one.
    pub fn follow_comparison(&mut self) {
        let full = std::mem::take(&mut self.engine.out_of_memory);
        let refused = std::mem::take(&mut self.engine.tunnel_refused);
        if let Some(c) = &mut self.compare {
            let error = c.pair.engine.error.take();
            if !(full || refused || c.pair.engine.tunnel_refused) {
                // Such as an unstable flow, which starts anew by itself.
                self.engine.error = self.engine.error.take().or(error);
            } else {
                let reason = error.or_else(|| self.engine.error.take());
                self.history.beside = None;
                self.close_comparison();
                let reason = match reason {
                    Some(m) if !full => m.text(self.lang).to_string(),
                    _ => TooWeak::Memory.message().text(self.lang).to_string(),
                };
                self.engine.error = Some(Message::with_detail("Karşılaştırma bitti", "The comparison ended", reason));
                return;
            }
        }
        match (self.history.beside.clone(), &mut self.compare) {
            (None, None) => {}
            (None, Some(_)) => self.close_comparison(),
            (Some(design), None) => match self.comparable() {
                Ok(cells) => self.open_comparison(design, cells),
                Err(why) => {
                    self.history.beside = None;
                    self.show_message(why.message());
                }
            },
            (Some(design), Some(c)) => {
                if !Arc::ptr_eq(&design, c.pair.design()) {
                    if *design == **c.pair.design() {
                        self.history.beside = Some(c.pair.design().clone());
                    } else {
                        c.pair.set_design(&mut self.engine, design);
                    }
                }
            }
        }
        let Some(c) = &mut self.compare else { return };
        c.running = c.pair.follow(&mut self.engine);
        if c.running && std::mem::take(&mut c.look_again) {
            self.frame_models();
        }
    }

    /// Point the camera at the model, or at both.
    pub fn frame_models(&mut self) {
        let other = self.compare.as_ref().and_then(|c| c.pair.engine.bounds());
        self.engine.frame_beside(other);
        if let Some(c) = &mut self.compare {
            c.camera[1] = self.engine.camera;
        }
    }

    fn open_comparison(&mut self, design: Arc<Scene>, cells: u32) {
        let render_state = self.render_state().clone();
        self.compare = Some(Comparison::new(&mut self.engine, design, cells, &render_state));
        self.engine.metrics.polar.clear();
        self.frame_soon();
    }

    fn close_comparison(&mut self) {
        let Some(c) = self.compare.take() else { return };
        self.render_state().renderer.write().free_texture(&c.texture);
        c.pair.end(&mut self.engine, c.tunnel);
        self.change_tunnel();
        self.analysis.beside = None;
        self.engine.lattice.beside = None;
        if self.engine.camera == c.camera[1] {
            self.engine.camera = c.camera[0];
        }
    }

    /// The fast analysis of B, for the same real size, speed and air.
    pub fn analyse_beside(&mut self) {
        let Some(c) = &mut self.compare else { return };
        let settings = self.analysis.settings;
        c.analysis.settings = wing::Settings { stability: false, ..settings };
        follow_analysis(&mut c.pair.engine, &mut c.analysis, &mut c.readout);
        c.pair.engine.lattice.beside.clone_from(&self.analysis.report);
        self.engine.lattice.beside.clone_from(&c.analysis.report);
        self.analysis.beside.clone_from(&c.analysis.report);
    }

    /// A drop of rain released at the same place in both flows.
    pub fn follow_drop(&mut self, aim: glam::Vec3) {
        let from = self.engine.follow_drop(aim);
        if let (Some(c), Some(from)) = (&mut self.compare, from) {
            c.pair.engine.render.follow(from);
        }
    }

    pub fn unfollow_drop(&mut self) {
        self.engine.render.unfollow();
        if let Some(c) = &mut self.compare {
            c.pair.engine.render.unfollow();
        }
    }
}

/// The tables that can be shown, the more reliable one first.
pub fn tables(app: &Studio) -> (Option<Table>, Option<Table>) {
    let Some(c) = &app.compare else { return (None, None) };
    let a = Side { engine: &app.engine, report: app.analysis.report.as_ref(), readout: &app.readout };
    let b = Side { engine: &c.pair.engine, report: c.analysis.report.as_ref(), readout: &c.readout };
    pair::tables(&a, &b)
}

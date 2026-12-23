//! Opening the graphics card, and pictures from it.

use crate::i18n::Message;
use eframe::egui_wgpu::WgpuSetupExisting;
use k3d_render::Renderer;
use k3d_sim::{
    Solver,
    gpu::{Wanted, adapters},
};
use std::{path::Path, sync::mpsc};
use wgpu::*;

/// The graphics cards that are left to try, best first.
pub struct Cards {
    left: Box<dyn Iterator<Item = (Instance, Adapter)>>,
    wanted: Wanted,
    plain: bool,
    /// Why those before did not work.
    failures: Vec<String>,
}

impl Cards {
    /// With `plain` a card gets nothing beyond what every one has: for checking the fallbacks.
    pub fn new(wanted: &Wanted, plain: bool) -> Self {
        Cards { left: Box::new(adapters(wanted)), wanted: wanted.clone(), plain, failures: vec![] }
    }

    /// The next card that works.
    pub fn open(&mut self) -> Result<WgpuSetupExisting, Message> {
        while let Some((instance, adapter)) = self.left.next() {
            match unusable(&adapter).map_or_else(|| self.device(&adapter), Err) {
                Ok((device, queue)) => return Ok(WgpuSetupExisting { instance, adapter, device, queue }),
                Err(e) => self.failed(&adapter, e),
            }
        }
        Err(self.explain())
    }

    /// The card opened, but cannot be used after all.
    pub fn failed(&mut self, adapter: &Adapter, why: impl std::fmt::Display) {
        let info = adapter.get_info();
        self.failures.push(format!("{} ({}): {why}", info.name, info.backend));
    }

    fn device(&self, adapter: &Adapter) -> Result<(Device, Queue), String> {
        let (features, limits) = if self.plain {
            (Features::empty(), Limits::default())
        } else {
            (
                Solver::required_features(adapter) | Renderer::required_features(adapter),
                Solver::required_limits(adapter).or_better_values_from(&Renderer::required_limits(adapter)),
            )
        };
        let desc = DeviceDescriptor {
            required_features: features,
            required_limits: limits,
            // Large blocks fragment: after a few new tunnels half a gigabyte lay unused in them.
            memory_hints: MemoryHints::MemoryUsage,
            ..Default::default()
        };
        pollster::block_on(adapter.request_device(&desc)).map_err(|e| e.to_string())
    }

    fn explain(&self) -> Message {
        let details = if self.failures.is_empty() { String::new() } else { format!("\n\n{}", self.failures.join("\n")) };
        if !self.wanted.is_any() && self.failures.is_empty() {
            return Message::new(
                "İstenen ekran kartı bulunamadı. Bilgisayardaki kartları --list-gpus gösterir.",
                "The graphics card asked for was not found. --list-gpus shows the ones in this computer.",
            );
        }
        Message::new(
            format!("Kutta 3D bu bilgisayarın ekran kartını kullanamıyor. Vulkan veya DirectX 12 destekleyen bir ekran kartı ve güncel sürücüsü gerekir. Sürücüyü NVIDIA, AMD veya Intel sitesinden güncelleyip yeniden deneyin.{details}"),
            format!("Kutta 3D cannot use the graphics card of this computer. It needs one that supports Vulkan or DirectX 12, with a recent driver. Update the driver from the site of NVIDIA, AMD or Intel and try again.{details}"),
        )
    }
}

const INTEL: u32 = 0x8086;

/// Why this card cannot be used, if so.
fn unusable(adapter: &Adapter) -> Option<String> {
    let needed = DownlevelFlags::COMPUTE_SHADERS | DownlevelFlags::VERTEX_STORAGE | DownlevelFlags::FRAGMENT_STORAGE;
    let missing = needed - adapter.get_downlevel_capabilities().flags;
    let mut lacks: Vec<String> = missing.iter_names().map(|(name, _)| format!("no {name}")).collect();
    Limits::default().check_limits_with_fail_fn(&adapter.limits(), false, |name, needed, has| {
        lacks.push(format!("{name} {has} of {needed}"));
    });
    let info = adapter.get_info();
    // Checked on a UHD Graphics with driver 32.0.101.6790: forces of zero and half-drawn pictures,
    // without any error. Vulkan is right on the same chip and comes with the same driver.
    if info.vendor == INTEL && info.backend == Backend::Dx12 {
        lacks.push("wrong results through DirectX 12, use Vulkan".into());
    }
    (!lacks.is_empty()).then(|| lacks.join(", "))
}

/// For `--list-gpus`: one card and backend per line.
pub fn list(wanted: &Wanted) -> String {
    let mut lines = vec![];
    // One backend at a time, because a discrete card would hide the backends after it.
    for backend in k3d_sim::gpu::BACKENDS.into_iter().filter(|b| wanted.backend.is_none_or(|w| w == *b)) {
        for (_, adapter) in adapters(&Wanted { backend: Some(backend), ..wanted.clone() }) {
            let info = adapter.get_info();
            let kind = match info.device_type {
                DeviceType::DiscreteGpu => "discrete",
                DeviceType::IntegratedGpu => "integrated",
                DeviceType::Cpu => "software, very slow",
                DeviceType::VirtualGpu | DeviceType::Other => "other",
            };
            let driver = format!("{} {}", info.driver, info.driver_info);
            let memory = memory_mib(&adapter).map_or(String::new(), |m| format!(" | {m} MiB"));
            let half = if Solver::compact(adapter.features()) { "16-bit" } else { "32-bit" };
            let verdict = unusable(&adapter).map_or("usable".into(), |why| format!("not usable: {why}"));
            lines.push(format!("{} | {kind} | {} | driver {}{memory} | {half} | {verdict}", info.name, info.backend, driver.trim()));
        }
    }
    if lines.is_empty() { "no graphics card found".into() } else { lines.join("\n") }
}

/// Graphics memory of the card, or the part of the computer's memory that it may use. `None`
/// where the system does not tell.
fn memory_mib(adapter: &Adapter) -> Option<u64> {
    // SAFETY: the handles are only asked for properties, while `adapter` keeps them alive.
    #[cfg(any(windows, target_os = "linux"))]
    if let Some(card) = unsafe { adapter.as_hal::<hal::api::Vulkan>() } {
        const DEVICE_LOCAL: u32 = 1;
        let instance = card.shared_instance().raw_instance();
        let memory = unsafe { instance.get_physical_device_memory_properties(card.raw_physical_device()) };
        let heaps = &memory.memory_heaps[..memory.memory_heap_count as usize];
        return heaps.iter().filter(|h| h.flags.as_raw() & DEVICE_LOCAL != 0).map(|h| h.size >> 20).max();
    }
    #[cfg(windows)]
    if let Some(card) = unsafe { adapter.as_hal::<hal::api::Dx12>() } {
        let memory = unsafe { card.raw_adapter().GetDesc() }.ok()?;
        let shares = adapter.get_info().device_type != DeviceType::DiscreteGpu;
        let bytes = if shares { memory.SharedSystemMemory } else { memory.DedicatedVideoMemory };
        return Some(bytes as u64 >> 20);
    }
    None
}

/// Graphics memory that other programs leave, roughly. `None` where the system does not tell.
pub fn free_mib(adapter: &Adapter) -> Option<u64> {
    nvidia_free_mib(adapter).or_else(|| Some(memory_mib(adapter)? * 3 / 4))
}

fn nvidia_free_mib(adapter: &Adapter) -> Option<u64> {
    let info = adapter.get_info();
    if info.vendor != 0x10de {
        return None;
    }
    let mut cmd = std::process::Command::new("nvidia-smi");
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x08000000);
    }
    let out = cmd.args(["--query-gpu=name,memory.free", "--format=csv,noheader,nounits"]).output().ok()?;
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter_map(|l| l.rsplit_once(','))
        .find(|(name, _)| name.trim() == info.name)
        .and_then(|(_, m)| m.trim().parse().ok())
}
pub fn save(e: &crate::engine::Engine, path: &Path) -> Result<(), String> {
    let (w, h) = e.render.size();
    image::save_buffer(path, &pixels(e)?, w, h, image::ColorType::Rgba8).map_err(|e| e.to_string())
}
/// The picture as RGBA, row by row.
pub fn pixels(e: &crate::engine::Engine) -> Result<Vec<u8>, String> {
    let (w, h) = e.render.size();
    let row = (w * 4).next_multiple_of(256);
    let buf = e.dev.create_buffer(&BufferDescriptor {
        label: Some("capture"),
        size: u64::from(row) * u64::from(h),
        usage: BufferUsages::MAP_READ | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let mut enc = e.dev.create_command_encoder(&Default::default());
    enc.copy_texture_to_buffer(
        e.render.output_texture().as_image_copy(),
        TexelCopyBufferInfo {
            buffer: &buf,
            layout: TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: None },
        },
        Extent3d { width: w, height: h, depth_or_array_layers: 1 },
    );
    e.queue.submit([enc.finish()]);
    let (tx, rx) = mpsc::channel();
    buf.map_async(MapMode::Read, .., move |r| {
        let _ = tx.send(r);
    });
    e.dev.poll(PollType::wait_indefinitely()).map_err(|e| e.to_string())?;
    rx.recv().map_err(|e| e.to_string())?.map_err(|e| e.to_string())?;
    let data = buf.get_mapped_range(..).map_err(|e| e.to_string())?;
    let mut px = Vec::with_capacity(w as usize * h as usize * 4);
    data.chunks(row as usize).for_each(|l| px.extend_from_slice(&l[..w as usize * 4]));
    Ok(px)
}

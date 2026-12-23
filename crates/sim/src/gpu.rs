//! Which graphics card to use, and a headless device for tests, examples and command-line runs.

use crate::Solver;
use wgpu::{Adapter, Backends, DeviceType, Instance};

/// What the program runs on, best first. Whatever a system does not have stays empty.
pub const BACKENDS: [Backends; 3] = [Backends::VULKAN, Backends::METAL, Backends::DX12];

/// Restricts the choice of the graphics card.
#[derive(Clone, Default, Debug, PartialEq)]
pub struct Wanted {
    /// Part of its name, in capitals or not.
    pub name: Option<String>,
    pub backend: Option<Backends>,
}

impl Wanted {
    pub fn is_any(&self) -> bool {
        *self == Self::default()
    }

    /// What the environment variable `KUTTA3D_GPU` asks for, for tests and examples: `intel`,
    /// `dx12` or `intel/dx12`.
    pub fn from_env() -> Wanted {
        let text = std::env::var("KUTTA3D_GPU").unwrap_or_default();
        let mut wanted = Wanted::default();
        for part in text.split('/').filter(|p| !p.is_empty()) {
            match backend(part) {
                Some(b) => wanted.backend = Some(b),
                None => wanted.name = Some(part.into()),
            }
        }
        wanted
    }
}

pub fn backend(name: &str) -> Option<Backends> {
    match name.to_lowercase().as_str() {
        "vulkan" => Some(Backends::VULKAN),
        "dx12" => Some(Backends::DX12),
        "metal" => Some(Backends::METAL),
        _ => None,
    }
}

/// Real cards before those that share the memory of the computer, and programs that only imitate
/// a card (WARP, lavapipe) last.
fn rank(kind: DeviceType) -> u8 {
    match kind {
        DeviceType::DiscreteGpu => 0,
        DeviceType::IntegratedGpu => 1,
        DeviceType::VirtualGpu | DeviceType::Other => 2,
        DeviceType::Cpu => 3,
    }
}

/// The graphics cards in the order in which they should be tried. A backend is only looked at when
/// those before it have no discrete card left, because looking takes a moment. The same card
/// comes once per backend.
pub fn adapters(wanted: &Wanted) -> impl Iterator<Item = (Instance, Adapter)> + use<> {
    let Wanted { name, backend } = wanted.clone();
    let name = name.unwrap_or_default().to_lowercase();
    let mut backends = BACKENDS.into_iter().filter(move |b| backend.is_none_or(|w| w == *b));
    let mut found: Vec<(Instance, Adapter)> = vec![];
    std::iter::from_fn(move || {
        while found.first().is_none_or(|(_, a)| rank(a.get_info().device_type) > 0) {
            let Some(backends) = backends.next() else { break };
            let instance = Instance::new(wgpu::InstanceDescriptor {
                backends,
                ..wgpu::InstanceDescriptor::new_without_display_handle()
            });
            let adapters = pollster::block_on(instance.enumerate_adapters(backends));
            let fits = |a: &Adapter| a.get_info().name.to_lowercase().contains(&name);
            found.extend(adapters.into_iter().filter(fits).map(|a| (instance.clone(), a)));
            found.sort_by_key(|(_, a)| rank(a.get_info().device_type)); // keeps the order of the backends
        }
        (!found.is_empty()).then(|| found.remove(0))
    })
}

pub struct Gpu {
    pub adapter: wgpu::Adapter,
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
}

/// Open the best graphics card without a window, or the one that `Wanted::from_env` names.
pub fn headless() -> Result<Gpu, String> {
    let (_, adapter) = adapters(&Wanted::from_env()).next().ok_or("no GPU adapter found")?;
    let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
        label: Some("k3d headless"),
        required_features: Solver::required_features(&adapter),
        required_limits: Solver::required_limits(&adapter),
        ..Default::default()
    }))
    .map_err(|e| e.to_string())?;
    Ok(Gpu { adapter, device, queue })
}

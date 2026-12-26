//! Draws the flow into a texture that the window shows.

use crate::{Gas, Symmetry};
use bytemuck::{Pod, Zeroable};

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Shade {
    #[default]
    Shocks,
    Mach,
    Pressure,
    Temperature,
    /// What shocks have cost: see `entropy`. Its scale is logarithmic, or a weak shock could not be seen beside a strong one.
    Entropy,
}

/// Which part of the flow to draw, and how.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Look {
    pub shade: Shade,
    /// Lower left corner of the picture and lengths per pixel.
    pub corner: [f32; 2],
    pub pixel: f32,
    /// Ends of the scale. For the entropy the lower one is also what counts as nothing, above and below zero.
    pub scale: [f32; 2],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Uniform {
    corner: [f32; 2],
    pixel: f32,
    dx: f32,
    n: [u32; 2],
    mirror: u32,
    shade: u32,
    scale: [f32; 2],
    height: f32,
    pad: f32,
}

pub struct Picture {
    pipeline: wgpu::RenderPipeline,
    uniform: wgpu::Buffer,
    texture: wgpu::Texture,
    pub view: wgpu::TextureView,
}

fn texture(device: &wgpu::Device, size: [u32; 2]) -> wgpu::Texture {
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some("gas picture"),
        size: wgpu::Extent3d { width: size[0].max(1), height: size[1].max(1), depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    })
}

impl Picture {
    pub fn new(device: &wgpu::Device, size: [u32; 2]) -> Picture {
        let module = device.create_shader_module(wgpu::include_wgsl!("picture.wgsl"));
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("gas picture"),
            layout: None,
            vertex: wgpu::VertexState { module: &module, entry_point: Some("corners"), compilation_options: Default::default(), buffers: &[] },
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("paint"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::TextureFormat::Rgba8Unorm.into())],
            }),
            multiview_mask: None,
            cache: None,
        });
        let texture = texture(device, size);
        let view = texture.create_view(&Default::default());
        Picture { pipeline, uniform: crate::uniform(device, &Uniform::zeroed()), texture, view }
    }

    pub fn size(&self) -> [u32; 2] {
        [self.texture.width(), self.texture.height()]
    }

    /// Returns whether there is a new texture to tell the window about.
    pub fn resize(&mut self, device: &wgpu::Device, size: [u32; 2]) -> bool {
        let size = size.map(|n| n.clamp(1, 8192));
        if self.size() == size {
            return false;
        }
        self.texture = texture(device, size);
        self.view = self.texture.create_view(&Default::default());
        true
    }

    pub fn draw(&self, device: &wgpu::Device, queue: &wgpu::Queue, encoder: &mut wgpu::CommandEncoder, gas: &Gas, look: &Look) {
        let uniform = Uniform {
            corner: look.corner,
            pixel: look.pixel,
            dx: gas.grid.dx,
            n: gas.grid.n,
            mirror: u32::from(gas.symmetry != Symmetry::Open),
            shade: look.shade as u32,
            scale: look.scale,
            height: self.size()[1] as f32,
            pad: 0.0,
        };
        queue.write_buffer(&self.uniform, 0, bytemuck::bytes_of(&uniform));
        let [air, depths] = gas.buffers();
        let entries: Vec<_> = [&self.uniform, air, depths].iter().enumerate().map(|(i, b)| wgpu::BindGroupEntry { binding: i as u32, resource: b.as_entire_binding() }).collect();
        let group = device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("gas picture"), layout: &self.pipeline.get_bind_group_layout(0), entries: &entries });
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("gas picture"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &self.view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(0, &group, &[]);
        pass.draw(0..3, 0..1);
    }
}

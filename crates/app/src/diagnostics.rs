//! Memory use, for the `log` and `state` commands of test scripts.

/// Memory of this process in MiB, or None where the system does not tell: (in RAM, private). The
/// private part includes what the graphics driver maps.
#[cfg(windows)]
pub fn process_mib() -> Option<(f32, f32)> {
    #[repr(C)]
    #[derive(Default)]
    struct Counters {
        size: u32,
        page_faults: u32,
        peak_working_set: usize,
        working_set: usize,
        quotas: [usize; 4],
        pagefile: usize,
        peak_pagefile: usize,
        private: usize,
    }
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetCurrentProcess() -> *mut std::ffi::c_void;
        fn K32GetProcessMemoryInfo(process: *mut std::ffi::c_void, counters: *mut Counters, size: u32) -> i32;
    }
    let size = size_of::<Counters>() as u32;
    let mut counters = Counters { size, ..Default::default() };
    // SAFETY: the struct has the layout of PROCESS_MEMORY_COUNTERS_EX and its size is passed along.
    let ok = unsafe { K32GetProcessMemoryInfo(GetCurrentProcess(), &mut counters, size) };
    (ok != 0).then(|| (counters.working_set as f32 / 1048576.0, counters.private as f32 / 1048576.0))
}

#[cfg(not(windows))]
pub fn process_mib() -> Option<(f32, f32)> {
    const PAGE: f32 = 4096.0;
    let text = std::fs::read_to_string("/proc/self/statm").ok()?;
    let pages: Vec<f32> = text.split_whitespace().filter_map(|n| n.parse().ok()).collect();
    let mib = |n: usize| pages.get(n).map(|pages| pages * PAGE / 1048576.0);
    Some((mib(1)?, mib(5)?))
}

/// GPU memory that this program holds, in MiB: (in use, reserved from the driver).
pub fn gpu_mib(device: &wgpu::Device) -> Option<(f32, f32)> {
    let report = device.generate_allocator_report()?;
    let mib = |bytes: u64| bytes as f32 / 1048576.0;
    Some((mib(report.total_allocated_bytes), mib(report.total_reserved_bytes)))
}

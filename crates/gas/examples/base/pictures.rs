//! Files for `numpy`: slices through the last moment and the means by slice and ring.

use k3d_gas::les::{Les, SUMS, primitive};

/// The numbers as a file of numpy.
fn numpy(path: &str, shape: &[usize], data: &[f32]) {
    let shape: String = shape.iter().map(|n| format!("{n},")).collect();
    let mut head = format!("{{'descr': '<f4', 'fortran_order': False, 'shape': ({shape}), }}");
    while (head.len() + 11) % 64 != 0 {
        head.push(' ');
    }
    head.push('\n');
    let mut bytes = b"\x93NUMPY\x01\x00".to_vec();
    bytes.extend((head.len() as u16).to_le_bytes());
    bytes.extend(head.as_bytes());
    bytes.extend(data.iter().flat_map(|v| v.to_le_bytes()));
    std::fs::write(path, bytes).unwrap();
}

pub fn slices(out: &str, les: &Les, at: &[f64]) {
    let state = les.state();
    let n = les.space.n();
    for (axis, name) in ["x", "y", "z"].iter().enumerate() {
        let faces: Vec<f32> = les.space.axes[axis].0.iter().map(|v| *v as f32).collect();
        numpy(&format!("{}-{name}.npy", out), &[faces.len()], &faces);
    }
    let air = |c: [usize; 3]| {
        let k = 5 * les.space.place(c);
        primitive(&state[k..k + 5])
    };
    let z = les.space.axes[2].find(1e-6);
    let middle: Vec<f32> = (0..n[0] * n[1]).flat_map(|i| air([i / n[1], i % n[1], z])).collect();
    numpy(&format!("{}-middle.npy", out), &[n[0], n[1], 5], &middle);
    let limited = les.limited();
    let middle: Vec<f32> = (0..n[0] * n[1]).map(|i| limited[les.space.place([i / n[1], i % n[1], z])]).collect();
    numpy(&format!("{}-limited.npy", out), &[n[0], n[1]], &middle);
    for x in at {
        let k = les.space.axes[0].find(*x);
        let slice: Vec<f32> = (0..n[2] * n[1]).flat_map(|i| air([k, i % n[1], i / n[1]])).collect();
        numpy(&format!("{}-at{x}.npy", out), &[n[2], n[1], 5], &slice);
    }
}

/// `SUMS` numbers and the count of cells for every slice and ring.
pub fn means(out: &str, means: &[f64], slices: usize) {
    let data: Vec<f32> = means.iter().map(|v| *v as f32).collect();
    numpy(&format!("{out}-mean.npy"), &[slices, data.len() / slices / (SUMS + 1), SUMS + 1], &data);
}

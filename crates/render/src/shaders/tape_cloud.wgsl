// The volume smoke of a recording. Most of the tunnel is clean air, so a moment holds only the blocks of 4 x 4 x 4
// places that have smoke, in any order. A place is one cell, or 2 x 2 x 2 of them in a recording that would get too large.
// A block: its number | the least and the largest density in it, 16 bits each | the sense of rotation, 4 bits for each
// eighth of it | the density of its places between those two, 4 bits each.
const BLOCK: u32 = 11u;

fn block_count(places: vec3u) -> vec3u { return (places + 3u) / 4u; }
fn place_in(block: vec3u, i: u32) -> vec3u { return 4u * block + vec3u(i % 4u, i / 4u % 4u, i / 16u); }
// Which eighth of its block a place lies in.
fn eighth(i: u32) -> u32 { return (i % 4u) / 2u + 2u * ((i / 4u % 4u) / 2u) + 4u * (i / 32u); }

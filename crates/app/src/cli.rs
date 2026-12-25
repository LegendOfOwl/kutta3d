//! Command line.

use k3d_sim::gpu::{self, Wanted};
use std::path::PathBuf;

pub const USAGE: &str = "\
kutta3d [--preset NAME | --scene FILE] [--lang tr|en] [--fullscreen] [--hide-ui] [--udp ADDR] [--demo SECONDS]
        [--shot FILE.png --seconds N --size WxH] [--film PLAN.json --out FOLDER [--only NAMES] [--still T]]
        [--gpu NAME] [--backend vulkan|dx12] [--list-gpus] [--cells MILLIONS]

  --shot     render the flow without a window, after N seconds of flow at 1.5 chord passages per second
  --udp      listen for text commands such as 'AOA 5', 'SPD 0.08', 'MODE pressure', 'DEMO 30';
             ':9000' accepts this computer only, '0.0.0.0:9000' the whole network
  --film     render the shots of a plan to video files in the folder --out (see film.rs; needs ffmpeg);
             --only a,b picks shots, --still T saves one picture of second T instead
  --demo     move the model by itself after this many seconds without input
  --gpu      use the graphics card with this in its name, for example --gpu intel
  --backend  talk to it through Vulkan or DirectX 12
  --list-gpus  print the graphics cards of this computer and whether they can be used
  --cells    resolution: 1, 3, 5, 8, 12, 20 or 30 million cells, if the graphics card holds them";

pub const DEFAULT_SIZE: [u32; 2] = [1600, 900];

/// `--ui-shot`, `--open`, `--script` and `--scale` exist for checking the interface, `--plain` and
/// `--first-start` for checking what weaker graphics cards get. They are not in the usage text.
#[derive(Clone)]
pub struct Options {
    pub preset: String,
    /// It was asked for by name.
    pub preset_chosen: bool,
    pub scene: Option<PathBuf>,
    pub shot: Option<PathBuf>,
    pub film: Option<PathBuf>,
    pub out: Option<PathBuf>,
    pub only: String,
    pub still: Option<f32>,
    pub ui_shot: Option<PathBuf>,
    pub script: Option<String>,
    pub seconds: f32,
    /// None: as it was in the last run.
    pub size: Option<[u32; 2]>,
    pub open: String,
    pub scale: Option<f32>,
    pub english: Option<bool>,
    pub fullscreen: bool,
    pub hide_ui: bool,
    pub udp: Option<String>,
    pub demo: f32,
    /// Million cells; none = what suits the graphics card.
    pub cells: Option<u32>,
    pub gpu: Wanted,
    pub list_gpus: bool,
    pub plain: bool,
    /// Measure the card as on the first start, whatever is remembered.
    pub first_start: bool,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            preset: "wing".into(),
            preset_chosen: false,
            scene: None,
            shot: None,
            film: None,
            out: None,
            only: String::new(),
            still: None,
            ui_shot: None,
            script: None,
            seconds: 4.0,
            size: None,
            open: String::new(),
            scale: None,
            english: None,
            fullscreen: false,
            hide_ui: false,
            udp: None,
            demo: 0.0,
            cells: None,
            gpu: Wanted::default(),
            list_gpus: false,
            plain: false,
            first_start: false,
        }
    }
}

/// `Ok(None)` means that help was asked for.
pub fn parse(args: impl IntoIterator<Item = String>) -> Result<Option<Options>, String> {
    let mut o = Options::default();
    let mut args = args.into_iter();
    while let Some(key) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("missing value for {key}"));
        match key.as_str() {
            "--preset" => (o.preset, o.preset_chosen) = (value()?, true),
            "--scene" => o.scene = Some(value()?.into()),
            "--shot" => o.shot = Some(value()?.into()),
            "--film" => o.film = Some(value()?.into()),
            "--out" => o.out = Some(value()?.into()),
            "--only" => o.only = value()?,
            "--still" => o.still = Some(number(&value()?, 0.0, 600.0)?),
            "--ui-shot" => o.ui_shot = Some(value()?.into()),
            "--script" => o.script = Some(value()?),
            "--seconds" => o.seconds = number(&value()?, 0.0, 600.0)?,
            "--size" => o.size = Some(size(&value()?)?),
            "--lang" => {
                o.english = match value()?.as_str() {
                    "en" => Some(true),
                    "tr" => Some(false),
                    other => return Err(format!("unknown language {other}")),
                }
            }
            "--scale" => o.scale = Some(number(&value()?, 0.7, 2.5)?),
            "--open" => o.open = value()?,
            "--fullscreen" => o.fullscreen = true,
            "--hide-ui" => o.hide_ui = true,
            "--udp" => o.udp = Some(value()?),
            "--demo" => o.demo = number(&value()?, 0.0, 86400.0)?,
            "--cells" => o.cells = Some(number(&value()?, 1.0, 30.0)? as u32),
            "--gpu" => o.gpu.name = Some(value()?),
            "--backend" => {
                let name = value()?;
                o.gpu.backend = Some(gpu::backend(&name).ok_or_else(|| format!("unknown backend {name}"))?);
            }
            "--list-gpus" => o.list_gpus = true,
            "--plain" => o.plain = true,
            "--first-start" => o.first_start = true,
            "--help" | "-h" => return Ok(None),
            _ => return Err(format!("unknown option {key}\n\n{USAGE}")),
        }
    }
    if o.film.is_some() != o.out.is_some() {
        return Err("--film and --out belong together".into());
    }
    Ok(Some(o))
}

fn number(text: &str, min: f32, max: f32) -> Result<f32, String> {
    match text.parse::<f32>() {
        Ok(v) if (min..=max).contains(&v) => Ok(v),
        _ => Err(format!("expected a number from {min} to {max}, got {text}")),
    }
}

fn size(text: &str) -> Result<[u32; 2], String> {
    let parts: Vec<u32> = text.split('x').filter_map(|n| n.parse().ok()).collect();
    match parts[..] {
        [w, h] if (16..=8192).contains(&w) && (16..=8192).contains(&h) => Ok([w, h]),
        _ => Err(format!("expected a size such as 1600x900, got {text}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(line: &str) -> Result<Option<Options>, String> {
        parse(line.split_whitespace().map(String::from))
    }

    #[test]
    fn options() {
        let o = run("--preset car --size 800x600 --lang en --demo 30").unwrap().unwrap();
        assert!(o.preset == "car" && o.size == Some([800, 600]) && o.english == Some(true) && o.demo == 30.0);
        let o = run("--gpu Intel --backend DX12 --list-gpus").unwrap().unwrap();
        assert!(o.gpu.name.as_deref() == Some("Intel") && o.gpu.backend == gpu::backend("dx12") && o.list_gpus);
        assert!(run("--help").unwrap().is_none());
        for bad in ["--size 800", "--film x.json", "--size 0x5", "--seconds NaN", "--preset", "--what", "--lang de", "--gpu", "--backend cuda"] {
            assert!(run(bad).is_err(), "{bad}");
        }
    }
}

//! Control from outside: the text protocol of the 2D original over UDP, and the demo mode that
//! moves the model by itself when nobody touches it.

use k3d_render::Field;
use std::{
    net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, UdpSocket},
    time::Instant,
};

#[derive(Debug, PartialEq)]
pub enum Command {
    Alpha(f32),
    Speed(f32),
    Control(f32),
    Glow(bool),
    Streamlines(bool),
    Smoke(bool),
    Label(bool),
    Mode(Field),
    /// Seconds without input before the demo starts; 0 turns it off.
    Demo(f32),
}

/// One line: a channel name and a value.
pub fn parse(line: &str) -> Option<Command> {
    let mut words = line.split_whitespace();
    let channel = words.next()?.to_ascii_uppercase();
    let value = words.next()?;
    if words.next().is_some() {
        return None;
    }
    if channel == "MODE" {
        let field = match value.to_ascii_lowercase().as_str() {
            "speed" => Field::Speed,
            "pressure" => Field::Cp,
            "vorticity" => Field::Vorticity,
            _ => return None,
        };
        return Some(Command::Mode(field));
    }
    let number = value.parse::<f32>().ok().filter(|v| v.is_finite())?;
    let on = number != 0.0;
    Some(match channel.as_str() {
        "AOA" => Command::Alpha(number),
        "SPD" => Command::Speed(number),
        "CTRL" => Command::Control(number),
        "DEMO" => Command::Demo(number.max(0.0)),
        "GLOW" => Command::Glow(on),
        "STREAMLINES" => Command::Streamlines(on),
        "PARTICLES" => Command::Smoke(on),
        "LABEL" => Command::Label(on),
        _ => return None,
    })
}

/// `host:port`, `:port` for this computer only, or a multicast group. The protocol has no password,
/// so the network has to be asked for by name: `0.0.0.0:port`.
pub fn listen(address: &str) -> std::io::Result<UdpSocket> {
    let address = if address.starts_with(':') { format!("127.0.0.1{address}") } else { address.to_string() };
    let socket = match address.parse::<SocketAddr>() {
        Ok(group) if group.ip().is_multicast() => join_group(group)?,
        _ => UdpSocket::bind(address)?,
    };
    socket.set_nonblocking(true)?;
    Ok(socket)
}

fn join_group(group: SocketAddr) -> std::io::Result<UdpSocket> {
    match group.ip() {
        IpAddr::V4(ip) => {
            let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, group.port()))?;
            socket.join_multicast_v4(&ip, &Ipv4Addr::UNSPECIFIED)?;
            Ok(socket)
        }
        IpAddr::V6(ip) => {
            let socket = UdpSocket::bind((Ipv6Addr::UNSPECIFIED, group.port()))?;
            socket.join_multicast_v6(&ip, 0)?;
            Ok(socket)
        }
    }
}

pub struct Remote {
    socket: Option<UdpSocket>,
    /// Seconds without input before the demo starts; 0 is off.
    pub demo_after: f32,
    last_input: Instant,
}

/// Angles and speed of the demo at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DemoPose {
    pub alpha: f32,
    pub speed: f32,
    pub deflection: f32,
}

impl Remote {
    pub fn new(socket: Option<UdpSocket>, demo_after: f32) -> Self {
        Remote { socket, demo_after, last_input: Instant::now() }
    }

    pub fn note_input(&mut self) {
        self.last_input = Instant::now();
    }

    /// Whether something may happen without any input in the window.
    pub fn is_active(&self) -> bool {
        self.socket.is_some() || self.demo_after > 0.0
    }

    /// The newest command of each channel that arrived since the last call. Never blocks.
    pub fn receive(&mut self) -> Vec<Command> {
        // Far more than the system buffers, so this only stops a sender faster than we can read.
        const MAX_PACKETS_PER_FRAME: usize = 4096;
        let mut commands = vec![];
        let Some(socket) = &self.socket else { return commands };
        let mut buffer = [0u8; 2048];
        for _ in 0..MAX_PACKETS_PER_FRAME {
            let length = match socket.recv(&mut buffer) {
                Ok(length) => length,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                // Windows reports a packet larger than the buffer as an error. Skip it.
                Err(_) => continue,
            };
            for command in String::from_utf8_lossy(&buffer[..length]).lines().filter_map(parse) {
                let channel = std::mem::discriminant(&command);
                commands.retain(|earlier| std::mem::discriminant(earlier) != channel);
                commands.push(command);
            }
        }
        if !commands.is_empty() {
            self.note_input();
        }
        commands
    }

    /// Where the demo wants the model now, or None while someone is using the program.
    pub fn demo_pose(&self) -> Option<DemoPose> {
        let running = self.last_input.elapsed().as_secs_f32() - self.demo_after;
        (self.demo_after > 0.0 && running > 0.0).then(|| demo_pose_at(running))
    }
}

/// Slow sines with unrelated periods, so the motion does not visibly repeat.
fn demo_pose_at(t: f32) -> DemoPose {
    DemoPose {
        alpha: 5.0 + 10.0 * (t * 0.19).sin(),
        speed: 0.075 + 0.015 * (t * 0.24).sin(),
        deflection: 18.0 * (t * 0.23).sin(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wire_format() {
        assert_eq!(parse(" aoA -4.5 "), Some(Command::Alpha(-4.5)));
        assert_eq!(parse("mode PRESSURE"), Some(Command::Mode(Field::Cp)));
        assert_eq!(parse("PARTICLES 0"), Some(Command::Smoke(false)));
        for bad in ["spd NaN", "ctrl inf", "glow", "AOA 1 2", "bad 0", ""] {
            assert!(parse(bad).is_none(), "{bad}");
        }
    }

    #[test]
    fn receives_packets() {
        let socket = listen("127.0.0.1:0").unwrap();
        let to = socket.local_addr().unwrap();
        let mut remote = Remote::new(Some(socket), 0.0);
        assert!(remote.receive().is_empty());
        UdpSocket::bind("127.0.0.1:0").unwrap().send_to(b"AOA 3\nnoise\nGLOW 1\n", to).unwrap();
        std::thread::sleep(std::time::Duration::from_millis(50));
        assert_eq!(remote.receive(), [Command::Alpha(3.0), Command::Glow(true)]);

        // A burst is read at once and only its last values count.
        let sender = UdpSocket::bind("127.0.0.1:0").unwrap();
        for i in 0..200 {
            sender.send_to(format!("AOA {i}\nCTRL 1\nCTRL {i}").as_bytes(), to).unwrap();
        }
        sender.send_to(&[b'x'; 5000], to).unwrap();
        sender.send_to(b"SPD 0.05", to).unwrap();
        std::thread::sleep(std::time::Duration::from_millis(50));
        assert_eq!(remote.receive(), [Command::Alpha(199.0), Command::Control(199.0), Command::Speed(0.05)]);
        assert!(remote.receive().is_empty());
        assert!(listen(":0").unwrap().local_addr().unwrap().ip().is_loopback());
    }

    #[test]
    fn demo_waits_for_idle_and_stays_in_range() {
        assert!(Remote::new(None, 0.0).demo_pose().is_none());
        assert!(Remote::new(None, 60.0).demo_pose().is_none());
        for i in 0..5000 {
            let p = demo_pose_at(i as f32 * 0.1);
            assert!((-6.0..=16.0).contains(&p.alpha) && (0.05..=0.1).contains(&p.speed) && p.deflection.abs() <= 18.0);
        }
    }
}

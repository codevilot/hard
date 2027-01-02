use hard::Source;
use std::{
    io::{self, Read},
    net::{TcpStream, UdpSocket},
    time::{Duration, Instant},
};

const TIMEOUT: Duration = Duration::from_secs(2);
pub fn receive(source: &Source) -> io::Result<String> {
    let bytes = match source {
        Source::Tcp { connect } => {
            let deadline = Instant::now() + TIMEOUT;
            let mut socket = TcpStream::connect_timeout(connect, TIMEOUT)?;
            let mut frame = Vec::new();
            let mut buf = [0; 4096];
            loop {
                let left = deadline
                    .checked_duration_since(Instant::now())
                    .ok_or(io::ErrorKind::TimedOut)?;
                socket.set_read_timeout(Some(left))?;
                let n = socket.read(&mut buf)?;
                if n == 0 {
                    break;
                }
                let end = buf[..n].iter().position(|&b| b == b'\n').unwrap_or(n);
                frame.extend_from_slice(&buf[..end]);
                if frame.len() > 65536 {
                    return Err(io::ErrorKind::InvalidData.into());
                }
                if end < n {
                    break;
                }
            }
            frame
        }
        Source::Udp { bind } => {
            let socket = UdpSocket::bind(bind)?;
            socket.set_read_timeout(Some(TIMEOUT))?;
            let mut frame = vec![0; 65536];
            let n = socket.recv_from(&mut frame)?.0;
            frame.truncate(n);
            frame
        }
        _ => unreachable!(),
    };
    String::from_utf8(bytes).map_err(|_| io::ErrorKind::InvalidData.into())
}

/// Each local TCP client receives one read-only frame from a fresh isolated worker.
pub fn serve(
    path: &std::path::Path,
    device: &hard::Device,
    server: &hard::SocketServer,
) -> Result<(), String> {
    use std::io::Write;
    let listener = std::net::TcpListener::bind(server.listen).map_err(|e| e.to_string())?;
    let args = [
        "observe".into(),
        path.as_os_str().to_owned(),
        "--allow-native".into(),
    ];
    for stream in listener.incoming() {
        let mut stream = stream.map_err(|e| e.to_string())?;
        stream
            .set_write_timeout(Some(TIMEOUT))
            .map_err(|e| e.to_string())?;
        let sample = crate::worker::sample(&args, device, device.joints(), device.name())?;
        let frame = crate::projection(device, &server.publish, &sample)?;
        let _ = writeln!(stream, "{frame}");
    }
    Ok(())
}

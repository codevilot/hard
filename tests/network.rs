#![cfg(feature = "network")]
use std::{
    io::Write,
    net::{TcpListener, UdpSocket},
    process::Command,
    time::Duration,
};
const DATA: &[u8] = b"{\"names\":[\"axis2\",\"axis1\"],\"positions\":[1,2]}\n";

#[test]
fn local_json_observations_require_consent() {
    let file = std::env::temp_dir().join(format!("hard-net-{}.hard", std::process::id()));
    let cli = || {
        let mut c = Command::new(env!("CARGO_BIN_EXE_hard"));
        c.arg("observe").arg(&file);
        c
    };
    for tcp in [true, false] {
        let server = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = if tcp {
            server.local_addr().unwrap()
        } else {
            UdpSocket::bind("127.0.0.1:0")
                .unwrap()
                .local_addr()
                .unwrap()
        };
        let example = if tcp {
            include_str!("../examples/tcp/tcp.hard")
        } else {
            include_str!("../examples/udp/udp.hard")
        };
        let local = example.replace("127.0.0.1:7001", &addr.to_string());
        assert_ne!(example, local, "expected the documented loopback endpoint");
        std::fs::write(&file, local).unwrap();
        assert!(
            String::from_utf8_lossy(&cli().output().unwrap().stderr).contains("--allow-network")
        );
        let mut child = cli()
            .arg("--allow-network")
            .stdout(std::process::Stdio::piped())
            .spawn()
            .unwrap();
        if tcp {
            server.set_nonblocking(true).unwrap();
            for _ in 0..100 {
                if let Ok((mut stream, _)) = server.accept() {
                    stream.write_all(DATA).unwrap();
                    break;
                }
                std::thread::sleep(Duration::from_millis(10));
            }
        } else {
            let sender = UdpSocket::bind("127.0.0.1:0").unwrap();
            for _ in 0..100 {
                if child.try_wait().unwrap().is_some() {
                    break;
                }
                sender.send_to(DATA, addr).unwrap();
                std::thread::sleep(Duration::from_millis(10));
            }
        }
        let out = child.wait_with_output().unwrap();
        assert!(out.status.success());
        let v: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(v["positions"], serde_json::json!([2.0, 1.0]));
    }
    std::fs::remove_file(file).unwrap();
}

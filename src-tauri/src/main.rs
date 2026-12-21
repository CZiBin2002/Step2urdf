#![windows_subsystem = "windows"]

use std::{
    env, fs,
    io::{BufRead, BufReader},
    os::windows::process::CommandExt,
    process::{Child, Command, Stdio},
    sync::Mutex,
};
use tauri::{Manager, WebviewUrl, WebviewWindowBuilder};

struct Engine(Mutex<Child>);

impl Engine {
    fn stop(&self) {
        if let Ok(mut process) = self.0.lock() {
            // Closing the pipe also handles abrupt termination of the parent.
            process.stdin.take();
        }
    }
}

fn launch() -> Result<(), Box<dyn std::error::Error>> {
    let root = env::current_exe()?.parent().unwrap().join("engine");
    let home = env::var_os("STEP2URDF_HOME")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| {
            std::path::PathBuf::from(env::var_os("LOCALAPPDATA").unwrap()).join("Step2URDF")
        });
    fs::create_dir_all(&home)?;
    let log = fs::File::create(home.join("desktop.log"))?;
    let mut process = Command::new(root.join("runtime/python.exe"))
        .current_dir(&root)
        .args(["-B", "-X", "utf8", "-m", "step2urdf.desktop"])
        .env("STEP2URDF_HOME", home)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(log)
        .creation_flags(0x08000000)
        .spawn()?;
    let mut address = String::new();
    BufReader::new(process.stdout.take().unwrap()).read_line(&mut address)?;
    if !address.starts_with("http://127.0.0.1:") {
        return Err(
            "引擎未能启动。请检查是否已打开软件，或查看 %LOCALAPPDATA%\\Step2URDF\\desktop.log。"
                .into(),
        );
    }
    let url = address.trim().parse()?;
    tauri::Builder::default()
        .manage(Engine(Mutex::new(process)))
        .setup(move |app| {
            WebviewWindowBuilder::new(app, "main", WebviewUrl::External(url))
                .title("Step2URDF · CAD 工作台")
                .inner_size(1440., 920.)
                .min_inner_size(980., 640.)
                .disable_drag_drop_handler()
                .build()?;
            Ok(())
        })
        .on_window_event(|window, event| {
            if matches!(event, tauri::WindowEvent::CloseRequested { .. }) {
                window.app_handle().exit(0);
            }
        })
        .build(tauri::generate_context!())?
        .run(|app, event| {
            if matches!(event, tauri::RunEvent::Exit) {
                app.state::<Engine>().stop();
            }
        });
    Ok(())
}

#[link(name = "user32")]
extern "system" {
    fn MessageBoxW(hwnd: isize, message: *const u16, title: *const u16, style: u32) -> i32;
}

fn main() {
    if let Err(err) = launch() {
        let wide = |text: &str| text.encode_utf16().chain([0]).collect::<Vec<_>>();
        unsafe {
            MessageBoxW(
                0,
                wide(&err.to_string()).as_ptr(),
                wide("Step2URDF").as_ptr(),
                0x10,
            );
        }
    }
}

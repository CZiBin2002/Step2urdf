use std::{
    env,
    process::{exit, Command},
};

fn main() -> std::io::Result<()> {
    let exe = env::current_exe()?;
    let root = exe.parent().unwrap().parent().unwrap();
    let status = Command::new(root.join("engine/runtime/python.exe"))
        .args(["-B", "-X", "utf8", "-m", "step2urdf"])
        .args(env::args_os().skip(1))
        .status()?;
    exit(status.code().unwrap_or(1));
}

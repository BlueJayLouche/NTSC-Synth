//! Thread priority and CPU time, for running beside (or inside) a host that must not be
//! disturbed. Everything here does nothing, or answers None, off Windows.

use std::time::Duration;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Priority {
    Lowest,
    BelowNormal,
    Normal,
    /// Two above normal, relative to the process's class.
    Highest,
}

#[cfg(windows)]
mod win {
    pub use windows_sys::Win32::Foundation::{CloseHandle, FILETIME, INVALID_HANDLE_VALUE};
    pub use windows_sys::Win32::System::Diagnostics::ToolHelp::{CreateToolhelp32Snapshot, Thread32First, Thread32Next, TH32CS_SNAPTHREAD, THREADENTRY32};
    pub use windows_sys::Win32::System::ProcessStatus::{GetProcessMemoryInfo, PROCESS_MEMORY_COUNTERS};
    pub use windows_sys::Win32::System::Threading::*;

    pub fn dur(f: FILETIME) -> std::time::Duration {
        std::time::Duration::from_nanos(((f.dwHighDateTime as u64) << 32 | f.dwLowDateTime as u64) * 100)
    }
}

/// Sets the calling thread's priority, relative to its process's class.
pub fn set_thread(p: Priority) {
    #[cfg(windows)]
    unsafe {
        let v = match p {
            Priority::Lowest => win::THREAD_PRIORITY_LOWEST,
            Priority::BelowNormal => win::THREAD_PRIORITY_BELOW_NORMAL,
            Priority::Normal => win::THREAD_PRIORITY_NORMAL,
            Priority::Highest => win::THREAD_PRIORITY_HIGHEST,
        };
        win::SetThreadPriority(win::GetCurrentThread(), v);
    }
    #[cfg(not(windows))]
    let _ = p;
}

/// A named thread that runs at the given priority.
pub fn spawn<T: Send + 'static>(name: &str, p: Priority, f: impl FnOnce() -> T + Send + 'static) -> std::thread::JoinHandle<T> {
    std::thread::Builder::new()
        .name(name.into())
        .spawn(move || {
            set_thread(p);
            f()
        })
        .expect("thread")
}

/// The whole process below normal priority: for the standalone app, never for a host's process.
pub fn below_normal_process() {
    #[cfg(windows)]
    unsafe {
        win::SetPriorityClass(win::GetCurrentProcess(), win::BELOW_NORMAL_PRIORITY_CLASS);
    }
}

/// CPU time the calling thread has used, kernel and user.
pub fn thread_cpu() -> Option<Duration> {
    #[cfg(windows)]
    unsafe {
        let z = win::FILETIME { dwLowDateTime: 0, dwHighDateTime: 0 };
        let (mut a, mut b, mut k, mut u) = (z, z, z, z);
        if win::GetThreadTimes(win::GetCurrentThread(), &mut a, &mut b, &mut k, &mut u) != 0 {
            return Some(win::dur(k) + win::dur(u));
        }
    }
    None
}

/// CPU time the whole process has used, all threads, kernel and user.
pub fn process_cpu() -> Option<Duration> {
    #[cfg(windows)]
    unsafe {
        let z = win::FILETIME { dwLowDateTime: 0, dwHighDateTime: 0 };
        let (mut a, mut b, mut k, mut u) = (z, z, z, z);
        if win::GetProcessTimes(win::GetCurrentProcess(), &mut a, &mut b, &mut k, &mut u) != 0 {
            return Some(win::dur(k) + win::dur(u));
        }
    }
    None
}

/// The process's working set, bytes.
pub fn working_set() -> Option<u64> {
    #[cfg(windows)]
    unsafe {
        let mut c: win::PROCESS_MEMORY_COUNTERS = std::mem::zeroed();
        c.cb = std::mem::size_of::<win::PROCESS_MEMORY_COUNTERS>() as u32;
        if win::GetProcessMemoryInfo(win::GetCurrentProcess(), &mut c, c.cb) != 0 {
            return Some(c.WorkingSetSize as u64);
        }
    }
    None
}

/// This process's threads and the priority of each (-15 to 15, as GetThreadPriority gives it;
/// i32::MIN where it couldn't be read). Takes a snapshot of the system's threads: not every frame.
pub fn threads() -> Vec<(u32, i32)> {
    #[allow(unused_mut)]
    let mut out = Vec::new();
    #[cfg(windows)]
    unsafe {
        let snap = win::CreateToolhelp32Snapshot(win::TH32CS_SNAPTHREAD, 0);
        if snap == win::INVALID_HANDLE_VALUE {
            return out;
        }
        let pid = win::GetCurrentProcessId();
        let mut e: win::THREADENTRY32 = std::mem::zeroed();
        e.dwSize = std::mem::size_of::<win::THREADENTRY32>() as u32;
        let mut ok = win::Thread32First(snap, &mut e) != 0;
        while ok {
            if e.th32OwnerProcessID == pid {
                let h = win::OpenThread(win::THREAD_QUERY_LIMITED_INFORMATION, 0, e.th32ThreadID);
                let p = if h.is_null() { i32::MIN } else { win::GetThreadPriority(h) };
                if !h.is_null() {
                    win::CloseHandle(h);
                }
                out.push((e.th32ThreadID, p));
            }
            ok = win::Thread32Next(snap, &mut e) != 0;
        }
        win::CloseHandle(snap);
    }
    out
}

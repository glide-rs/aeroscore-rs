//! Measures the calculation times and the memory for all recorded flights.
//!
//! The README contains these values. The output has the median, the 99th
//! percentile, and the slowest calculation. Each recorded flight gives one
//! complete calculation, and each of its fixes gives one calculation of each
//! other type. The benchmark needs approximately 5 minutes.
//!
//! The first argument is the directory with the flights, because the repository
//! is not available on a phone. Without it, the benchmark reads `tests/flights/`:
//!
//! ```text
//! cargo bench --bench flight_statistics
//!
//! cargo ndk -t arm64-v8a build --release --bench flight_statistics
//! adb push <executable> /data/local/tmp/flight_statistics
//! adb push tests/flights /data/local/tmp/flights
//! adb shell /data/local/tmp/flight_statistics /data/local/tmp/flights
//! ```

use aeroscore::{ContestOptimizer, FinalGlide, Fix};
use std::alloc::{GlobalAlloc, Layout, System};
use std::fs;
use std::hint::black_box;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::time::{Duration, Instant};

#[path = "../tests/common/mod.rs"]
mod common;

/// The number of runs for each calculation.
///
/// The median of the runs counts, because the operating system can interrupt
/// any of them.
const RUNS: usize = 5;

/// The names of the calculations after each new fix.
const IN_FLIGHT: [&str; 3] = ["New fix", "Way home", "Way back to the start"];

/// The system allocator, with a count of the allocated bytes.
struct CountingAllocator;

static ALLOCATED: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);

// SAFETY: All calls go to the system allocator without a change.
unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let allocated = ALLOCATED.fetch_add(layout.size(), Relaxed) + layout.size();
        PEAK.fetch_max(allocated, Relaxed);
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        ALLOCATED.fetch_sub(layout.size(), Relaxed);
        unsafe { System.dealloc(pointer, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Returns the result of a function and the largest number of bytes that it
/// allocated at the same time.
fn with_peak_memory<T>(function: impl FnOnce() -> T) -> (T, usize) {
    let before = ALLOCATED.load(Relaxed);
    PEAK.store(before, Relaxed);
    let result = function();
    (result, PEAK.load(Relaxed) - before)
}

fn timed<T>(function: impl FnOnce() -> T) -> Duration {
    let start = Instant::now();
    black_box(function());
    start.elapsed()
}

/// Returns the value that a share of the sorted times does not exceed.
fn percentile(sorted: &[Duration], share: f64) -> Duration {
    let rank = (share * sorted.len() as f64).ceil() as usize;
    sorted[rank.max(1) - 1]
}

/// Returns the median time of the runs for each calculation.
fn medians(runs: &[Vec<Duration>]) -> Vec<Duration> {
    (0..runs[0].len())
        .map(|calculation| {
            let mut times: Vec<_> = runs.iter().map(|run| run[calculation]).collect();
            times.sort();
            percentile(&times, 0.5)
        })
        .collect()
}

fn complete_flight(fixes: &[Fix]) -> Duration {
    timed(|| {
        let mut optimizer = ContestOptimizer::all();
        for &fix in fixes {
            optimizer.push(fix).unwrap();
        }
        optimizer.solve()
    })
}

/// Does all calculations after each fix, with the first position of the flight
/// as the home and a glide ratio of 40.
fn in_flight(fixes: &[Fix], times: &mut [Vec<Duration>; 3]) {
    let home = fixes[0];
    let (latitude, longitude) = (home.latitude(), home.longitude());
    let glide = FinalGlide::new(latitude, longitude, home.altitude(), 40.).unwrap();
    let [new_fix, way_home, way_back_to_start] = times;
    let mut optimizer = ContestOptimizer::all();
    for &fix in fixes {
        new_fix.push(timed(|| {
            optimizer.push(fix).unwrap();
            optimizer.solve()
        }));
        way_home.push(timed(|| optimizer.project(glide)));
        way_back_to_start.push(timed(|| optimizer.project_closing()));
    }
}

fn print_times(name: &str, mut times: Vec<Duration>) {
    times.sort();
    let [median, p99, slowest] = [0.5, 0.99, 1.].map(|share| percentile(&times, share));
    let count = times.len();
    println!("| {name} | {median:.2?} | {p99:.2?} | {slowest:.2?} | {count} |");
}

fn main() {
    // Cargo adds the argument `--bench`.
    let directory = std::env::args().skip(1).find(|arg| !arg.starts_with("--"));
    let directory = directory.map_or_else(
        || Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/flights"),
        PathBuf::from,
    );
    let mut paths: Vec<_> = fs::read_dir(directory)
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().is_some_and(|extension| extension == "gz"))
        .collect();
    paths.sort();

    let mut complete = Vec::new();
    let mut after_fixes = [const { Vec::new() }; IN_FLIGHT.len()];
    let mut memory = Vec::new();
    for path in &paths {
        let fixes = common::fixes(path);
        let runs: Vec<_> = (0..RUNS).map(|_| vec![complete_flight(&fixes)]).collect();
        let time = medians(&runs)[0];
        complete.push(time);

        let mut runs = [const { Vec::new() }; IN_FLIGHT.len()];
        let mut peak = 0;
        for _ in 0..RUNS {
            let mut times = [(); IN_FLIGHT.len()].map(|()| Vec::with_capacity(fixes.len()));
            ((), peak) = with_peak_memory(|| in_flight(&fixes, &mut times));
            for (runs, times) in runs.iter_mut().zip(times) {
                runs.push(times);
            }
        }
        for (times, runs) in after_fixes.iter_mut().zip(&runs) {
            times.extend(medians(runs));
        }
        memory.push(peak);

        let name = path.file_name().unwrap().display();
        let count = fixes.len();
        let megabytes = peak as f64 / 1e6;
        eprintln!("{name}: {count} fixes, {time:.2?}, {megabytes:.1} MB");
    }

    println!("| | Median | p99 | Slowest | Calculations |");
    println!("| --- | --: | --: | --: | --: |");
    print_times("Complete flight", complete);
    for (name, times) in IN_FLIGHT.into_iter().zip(after_fixes) {
        print_times(name, times);
    }

    memory.sort_unstable();
    let median = memory[memory.len() / 2] as f64 / 1e6;
    let largest = memory[memory.len() - 1] as f64 / 1e6;
    println!();
    println!("Memory for one flight: median {median:.1} MB, largest {largest:.1} MB");
}

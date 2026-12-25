//! Command-line front end: run the simulation headless and report errors.

use lostbot::sim::{Sim, SimConfig, FRAMES_PER_UPDATE, FRAME_RATE};
use lostbot::view::text_map;
use std::io::{self, BufWriter, ErrorKind, Write};
use std::process::ExitCode;
use std::str::FromStr;

const HELP: &str = "\
lostbot: Monte Carlo localization in a simulated floor plan

USAGE:
    lostbot [OPTIONS]

OPTIONS:
    --seed N          Random seed [default: 1]
    --particles N     Number of particles, 1 to 1000000 [default: 5000]
    --steps N         Filter updates to run, 6 per simulated second [default: 120]
    --beams N         Range beams per scan, 1 to 720 [default: 24]
    --scan-noise M    Range noise, standard deviation in metres [default: 0.05]
    --odom-noise X    Odometry noise multiplier [default: 1]
    --kidnap-at STEP  Teleport the robot after this step
    --every N         Print a table row every N steps [default: 10]
    --map             Also draw the map at every table row
    --trials N        Instead, run N seeds starting at --seed, kidnap each robot
                      halfway (or at --kidnap-at) and print success rates
    -h, --help        Show this help
    -V, --version     Show the version

A robot counts as located while the filter reports convergence and its estimate
is within 0.3 m and 20 degrees of the truth.
";

struct Args {
    sim: SimConfig,
    steps: u32,
    kidnap_at: Option<u32>,
    every: u32,
    map: bool,
    trials: Option<u32>,
}

enum Command {
    Run(Args),
    Print(String),
}

fn main() -> ExitCode {
    let command = match parse(std::env::args_os().skip(1)) {
        Ok(command) => command,
        Err(message) => {
            // Nothing useful can be done if stderr is closed too.
            let _ = writeln!(io::stderr(), "error: {message}\nTry 'lostbot --help'.");
            return ExitCode::from(2);
        }
    };
    let mut out = BufWriter::new(io::stdout().lock());
    let result = match command {
        Command::Print(text) => out.write_all(text.as_bytes()),
        Command::Run(args) => match args.trials {
            Some(trials) => run_trials(&args, trials, &mut out),
            None => run_once(&args, &mut out),
        },
    };
    match result.and_then(|()| out.flush()) {
        Ok(()) => ExitCode::SUCCESS,
        // The reader went away, as in `lostbot | head`.
        Err(e) if e.kind() == ErrorKind::BrokenPipe => ExitCode::SUCCESS,
        Err(e) => {
            let _ = writeln!(io::stderr(), "error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn parse(args: impl Iterator<Item = std::ffi::OsString>) -> Result<Command, String> {
    let mut parsed = Args {
        sim: SimConfig::default(),
        steps: 120,
        kidnap_at: None,
        every: 10,
        map: false,
        trials: None,
    };
    let mut args = args.map(|a| a.to_string_lossy().into_owned());
    while let Some(arg) = args.next() {
        let (flag, inline) = match arg.split_once('=') {
            Some((flag, value)) => (flag.to_owned(), Some(value.to_owned())),
            None => (arg, None),
        };
        match flag.as_str() {
            "-h" | "--help" => return Ok(Command::Print(HELP.into())),
            "-V" | "--version" => {
                let version = env!("CARGO_PKG_VERSION");
                return Ok(Command::Print(format!("lostbot {version}\n")));
            }
            "--map" if inline.is_none() => {
                parsed.map = true;
                continue;
            }
            "--map" => return Err("--map does not take a value".into()),
            "--seed" | "--particles" | "--steps" | "--beams" | "--scan-noise" | "--odom-noise"
            | "--kidnap-at" | "--every" | "--trials" => {}
            _ => return Err(format!("unknown argument '{flag}'")),
        }
        let value = inline
            .or_else(|| args.next())
            .ok_or_else(|| format!("{flag} needs a value"))?;
        let v = value.as_str();
        match flag.as_str() {
            "--seed" => parsed.sim.seed = number(&flag, v, 0, u64::MAX)?,
            "--particles" => parsed.sim.filter.particles = number(&flag, v, 1, 1_000_000)?,
            "--steps" => parsed.steps = number(&flag, v, 1, 10_000_000)?,
            "--beams" => parsed.sim.beams = number(&flag, v, 1, 720)?,
            "--scan-noise" => parsed.sim.scan_sigma = number(&flag, v, 0.0, 5.0)?,
            "--odom-noise" => parsed.sim.odometry_noise = number(&flag, v, 0.0, 100.0)?,
            "--kidnap-at" => parsed.kidnap_at = Some(number(&flag, v, 1, u32::MAX)?),
            "--every" => parsed.every = number(&flag, v, 1, u32::MAX)?,
            _ => parsed.trials = Some(number(&flag, v, 1, 1_000_000)?),
        }
    }
    if let Some(k) = parsed.kidnap_at {
        if k >= parsed.steps {
            let steps = parsed.steps;
            return Err(format!(
                "--kidnap-at {k} must be less than --steps ({steps})"
            ));
        }
    }
    if parsed.trials.is_some() && parsed.steps < 2 {
        return Err("--trials needs --steps of at least 2".into());
    }
    Ok(Command::Run(parsed))
}

/// Parse a number and check its range. The comparison also rejects NaN.
fn number<T>(flag: &str, text: &str, min: T, max: T) -> Result<T, String>
where
    T: FromStr + PartialOrd + std::fmt::Display,
{
    match text.parse::<T>() {
        Ok(v) if v >= min && v <= max => Ok(v),
        Ok(_) => Err(format!(
            "{flag} must be between {min} and {max}, got '{text}'"
        )),
        Err(_) => Err(format!("{flag} expects a number, got '{text}'")),
    }
}

fn located(sim: &Sim) -> bool {
    sim.filter().estimate().converged()
        && sim.position_error() < 0.3
        && sim.heading_error() < 20f32.to_radians()
}

fn seconds(steps: u32) -> f32 {
    (steps * FRAMES_PER_UPDATE) as f32 / FRAME_RATE as f32
}

fn run_once(args: &Args, out: &mut impl Write) -> io::Result<()> {
    let mut sim = Sim::new(args.sim.clone());
    writeln!(
        out,
        "seed {}, {} particles, {} beams\n",
        args.sim.seed, args.sim.filter.particles, args.sim.beams
    )?;
    writeln!(
        out,
        "{:>5} {:>7} {:>8} {:>9} {:>8}  state",
        "step", "time", "error", "heading", "spread"
    )?;
    let mut was_converged = false;
    row(&sim, 0, args.map, out)?;
    for step in 1..=args.steps {
        sim.step();
        let converged = sim.filter().estimate().converged();
        if converged != was_converged {
            let error = sim.position_error();
            if converged {
                writeln!(
                    out,
                    "      converged at step {step}, {error:.2} m from the truth"
                )?;
            } else {
                writeln!(out, "      lost confidence at step {step}")?;
            }
            was_converged = converged;
        }
        if step % args.every == 0 || step == args.steps {
            row(&sim, step, args.map, out)?;
        }
        if args.kidnap_at == Some(step) {
            let from = sim.robot();
            sim.kidnap();
            let moved = from.distance(sim.robot());
            writeln!(out, "      kidnapped after step {step}, moved {moved:.1} m")?;
        }
    }
    Ok(())
}

fn row(sim: &Sim, step: u32, map: bool, out: &mut impl Write) -> io::Result<()> {
    let estimate = sim.filter().estimate();
    writeln!(
        out,
        "{:>5} {:>6.1}s {:>7.2}m {:>5.1} deg {:>7.2}m  {}",
        step,
        seconds(step),
        sim.position_error(),
        sim.heading_error().to_degrees(),
        estimate.spread,
        if estimate.converged() {
            "converged"
        } else {
            "searching"
        }
    )?;
    if map {
        writeln!(out, "\n{}", text_map(sim))?;
    }
    Ok(())
}

/// Outcome of one phase (before or after the kidnapping) over many seeds.
#[derive(Default)]
struct Tally {
    /// Step at which the robot was located for good, for successful runs.
    locks: Vec<u32>,
    errors: Vec<f32>,
}

impl Tally {
    /// Run one phase and record it if the robot is located when it ends.
    fn run(&mut self, sim: &mut Sim, steps: u32) {
        let mut since = None;
        for step in 1..=steps {
            sim.step();
            if !located(sim) {
                since = None;
            } else if since.is_none() {
                since = Some(step);
            }
        }
        if let Some(step) = since {
            self.locks.push(step);
            self.errors.push(sim.position_error());
        }
    }

    fn report(&mut self, name: &str, trials: u32, out: &mut impl Write) -> io::Result<()> {
        let hits = self.locks.len();
        write!(
            out,
            "{name:<20} {hits}/{trials} ({:.1}%)",
            100.0 * hits as f32 / trials as f32
        )?;
        if hits > 0 {
            self.locks.sort_unstable();
            self.errors.sort_unstable_by(f32::total_cmp);
            write!(
                out,
                ", median {:.1} s, 90% within {:.1} s, median final error {:.3} m",
                seconds(self.locks[hits / 2]),
                seconds(self.locks[(hits * 9 / 10).min(hits - 1)]),
                self.errors[hits / 2]
            )?;
        }
        writeln!(out)
    }
}

fn run_trials(args: &Args, trials: u32, out: &mut impl Write) -> io::Result<()> {
    let kidnap_at = args.kidnap_at.unwrap_or(args.steps / 2);
    let after = args.steps - kidnap_at;
    let (mut first, mut second) = (Tally::default(), Tally::default());
    for i in 0..trials {
        let mut config = args.sim.clone();
        config.seed = config.seed.wrapping_add(u64::from(i));
        let mut sim = Sim::new(config);
        first.run(&mut sim, kidnap_at);
        sim.kidnap();
        second.run(&mut sim, after);
    }
    writeln!(
        out,
        "{trials} seeds from {}, {} particles; {:.1} s lost, then {:.1} s after kidnapping",
        args.sim.seed,
        args.sim.filter.particles,
        seconds(kidnap_at),
        seconds(after)
    )?;
    first.report("global localization", trials, out)?;
    second.report("kidnap recovery", trials, out)
}

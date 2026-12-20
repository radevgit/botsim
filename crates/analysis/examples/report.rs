//! Print the reports of a recording as CSV. Copy this file to make your own set of
//! reports:
//!
//! `cargo run --release -p botsim-analysis --example report -- run.botrec`

use std::error::Error;
use std::fs::File;
use std::io::{BufReader, Write};

use botsim_analysis::{JobsDone, StatusTime, WaitPlaces, run};

fn main() {
    if let Err(e) = report() {
        eprintln!("{e}");
        std::process::exit(1);
    }
}

fn report() -> Result<(), Box<dyn Error>> {
    let path = std::env::args_os()
        .nth(1)
        .ok_or("give the recording: report <file.botrec>")?;
    let file =
        File::open(&path).map_err(|e| format!("cannot open {}: {e}", path.to_string_lossy()))?;
    let file = BufReader::new(file);
    let analysis = run(
        file,
        &mut [
            &mut StatusTime::default(),
            &mut WaitPlaces::default(),
            &mut JobsDone::default(),
        ],
    )?;

    let mut out = std::io::stdout().lock();
    writeln!(out, "# a snapshot every {:.2} s", analysis.interval)?;
    if analysis.cut {
        writeln!(
            out,
            "# the recording is cut off: the reports cover what is before"
        )?;
    }
    for table in analysis.tables {
        writeln!(out, "\n# {}", table.title)?;
        write!(out, "{table}")?;
    }
    Ok(())
}

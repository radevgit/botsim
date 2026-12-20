//! The movie file beside a recording: its name, its keys and its errors.

use std::fs;
use std::path::{Path, PathBuf};

use botsim_export::movie_file::{self, MovieSettings};

fn tmp(name: &str) -> PathBuf {
    Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("movie_file")
        .join(name)
}

#[test]
fn the_digital_clock_key_is_read_and_off_by_default() {
    let parse = movie_file::parse;
    assert_eq!(
        parse("digital_clock = true\n"),
        Ok(MovieSettings {
            digital_clock: true,
            ..Default::default()
        })
    );
    assert_eq!(
        parse("digital_clock = false\n"),
        Ok(MovieSettings {
            digital_clock: false,
            ..Default::default()
        })
    );
    assert!(!MovieSettings::default().digital_clock);
    // the unknown-key message names all four keys
    let error = parse("clock = true\n").unwrap_err();
    assert!(
        error.contains("held_road, digital_clock, wait_arrows, zones, depth, name and roads"),
        "{error}"
    );
}

#[test]
fn the_wait_arrows_key_is_read_and_on_by_default() {
    let parse = movie_file::parse;
    assert_eq!(
        parse("wait_arrows = false\n"),
        Ok(MovieSettings {
            wait_arrows: false,
            ..Default::default()
        })
    );
    assert_eq!(
        parse("wait_arrows = true\n"),
        Ok(MovieSettings {
            wait_arrows: true,
            ..Default::default()
        })
    );
    // no key: the arrows are drawn, as before the key existed
    assert!(MovieSettings::default().wait_arrows);
    assert_eq!(parse(""), Ok(MovieSettings::default()));
    assert_eq!(
        parse("wait_arrows = 0\n"),
        Err("wait_arrows must be true or false, not an integer".to_string())
    );
}

#[test]
fn the_file_is_the_recording_name_with_movie_toml() {
    let movie = |p: &str| movie_file::movie_file_of(Path::new(p));
    assert_eq!(
        movie("data/run.botrec"),
        PathBuf::from("data/run.movie.toml")
    );
    assert_eq!(movie("a.b.botrec"), PathBuf::from("a.b.movie.toml"));
    // a name without .botrec gets the ending added
    assert_eq!(movie("run"), PathBuf::from("run.movie.toml"));
}

#[test]
fn the_keys_are_read() {
    let parse = movie_file::parse;
    assert_eq!(
        parse("held_road = true\n"),
        Ok(MovieSettings {
            held_road: true,
            ..Default::default()
        })
    );
    assert_eq!(
        parse("held_road = false\n"),
        Ok(MovieSettings {
            held_road: false,
            ..Default::default()
        })
    );
    // no key, and nothing at all: the defaults (off)
    assert_eq!(parse(""), Ok(MovieSettings::default()));
    assert_eq!(parse("# a comment only\n"), Ok(MovieSettings::default()));
    assert!(!MovieSettings::default().held_road);
}

#[test]
fn bad_text_is_an_error_that_says_what_is_wrong() {
    let cases = [
        (
            "held_road = 1",
            "held_road must be true or false, not an integer",
        ),
        (
            "held_road = \"yes\"",
            "held_road must be true or false, not a string",
        ),
        (
            "held_road = [true]",
            "held_road must be true or false, not an array",
        ),
        (
            "[held_road]\nx = 1",
            "held_road must be true or false, not a table",
        ),
        (
            "digital_clock = 1",
            "digital_clock must be true or false, not an integer",
        ),
        (
            "digital_clock = \"yes\"",
            "digital_clock must be true or false, not a string",
        ),
        ("held_road = true\nwaits = true", "unknown key 'waits'"),
        ("held_road = ", "not a valid TOML file"),
    ];
    for (text, what) in cases {
        let error = movie_file::parse(text).unwrap_err();
        assert!(error.contains(what), "{text:?}: {error}");
    }
}

#[test]
fn a_missing_file_is_off_and_an_unreadable_one_is_an_error() {
    let dir = tmp("read");
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();

    // no file beside the recording: the defaults
    let recording = dir.join("none.botrec");
    assert_eq!(movie_file::read(&recording), Ok(MovieSettings::default()));

    // a file that exists and can be read
    fs::write(dir.join("on.movie.toml"), "held_road = true\n").unwrap();
    let recording = dir.join("on.botrec");
    assert_eq!(
        movie_file::read(&recording),
        Ok(MovieSettings {
            held_road: true,
            ..Default::default()
        })
    );

    // a movie file that is a folder cannot be read: an error, not the defaults
    fs::create_dir_all(dir.join("folder.movie.toml")).unwrap();
    let error = movie_file::read(&dir.join("folder.botrec")).unwrap_err();
    assert!(error.starts_with("cannot read "), "{error}");

    // a file with a bad key names the file
    fs::write(dir.join("bad.movie.toml"), "held_road = 3\n").unwrap();
    let error = movie_file::read(&dir.join("bad.botrec")).unwrap_err();
    assert!(error.contains("bad.movie.toml"), "{error}");
    assert!(error.contains("held_road must be true or false"), "{error}");
}

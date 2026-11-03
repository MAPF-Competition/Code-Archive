//! Readers for the 2026 LoRR fixture formats.
//!
//! Per `Input_Output_Format.md` §"Map File Format" + §"Input
//! Problem File", `src/Grid.cpp` (`type octile / height / width /
//! map`), and `inc/common.h` lines 65–147 (the `read_int_vec`
//! agent + task readers, `#`-prefixed lines are comments).
//!
//! Per `CLAUDE.md` §4 #6 (no silent endianness/ordering): all parsers are
//! line-oriented ASCII; we document the format inline.
//!
//! Per `CLAUDE.md` §4 #3 (no per-domain code in kernel): parsers live in the
//! adapter only. We avoid a `serde_json` dependency for now and implement a
//! tiny JSON shape extractor for `parse_problem_json` because the fields
//! required by Phase 4 are flat (mapFile, agentFile, taskFile, teamSize,
//! agentSize, agentCounter, numTasksReveal). Robust JSON parsing is a
//! follow-up under audit A2.3 (the SharedEnvironment JSON crossing the FFI
//! is richer).

use super::types::{CellKind, Grid};

/// Errors surfaced by the fixture parsers. Kept structural (no IO/format
/// strings) so callers can branch on the variant.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParseError {
    /// File header / shape did not match the documented format.
    BadHeader(&'static str),
    /// A row/col value did not parse as an integer.
    BadInteger,
    /// The map's row count and the actual number of body rows disagree.
    MapShapeMismatch { expected_rows: u32, found_rows: u32 },
    /// A row's character length disagrees with `width`.
    MapRowWidthMismatch {
        row: u32,
        expected_cols: u32,
        found_cols: u32,
    },
    /// Unknown map cell symbol.
    UnknownCellSymbol { row: u32, col: u32, c: char },
    /// `.agents` or `.tasks` declared more entries than the body provided.
    MissingEntries { expected: usize, found: usize },
    /// Required JSON field absent.
    JsonMissingField(&'static str),
    /// JSON could not be tokenised.
    JsonMalformed,
}

/// Parse a `.map` file per `src/Grid.cpp` lines 1–71 +
/// `Input_Output_Format.md` §"Map File Format".
///
/// Header (4 lines):
/// ```text
/// type octile
/// height <rows>
/// width <cols>
/// map
/// ```
/// Then `<rows>` lines, each exactly `<cols>` characters from
/// `{ '.', '@', 'T', 'E', 'S' }` (case-sensitive per the spec).
///
/// Lines starting with `#` are NOT supported in `.map` (the C++ does not
/// strip comments here — we mirror that).
pub fn parse_map(input: &str) -> Result<Grid, ParseError> {
    let mut lines = input.lines();
    // Header: type octile
    let l0 = lines
        .next()
        .ok_or(ParseError::BadHeader("missing 'type' line"))?;
    if !l0.trim_start().starts_with("type") {
        return Err(ParseError::BadHeader("expected 'type octile'"));
    }
    // height <rows>
    let l1 = lines
        .next()
        .ok_or(ParseError::BadHeader("missing 'height' line"))?;
    let rows = parse_keyed_int(l1, "height")?;
    // width <cols>
    let l2 = lines
        .next()
        .ok_or(ParseError::BadHeader("missing 'width' line"))?;
    let cols = parse_keyed_int(l2, "width")?;
    // map
    let l3 = lines
        .next()
        .ok_or(ParseError::BadHeader("missing 'map' line"))?;
    if l3.trim() != "map" {
        return Err(ParseError::BadHeader("expected 'map'"));
    }

    let rows_u = u32::try_from(rows).map_err(|_| ParseError::BadInteger)?;
    let cols_u = u32::try_from(cols).map_err(|_| ParseError::BadInteger)?;

    let mut cells: Vec<CellKind> = Vec::with_capacity((rows_u as usize) * (cols_u as usize));
    let mut found_rows: u32 = 0;
    for line in lines {
        // Skip trailing blank lines past the body.
        if found_rows >= rows_u {
            if !line.trim().is_empty() {
                // Allow & ignore extra non-empty content past the declared
                // map; the C++ stops reading after `rows` rows too.
            }
            continue;
        }
        let chars: Vec<char> = line.chars().collect();
        // Tolerate trailing CR/whitespace beyond `cols` chars; the C++ only
        // looks at indices `[0, cols)`. Use the first `cols_u` characters.
        let found_cols = chars.len() as u32;
        if found_cols < cols_u {
            return Err(ParseError::MapRowWidthMismatch {
                row: found_rows,
                expected_cols: cols_u,
                found_cols,
            });
        }
        for (j, &c) in chars.iter().take(cols_u as usize).enumerate() {
            let kind = match c {
                '.' => CellKind::Empty,
                '@' | 'T' => CellKind::Obstacle,
                'E' => CellKind::Emitter,
                'S' => CellKind::ServicePoint,
                other => {
                    return Err(ParseError::UnknownCellSymbol {
                        row: found_rows,
                        col: j as u32,
                        c: other,
                    })
                }
            };
            cells.push(kind);
        }
        found_rows += 1;
    }

    if found_rows != rows_u {
        return Err(ParseError::MapShapeMismatch {
            expected_rows: rows_u,
            found_rows,
        });
    }

    Ok(Grid {
        rows: rows_u,
        cols: cols_u,
        cells,
    })
}

fn parse_keyed_int(line: &str, key: &'static str) -> Result<i32, ParseError> {
    let mut it = line.split_whitespace();
    let k = it.next().ok_or(ParseError::BadHeader(key))?;
    if k != key {
        return Err(ParseError::BadHeader(key));
    }
    let v = it.next().ok_or(ParseError::BadHeader(key))?;
    v.parse::<i32>().map_err(|_| ParseError::BadInteger)
}

/// Parse an `.agents` file per `inc/common.h` lines 65–104.
///
/// Format (comma-separated):
/// ```text
/// <num_agents>
/// <start_loc_0>
/// <start_loc_1>
/// ...
/// ```
/// `#`-prefixed lines are skipped per the C++ tokeniser. Each location is
/// the row-major flat index `row*cols + col`.
pub fn parse_agents(input: &str) -> Result<Vec<i32>, ParseError> {
    let mut iter = non_comment_lines(input);
    let header = iter
        .next()
        .ok_or(ParseError::BadHeader("agents: missing header"))?;
    let n = first_csv_int(header)?;
    let n = usize::try_from(n).map_err(|_| ParseError::BadInteger)?;

    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        let line = iter.next().ok_or(ParseError::MissingEntries {
            expected: n,
            found: out.len(),
        })?;
        out.push(first_csv_int(line)?);
    }
    Ok(out)
}

/// Parse a `.tasks` file per `inc/common.h` lines 108–147.
///
/// Format:
/// ```text
/// <num_tasks>
/// <loc_0_0>,<loc_0_1>,...
/// <loc_1_0>,<loc_1_1>,...
/// ```
/// Each subsequent line is the comma-separated errand sequence for that
/// task (in order). `#`-prefixed lines are skipped.
pub fn parse_tasks(input: &str) -> Result<Vec<Vec<i32>>, ParseError> {
    let mut iter = non_comment_lines(input);
    let header = iter
        .next()
        .ok_or(ParseError::BadHeader("tasks: missing header"))?;
    let n = first_csv_int(header)?;
    let n = usize::try_from(n).map_err(|_| ParseError::BadInteger)?;

    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        let line = iter.next().ok_or(ParseError::MissingEntries {
            expected: n,
            found: out.len(),
        })?;
        let mut locs = Vec::new();
        for token in line.split(',') {
            let s = token.trim();
            if s.is_empty() {
                continue;
            }
            let v = s.parse::<i32>().map_err(|_| ParseError::BadInteger)?;
            locs.push(v);
        }
        out.push(locs);
    }
    Ok(out)
}

fn non_comment_lines(input: &str) -> impl Iterator<Item = &str> {
    input
        .lines()
        .filter(|l| !l.trim_start().starts_with('#') && !l.trim().is_empty())
}

fn first_csv_int(line: &str) -> Result<i32, ParseError> {
    let token = line.split(',').next().ok_or(ParseError::BadInteger)?;
    token
        .trim()
        .parse::<i32>()
        .map_err(|_| ParseError::BadInteger)
}

/// Subset of the problem-instance JSON consumed by Phase 4. The wider JSON
/// (delayConfig, planning windows, etc.) parses into a richer struct under
/// audit A2.3 — keep this minimal and well-typed for now.
///
/// per `Input_Output_Format.md` §"Input Problem File" lines 32–41.
#[derive(Debug, Clone, PartialEq)]
pub struct ProblemInstance {
    pub map_file: String,
    pub agent_file: String,
    pub task_file: String,
    pub team_size: u32,
    pub num_tasks_reveal: f64,
    pub agent_size: f32,
    pub agent_counter: u32,
}

/// Tiny field-extractor for the problem JSON. NOT a general JSON parser —
/// it scans for `"key" : <literal>` pairs at any depth and returns the
/// raw value. Strings must be double-quoted. Keys must appear at the top
/// level (or anywhere — we don't track scope; sufficient for the seven
/// fields we need today).
///
/// Bigger / scoped JSON parsing is a follow-up under A2.3.
pub fn parse_problem_json(input: &str) -> Result<ProblemInstance, ParseError> {
    let map_file = json_string_field(input, "mapFile")?;
    let agent_file = json_string_field(input, "agentFile")?;
    let task_file = json_string_field(input, "taskFile")?;
    let team_size = json_number_field(input, "teamSize")? as u32;
    let num_tasks_reveal = json_number_field(input, "numTasksReveal").unwrap_or(1.0);
    let agent_size = json_number_field(input, "agentSize").unwrap_or(1.0) as f32;
    let agent_counter = json_number_field(input, "agentCounter").unwrap_or(10.0) as u32;
    Ok(ProblemInstance {
        map_file,
        agent_file,
        task_file,
        team_size,
        num_tasks_reveal,
        agent_size,
        agent_counter,
    })
}

fn json_string_field(input: &str, key: &'static str) -> Result<String, ParseError> {
    let needle = format!("\"{}\"", key);
    let idx = input
        .find(&needle)
        .ok_or(ParseError::JsonMissingField(key))?;
    let after = &input[idx + needle.len()..];
    // Find ':' separator.
    let colon = after.find(':').ok_or(ParseError::JsonMalformed)?;
    let mut rest = after[colon + 1..].trim_start();
    // Expect opening quote.
    if !rest.starts_with('"') {
        return Err(ParseError::JsonMalformed);
    }
    rest = &rest[1..];
    // Find unescaped closing quote.
    let end = rest.find('"').ok_or(ParseError::JsonMalformed)?;
    Ok(rest[..end].to_string())
}

fn json_number_field(input: &str, key: &'static str) -> Result<f64, ParseError> {
    let needle = format!("\"{}\"", key);
    let idx = input
        .find(&needle)
        .ok_or(ParseError::JsonMissingField(key))?;
    let after = &input[idx + needle.len()..];
    let colon = after.find(':').ok_or(ParseError::JsonMalformed)?;
    let rest = after[colon + 1..].trim_start();
    let end = rest.find([',', '}', ']', '\n', '\r']).unwrap_or(rest.len());
    rest[..end]
        .trim()
        .parse::<f64>()
        .map_err(|_| ParseError::JsonMalformed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn map_4x4_minimal() {
        let m = "type octile\nheight 4\nwidth 4\nmap\n....\n.@..\n....\nE..S\n";
        let g = parse_map(m).unwrap();
        assert_eq!(g.rows, 4);
        assert_eq!(g.cols, 4);
        assert_eq!(g.cells.len(), 16);
        // (0,0) is empty
        assert_eq!(g.cell_at(0), Some(CellKind::Empty));
        // (1,1) is obstacle
        assert_eq!(g.cell_at(5), Some(CellKind::Obstacle));
        // (3,0) emitter, (3,3) service point
        assert_eq!(g.cell_at(12), Some(CellKind::Emitter));
        assert_eq!(g.cell_at(15), Some(CellKind::ServicePoint));
    }

    #[test]
    fn agents_csv_with_comments() {
        let s = "# comment\n3\n0\n5\n10\n";
        let v = parse_agents(s).unwrap();
        assert_eq!(v, vec![0, 5, 10]);
    }

    #[test]
    fn tasks_multi_waypoint() {
        let s = "2\n3,7\n11,15,2\n";
        let v = parse_tasks(s).unwrap();
        assert_eq!(v, vec![vec![3, 7], vec![11, 15, 2]]);
    }

    #[test]
    fn problem_json_minimal() {
        let s = r#"{
            "mapFile": "m.map",
            "agentFile": "a.agents",
            "taskFile": "t.tasks",
            "teamSize": 4,
            "agentSize": 1.0,
            "agentCounter": 10
        }"#;
        let p = parse_problem_json(s).unwrap();
        assert_eq!(p.map_file, "m.map");
        assert_eq!(p.agent_file, "a.agents");
        assert_eq!(p.task_file, "t.tasks");
        assert_eq!(p.team_size, 4);
        assert_eq!(p.agent_counter, 10);
        assert!((p.agent_size - 1.0).abs() < 1e-6);
    }
}

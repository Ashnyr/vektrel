// ! Do yourself a favor, don't read this shit.

use std::{
    fs::File,
    io::{BufRead, BufReader},
};

use anyhow::{Result, anyhow};
use clap::Parser;
use emblize::types::Vec2;
use vektrel_motion::{
    config::MotionConfig, executor::MotionExecutor, geometry::Boundary, planner::MotionPlanner,
};

#[derive(Parser, Debug)]
#[command(version, about, long_about = None)]
struct Args {
    #[arg(long = "gcode")]
    gcode_filepath: String,

    #[arg(long)]
    width: f32,

    #[arg(long)]
    height: f32,

    #[arg(long)]
    base_feedrate: f32,

    #[arg(long)]
    ignore_unknown_gcode: bool,
}

fn main() -> Result<()> {
    let args = Args::parse();

    let file = File::open(args.gcode_filepath)?;
    let reader = BufReader::new(file);

    let mut line_count = 0;
    let mut total_seconds: f64 = 0.0;
    let mut min_x: f32 = f32::MAX;
    let mut min_y: f32 = f32::MAX;
    let mut max_x: f32 = f32::MIN;
    let mut max_y: f32 = f32::MIN;

    let config = MotionConfig {
        steps_per_mm: 80.0,
        acceleration: 450.0,
        boundary: Boundary::new(210.0, 320.0, 0.0, 0.0),
        backlash: None,
    };
    let mut planner = MotionPlanner::<33>::new(config);
    let mut executor = MotionExecutor::new(config);

    let mut programming = ProgrammingMode::Absolute;
    let mut feedrate: f32 = args.base_feedrate;

    for line in reader.lines() {
        let line = line?;
        let tokens = tokenize_line(&line)?;

        for instruction in lowering_pass(tokens, args.ignore_unknown_gcode)? {
            match instruction {
                Instruction::AbsoluteProgramming => {
                    programming = ProgrammingMode::Absolute;
                }
                Instruction::IncrementalProgramming => {
                    programming = ProgrammingMode::Incremental;
                }
                Instruction::Segment(x, y) => {
                    let current = planner.position;
                    let target: Vec2<f32> = match programming {
                        ProgrammingMode::Absolute => Vec2 {
                            x: x.unwrap_or(current.x),
                            y: y.unwrap_or(current.y),
                        },
                        ProgrammingMode::Incremental => Vec2 {
                            x: current.x + x.unwrap_or(0.0),
                            y: current.y + y.unwrap_or(0.0),
                        },
                    };

                    min_x = min_x.min(target.x);
                    min_y = min_y.min(target.y);
                    max_x = max_x.max(target.x);
                    max_y = max_y.max(target.y);

                    total_seconds += top_off(&mut planner, &mut executor);

                    if planner.buffer_len() >= planner.capacity() - 1 {
                        return Err(anyhow!("BufferFull"));
                    }

                    planner
                        .plan_target(target, feedrate)
                        .map_err(|_| anyhow!("Target out of bounds"))?;
                }
                Instruction::Feedrate(value) => {
                    feedrate = value;
                }
                Instruction::Home => {
                    const HOMING_SPEED_MM_S: f32 = 20.0;

                    let mean_distance_mm = args.width.max(args.height) / 2.0;
                    let mean_travel_time = mean_distance_mm / HOMING_SPEED_MM_S;

                    total_seconds +=
                        flush_and_drain(&mut planner, &mut executor) + mean_travel_time as f64;
                }
                Instruction::Tool => {
                    const TOOL_ACTION_TIME_S: f64 = 0.5;

                    total_seconds +=
                        flush_and_drain(&mut planner, &mut executor) + TOOL_ACTION_TIME_S;
                }
                Instruction::WaitMs(value) => {
                    total_seconds += flush_and_drain(&mut planner, &mut executor) + value;
                }
            }
        }

        line_count += 1;
    }

    // End of file: nothing more will arrive, so settle whatever is left.
    total_seconds += flush_and_drain(&mut planner, &mut executor);

    println!(
        "{},{:.4},{:.4},{:.4},{:.4},{:.4}",
        line_count,
        total_seconds,
        min_x, min_y,
        max_x, max_y
    );
    Ok(())
}

fn top_off<const CAP: usize>(
    planner: &mut MotionPlanner<CAP>,
    executor: &mut MotionExecutor,
) -> f64 {
    let mut total_seconds = 0.0;

    loop {
        while !executor.prepared_is_full() {
            let Some((block, exit_speed_sqr)) = planner.peek_settled() else {
                break;
            };
            let prepared = MotionExecutor::prepare(&block, exit_speed_sqr);
            planner.dequeue_block();
            executor.push_prepared(prepared).ok();
        }

        if executor.current_block.is_none() {
            match executor.pop_prepared() {
                Some((block, x_dir, y_dir, reset)) => {
                    executor.commit_prepared(block, x_dir, y_dir, reset);
                }
                None => return total_seconds,
            }
        }

        let (interval, ..) = executor.tick().unwrap();
        total_seconds += interval.micros as f64 / 1_000_000.0;
    }
}

fn flush_and_drain<const CAP: usize>(
    planner: &mut MotionPlanner<CAP>,
    executor: &mut MotionExecutor,
) -> f64 {
    planner.flush();
    top_off(planner, executor)
}

#[derive(Debug)]
enum WordKind {
    G,
    M,
    F,
    X,
    Y,
    P,
}

#[derive(Debug)]
enum WordToken {
    G(u32),
    M(u32),
    F(f32),
    X(f32),
    Y(f32),
    P(f64),
}

fn token_from_kind(kind: WordKind, number: &str) -> Result<WordToken> {
    let token = match kind {
        WordKind::G => WordToken::G(number.parse()?),
        WordKind::M => WordToken::M(number.parse()?),
        WordKind::F => WordToken::F(number.parse()?),
        WordKind::X => WordToken::X(number.parse()?),
        WordKind::Y => WordToken::Y(number.parse()?),
        WordKind::P => WordToken::P(number.parse()?),
    };

    Ok(token)
}

fn tokenize_line(line: &str) -> Result<Vec<WordToken>> {
    let mut tokens = Vec::new();
    let mut chars = line.chars().peekable();
    let mut current_word: Option<WordKind> = None;
    let mut number = String::new();

    while let Some(c) = chars.peek().copied() {
        match c {
            ' ' | '\t' => {
                if let Some(kind) = current_word.take()
                    && !number.is_empty()
                {
                    tokens.push(token_from_kind(kind, &number)?);
                    number.clear();
                }

                chars.next();
            }

            'G' | 'M' | 'F' | 'X' | 'Y' | 'P' => {
                if let Some(kind) = current_word.take()
                    && !number.is_empty()
                {
                    tokens.push(token_from_kind(kind, &number)?);
                    number.clear();
                }

                current_word = Some(match c {
                    'G' => WordKind::G,
                    'M' => WordKind::M,
                    'F' => WordKind::F,
                    'X' => WordKind::X,
                    'Y' => WordKind::Y,
                    'P' => WordKind::P,
                    _ => unreachable!(),
                });

                chars.next();
            }

            '0'..='9' | '.' | '-' => {
                number.push(c);
                chars.next();
            }

            // The parser doesn't support comments between the content of a line.
            ';' | '(' => {
                break;
            }

            _ => {
                chars.next();
            }
        }
    }

    if let Some(kind) = current_word.take()
        && !number.is_empty()
    {
        tokens.push(token_from_kind(kind, &number)?);
    }

    Ok(tokens)
}

#[derive(Debug)]
enum Instruction {
    AbsoluteProgramming,
    IncrementalProgramming,
    Segment(Option<f32>, Option<f32>),
    Feedrate(f32),
    Home,
    Tool,
    WaitMs(f64),
}

enum ProgrammingMode {
    Incremental,
    Absolute,
}

fn lowering_pass(tokens: Vec<WordToken>, ignore_unknown: bool) -> Result<Vec<Instruction>> {
    let mut instructions = Vec::new();

    let mut segment_index: Option<usize> = None;
    let mut dwell_index: Option<usize> = None;

    let mut x: Option<f32> = None;
    let mut y: Option<f32> = None;
    let mut dwell: Option<f64> = None;
    let mut feedrate: Option<f32> = None;

    for token in tokens {
        match token {
            WordToken::G(1) => {
                segment_index = Some(instructions.len());
            }
            WordToken::G(4) => {
                dwell_index = Some(instructions.len());
            }
            WordToken::G(28) => {
                instructions.push(Instruction::Home);
            }
            WordToken::G(90) => {
                instructions.push(Instruction::AbsoluteProgramming);
            }
            WordToken::G(91) => {
                instructions.push(Instruction::IncrementalProgramming);
            }
            WordToken::M(3) | WordToken::M(5) => {
                instructions.push(Instruction::Tool);
            }
            WordToken::F(value) => feedrate = Some(value),
            WordToken::X(value) => x = Some(value),
            WordToken::Y(value) => y = Some(value),
            WordToken::P(value) => dwell = Some(value),
            _ => {
                if !ignore_unknown {
                    Err(anyhow!("Unsupported code: {:?}", token))?
                }
            }
        }
    }

    if let Some(index) = segment_index {
        instructions.insert(index, Instruction::Segment(x, y));
    }

    if let Some(index) = dwell_index {
        instructions.insert(index, Instruction::WaitMs(dwell.unwrap_or_default()));
    }

    // Feedate is always modal. And takes precedence over everything else on
    // the same line, even if it appears at the end of it.
    if let Some(value) = feedrate {
        instructions.insert(0, Instruction::Feedrate(value));
    }

    Ok(instructions)
}

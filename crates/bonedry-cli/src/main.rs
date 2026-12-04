use bonedry_cli::{mcp, BoneDryEngine};
use bonedry_core::dsl::{GBNF_GRAMMAR, SPEC_REFERENCE};
use std::env;
use std::fs;
use std::io::{self, Read, Write};
use std::path::PathBuf;
use std::process;

fn print_usage() {
    eprintln!(
        "BoneDry 0.1.0 — Headless Rigging, Kinematics & Procedural Animation Engine\n\
         Usage:\n\
         \tbonedry spec [--gbnf]\n\
         \tbonedry eval [--strict] [--json] [--in <mesh.glb | ->] [-e <code>] [--out <path | -> ...] [--format <glb|png|mjcf|urdf|usda>] [script.bd | -]\n\
         \tbonedry inspect [--in <mesh.glb | ->] [-e <code>] [script.bd | -]\n\
         \tbonedry addons\n\
         \tbonedry mcp\n\
         Exit codes: 0=ok, 1=parse/eval error, 2=strict lint fail, 3=I/O error"
    );
}

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() {
        print_usage();
        process::exit(1);
    }

    match args[0].as_str() {
        "spec" => {
            if args.iter().any(|a| a == "--gbnf") {
                print!("{GBNF_GRAMMAR}");
            } else {
                print!("{SPEC_REFERENCE}");
            }
        }
        "addons" => {
            let engine = BoneDryEngine::new();
            let json = serde_json::to_string_pretty(engine.registry.manifests()).unwrap();
            println!("{json}");
        }
        "mcp" => {
            if let Err(e) = mcp::run_stdio_mcp() {
                eprintln!("mcp error: {e}");
                process::exit(1);
            }
        }
        "eval" | "inspect" => {
            let is_inspect = args[0] == "inspect";
            let mut strict = false;
            let mut outs: Vec<PathBuf> = Vec::new();
            let mut stream_stdout = false;
            let mut out_format = String::from("glb");
            let mut in_mesh: Option<String> = None;
            let mut inline_code: Option<String> = None;
            let mut script_path: Option<PathBuf> = None;

            let mut i = 1;
            while i < args.len() {
                match args[i].as_str() {
                    "--strict" => strict = true,
                    "--json" => {}
                    "--eval" | "-e" => {
                        i += 1;
                        if i >= args.len() {
                            eprintln!("-e requires script code");
                            process::exit(1);
                        }
                        inline_code = Some(args[i].clone());
                    }
                    "--in" | "-i" => {
                        i += 1;
                        if i >= args.len() {
                            eprintln!("--in requires a path or '-'");
                            process::exit(1);
                        }
                        in_mesh = Some(args[i].clone());
                    }
                    "--format" | "-f" => {
                        i += 1;
                        if i >= args.len() {
                            eprintln!("--format requires an extension (glb, png, mjcf, urdf, usda, ...)");
                            process::exit(1);
                        }
                        out_format = args[i].trim_start_matches('.').to_string();
                    }
                    "--out" | "-o" => {
                        i += 1;
                        if i >= args.len() {
                            eprintln!("--out requires a path or '-'");
                            process::exit(1);
                        }
                        if args[i] == "-" {
                            stream_stdout = true;
                        } else {
                            outs.push(PathBuf::from(&args[i]));
                        }
                    }
                    "-" => script_path = None,
                    other => script_path = Some(PathBuf::from(other)),
                }
                i += 1;
            }

            let mut engine = BoneDryEngine::new();

            // Optional Forma/Hullyeah pipe input: `--in <path | ->` mounts binary `.glb` into VFS
            let mut stdin_consumed = false;
            if let Some(ref src) = in_mesh {
                let bytes = if src == "-" {
                    stdin_consumed = true;
                    let mut buf = Vec::new();
                    io::stdin().read_to_end(&mut buf).unwrap_or_else(|e| {
                        eprintln!("failed to read binary stdin: {e}");
                        process::exit(3);
                    });
                    buf
                } else {
                    fs::read(src).unwrap_or_else(|e| {
                        eprintln!("failed to read input mesh '{src}': {e}");
                        process::exit(3);
                    })
                };
                engine.mount_file("-", bytes.clone());
                engine.mount_file("stdin.glb", bytes.clone());
                if src != "-" {
                    engine.mount_file(src.clone(), bytes);
                }
            }

            let code = if let Some(c) = inline_code {
                c
            } else if let Some(ref p) = script_path {
                fs::read_to_string(p).unwrap_or_else(|e| {
                    eprintln!("failed to read '{}': {e}", p.display());
                    process::exit(3);
                })
            } else if !stdin_consumed {
                let mut buf = String::new();
                io::stdin().read_to_string(&mut buf).unwrap_or_else(|e| {
                    eprintln!("failed to read stdin: {e}");
                    process::exit(3);
                });
                buf
            } else {
                eprintln!("error: --in - consumes stdin; pass script via -e <code> or <script.bd>");
                process::exit(1);
            };

            let base_dir = script_path
                .as_ref()
                .and_then(|p| p.parent())
                .filter(|p| !p.as_os_str().is_empty());

            match engine.eval_script(&code, strict, &outs, base_dir) {
                Ok(out) => {
                    if stream_stdout {
                        // Stream primary artifact bytes directly to stdout (Unix pipe friendly);
                        // emit JSON telemetry to stderr.
                        let prev_mem = engine.memory_only;
                        engine.memory_only = true;
                        let virtual_path = PathBuf::from(format!("stdout.{out_format}"));
                        match engine.export_paths(&[virtual_path], None) {
                            Ok(_) => {
                                let arts = engine.take_captured_outputs();
                                engine.memory_only = prev_mem;
                                if let Some(primary) = arts.first() {
                                    if let Err(e) = io::stdout().write_all(&primary.bytes) {
                                        eprintln!("failed to write stdout: {e}");
                                        process::exit(3);
                                    }
                                    let _ = io::stdout().flush();
                                    eprintln!("{}", serde_json::to_string(&out).unwrap());
                                } else {
                                    eprintln!("error: exporter produced no artifact for format '{out_format}'");
                                    process::exit(1);
                                }
                            }
                            Err(e) => {
                                engine.memory_only = prev_mem;
                                eprintln!("error: {e}");
                                process::exit(1);
                            }
                        }
                    } else if is_inspect {
                        println!(
                            "{}",
                            serde_json::to_string_pretty(&engine.inspect_json()).unwrap()
                        );
                    } else {
                        println!("{}", serde_json::to_string_pretty(&out).unwrap());
                    }
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    if e.starts_with("strict lint failed:") {
                        process::exit(2);
                    } else if e.starts_with("failed to read") || e.starts_with("failed to write") {
                        process::exit(3);
                    } else {
                        process::exit(1);
                    }
                }
            }
        }
        _ => {
            print_usage();
            process::exit(1);
        }
    }
}

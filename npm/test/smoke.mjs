import assert from "node:assert/strict";
import { createBoneDryWasm, evalPipe } from "../lib/runtime.mjs";

const { result, artifacts } = await evalPipe(
  `
  rig = tree_rig("oak", res=24)
  clip = rig | animate(name="breeze", duration=2.0, fps=30, loop=true)
    | wind_sway(speed=5.5, gust_hz=0.5, dir=(1, 0.25, 0))
    | lint(swept_collision=false)
  `,
  {
    strict: true,
    out: ["oak.png", "oak.glb", "oak.mjcf", "oak.urdf", "oak.usda"],
  }
);

assert.equal(result.links, 9);
assert.equal(result.lint, undefined, "expected 0-token clean lint");
assert.ok(artifacts.some((a) => a.path === "oak.png" && a.bytes.length > 1000));
assert.ok(artifacts.some((a) => a.path === "oak.glb" && Buffer.from(a.bytes.slice(0, 4)).toString("ascii") === "glTF"));
assert.ok(artifacts.some((a) => a.path === "oak.mjcf"));
assert.ok(artifacts.some((a) => a.path === "oak.urdf"));
assert.ok(artifacts.some((a) => a.path === "oak.export_loss_report.json"));
assert.ok(artifacts.some((a) => a.path === "oak.usda"));

// Verify virtual-FS `.glb` round-trip mounting
const glbArt = artifacts.find((a) => a.path === "oak.glb");
const rt = await createBoneDryWasm();
rt.mountFile("-", glbArt.bytes);
const spec = rt.callJson({ cmd: "spec" });
assert.equal(spec.resp.ok, true);
assert.ok(spec.resp.text.includes("BoneDry-Pipe"));

console.log(`bonedry-3d npm smoke test PASS (${artifacts.length} artifacts verified)`);

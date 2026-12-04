use crate::glb_export::GlbExporter;
use bonedry_core::{
    AddonManifest, BoneDryAddon, ExportArtifact, ExportContext, ExporterAddon, LintRuleAddon,
    RigProfileAddon,
};
use bonedry_render::{render_contact_sheet_png, ContactSheetConfig};

struct PngContactSheetExporter;

impl ExporterAddon for PngContactSheetExporter {
    fn id(&self) -> &str {
        "core.png"
    }

    fn extensions(&self) -> &[&str] {
        &[".png"]
    }

    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let bytes =
            render_contact_sheet_png(ctx.rig, ctx.clip, ctx.lint, &ContactSheetConfig::default());
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes,
            mime: "image/png".into(),
        }])
    }
}

/// Central Forma-style registry composing core exporters (`.glb`, `.png`) with modular addons
/// (`bonedry-robotics`, `bonedry-ue`, etc.).
pub struct AddonRegistry {
    manifests: Vec<AddonManifest>,
    exporters: Vec<Box<dyn ExporterAddon>>,
    profiles: Vec<Box<dyn RigProfileAddon>>,
    lint_rules: Vec<Box<dyn LintRuleAddon>>,
}

impl Default for AddonRegistry {
    fn default() -> Self {
        Self::with_core()
    }
}

impl AddonRegistry {
    pub fn with_core() -> Self {
        Self {
            manifests: vec![AddonManifest {
                id: "bonedry-core".into(),
                version: env!("CARGO_PKG_VERSION").into(),
                description: "Canonical glTF 2.0 (.glb) and zero-GPU 8-frame contact-sheet (.png)"
                    .into(),
                extensions: vec![".glb".into(), ".png".into()],
                profiles: Vec::new(),
            }],
            exporters: vec![Box::new(GlbExporter), Box::new(PngContactSheetExporter)],
            profiles: Vec::new(),
            lint_rules: Vec::new(),
        }
    }

    pub fn register_addon(&mut self, addon: &dyn BoneDryAddon) {
        self.manifests.push(addon.manifest());
        self.exporters.extend(addon.exporters());
        self.profiles.extend(addon.rig_profiles());
        self.lint_rules.extend(addon.lint_rules());
    }

    pub fn manifests(&self) -> &[AddonManifest] {
        &self.manifests
    }

    pub fn lint_rules(&self) -> &[Box<dyn LintRuleAddon>] {
        &self.lint_rules
    }

    pub fn profiles(&self) -> &[Box<dyn RigProfileAddon>] {
        &self.profiles
    }

    /// Dispatch export by longest matching file suffix (so `.ue.glb` wins over `.glb`).
    pub fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let lower = ctx
            .requested_path
            .to_string_lossy()
            .to_ascii_lowercase();

        let mut best: Option<(&dyn ExporterAddon, usize)> = None;
        for exp in &self.exporters {
            for ext in exp.extensions() {
                if lower.ends_with(ext) {
                    let len = ext.len();
                    if best.map_or(true, |(_, bl)| len > bl) {
                        best = Some((exp.as_ref(), len));
                    }
                }
            }
        }

        let (exporter, _) = best.ok_or_else(|| {
            format!(
                "no registered core or addon exporter matches '{}'",
                ctx.requested_path.display()
            )
        })?;
        exporter.export(ctx)
    }
}

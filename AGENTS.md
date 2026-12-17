# Rail Cart Inspection Portal | Shared instructions

All coding agents (Claude Code, Codex, Antigravity/Gemini, and others) use this file as their common project workflow. Claude Code imports it through the root CLAUDE.md; other agents read AGENTS.md directly. Do not import CLAUDE.md from here. All paths below are relative to the repository root.

## Start a task

1. Read [Project specification](docs/PROJECT_SPEC.md) for scope, measured geometry, environment and constraints.
2. Read [Project state](docs/FUSION_STATE.md) for verified work, gaps and the next checkpoint. Open [the session log](docs/FUSION_LOG.md) only for the history of a specific item.
3. Read the relevant sections of [Architecture](docs/SENSOR_FUSION.md) for design, interfaces, experiments and acceptance criteria. Review all three documents before implementing changes across modules.
4. Before adding code or directories, check [Repository structure](docs/PROJECT_STRUCTURE.md) for where each stage's code lives and which layers may import Isaac Sim or read truth.
5. Read [Engineering standards](docs/ENGINEERING_STANDARDS.md) for hardcoding, configuration, dependency, error/logging, testing, automated-check and role rules.
6. Inspect the current working tree, relevant YAML, scripts and assets. Reconcile the handoff with actual files. Preserve unrelated changes. A plan, a prior model's summary or a preview alone cannot establish that a feature works.

## Work within the current request

- Follow the user's latest scope. For documentation-only or review tasks, do not regenerate assets or launch simulations.
- Preserve the V4 Single Pass decision, cleaned 3DGS background, one editable mesh cart and nine configured instruments. Keep the presentation view separate. Use the specification for all details.
- Confirm local runtime access before claiming Isaac Sim or GPU results. Follow the PowerShell and reproducibility rules in the specification. Keep original scan data intact.
- For visual changes inspect actual renders when available. For unavailable checks report what remains unverified. Distinguish synthetic fixtures, replay, simulation and hardware results.

## Maintain one shared record

| Change | Edit |
|---|---|
| Project scope, lasting constraints or confirmed hardware decisions | docs/PROJECT_SPEC.md |
| Architecture, interfaces, experiment design or acceptance criteria | docs/SENSOR_FUSION.md |
| Repository layout, module boundaries, stage order and version-control policy | docs/PROJECT_STRUCTURE.md |
| Engineering standards and agent roles | docs/ENGINEERING_STANDARDS.md |
| How the system works for a new developer: data flow, entry points, design decisions, debugging, extension | docs/DEVELOPER_GUIDE.md |
| What the project is, requirements and how to run it | README.md |
| Current implementation status, evidence, blockers and next action (one page, rewritten in place) | docs/FUSION_STATE.md |
| Dated session details: commands, numbers, review rounds (append only) | docs/FUSION_LOG.md |
| Shared workflow or document routing | AGENTS.md |
| Claude-specific compatibility only | CLAUDE.md |

Update only affected documents. After development, refresh the handoff in FUSION_STATE.md (status table, blockers, latest handoff) and append the dated details to FUSION_LOG.md, with changed paths, observed results and a concrete next step. For read-only tasks, report findings without editing. Before writing a handoff, recheck the current file and preserve newer entries. Record unresolved conflicts rather than silently changing measurements or promoting plans to completed work.

All coding agents must access the same current files. Separate clones and branches require the relevant code, configuration and documentation changes to be transferred together. Do not rely on private chat memory. Do not commit, push or publish unless requested.


## Agent Collaboration and Review Policy

- Do not perform full-repository reviews unless explicitly requested.
- Review only the Git diff, affected modules, and relevant dependencies.
- Do not repeat reviews already completed by another agent unless material changes invalidate the previous review.
- Prefer deterministic automated tests over LLM-based verification.
- Assign only one independent reviewer per standard implementation task.
- Require multi-model reviews only for high-risk architectural changes, security issues, or critical algorithms.
- Limit automated AI review and revision to two rounds. Escalate unresolved issues to the human operator.
- Report only actionable findings with severity, file location, evidence, and recommended fixes.
- Share structured task summaries instead of complete conversation histories.
- Do not introduce unrelated refactoring during code review.
- Stop when the acceptance criteria are satisfied.
# Rail Cart Inspection Portal | Shared instructions

The common workflow for every coding agent on this project (Claude Code, Codex, Antigravity/Gemini and others).
This file is the only copy: Claude Code loads it through the one-line `CLAUDE.md`, other agents read it directly.
Paths are relative to the repository root.

## Start a task

0. [AMIP_System_Design_v1.md](docs/AMIP_System_Design_v1.md): the frozen system-level design the code evolves
   toward (seven modules, the inspection flow, lifecycle, failure handling). The platform mainly serves a
   re-inspection Agent workflow. For system boundaries and module duties it wins over the documents below; for
   measured values PROJECT_SPEC wins.
1. [PROJECT_SPEC.md](docs/PROJECT_SPEC.md): scope, measured geometry, hardware decisions, environment.
2. [FUSION_STATE.md](docs/FUSION_STATE.md): what is verified, what is blocked, what comes next. Open
   [FUSION_LOG.md](docs/FUSION_LOG.md) only for the history of one specific item.
3. [SENSOR_FUSION.md](docs/SENSOR_FUSION.md): the relevant sections for design, interfaces and acceptance.
   Read all three before changing code across modules.
4. [PROJECT_STRUCTURE.md](docs/PROJECT_STRUCTURE.md): read before adding code or directories. It says where each
   piece of code lives and which layer may import Isaac Sim or read truth.
5. [ENGINEERING_STANDARDS.md](docs/ENGINEERING_STANDARDS.md): hardcoding, configuration, errors, logging, tests.
6. Inspect the working tree, YAML, scripts and assets. Reconcile the handoff with the actual files, and preserve
   unrelated changes. A plan, a previous model's summary or a preview is not evidence that a feature works.

[DEVELOPER_GUIDE.md](docs/DEVELOPER_GUIDE.md) is the guided tour for someone new to the code; start there instead
of 3–5 when the task is to understand the system rather than to change a known part of it.

## Work within the current request

- Follow the user's latest scope. For documentation-only or review tasks, never regenerate assets or launch a
  simulation.
- Preserve the invariants in PROJECT_SPEC: V4 Single Pass, cleaned 3DGS background, one frozen editable mesh cart,
  nine configured instruments, the presentation camera separate from them.
- Confirm local runtime access before claiming any Isaac Sim or GPU result. Keep
  `assets/environments/projectroom/scan/` untouched.
- Inspect actual renders for visual changes. Report unavailable checks as unverified, and distinguish synthetic
  fixtures, replay, simulation and hardware evidence.
- Commit small, logical milestones locally (with tests passing); do not push, merge, or publish unless asked.

## Maintain one shared record

| Change | Edit |
|---|---|
| System-level design (frozen; revise only with the user, as a dated revision note) | docs/AMIP_System_Design_v1.md |
| Scope, lasting constraints, confirmed hardware decisions | docs/PROJECT_SPEC.md |
| Architecture, interfaces, algorithms as implemented, acceptance criteria | docs/SENSOR_FUSION.md |
| Repository layout, module boundaries, stage order, version control | docs/PROJECT_STRUCTURE.md |
| Engineering standards: hardcoding, configuration, errors, tests, automated checks | docs/ENGINEERING_STANDARDS.md |
| How the system works for a new developer | docs/DEVELOPER_GUIDE.md |
| What the project is and how to run it | README.md |
| Current status, evidence, blockers, next action (one page, rewritten in place) | docs/FUSION_STATE.md |
| The one to-do list: work items in order, their checks, decisions the user owes | docs/IMPLEMENTATION_PLAN.md |
| Dated session details: commands, numbers (append only) | docs/FUSION_LOG.md |
| What each file is and how it works (generated: after adding, removing or redescribing a file run `tools/file_reference.py`) | docs/FILE_REFERENCE.md |
| Shared workflow and document routing | AGENTS.md |

Update only the documents a change affects. After development, refresh FUSION_STATE.md (status table, blockers,
latest handoff) and append the dated details to FUSION_LOG.md with changed paths, observed results and one concrete
next step. Recheck the current FUSION_STATE.md first and preserve newer entries. For read-only tasks, report
findings without editing. Record an unresolved conflict. Do not change a measurement to hide it, and do not promote
a plan to completed work.

All agents work from the same current files. Separate clones or branches must carry the code, configuration and
documentation changes together; private chat memory is not a record.

## Review policy

- Review the git diff, the modules it touches and their dependencies. Do not review the whole repository unless asked.
- Prefer deterministic automated tests to LLM verification.
- Do not repeat a review another agent already completed, unless material changes invalidate it.
- One independent reviewer per standard task; several models only for high-risk architecture, security or a
  critical algorithm. At most two automated review-and-revision rounds, then escalate to the user.
- Report actionable findings only: severity, file location, evidence, recommended fix.
- No unrelated refactoring during a review. Stop when the acceptance criteria are met.

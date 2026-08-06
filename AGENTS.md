## Agent skills

### Motor control safety

Before modifying PID, motor commands, CAN torque output, output limits, ramp limits, stop handling, or fault handling, read `docs/agents/control-safety.md`. This project drives a connected physical motor: preserve the control safety envelope and every existing protection path.

Until the user explicitly authorizes otherwise, every motor-control path must remain at or below the 15 N force authorization recorded in `docs/agents/control-safety.md`.

### Issue tracker

Issues and specs are tracked as local Markdown files under `.scratch/`. See `docs/agents/issue-tracker.md`.

### Triage labels

Use the default five-label vocabulary: `needs-triage`, `needs-info`, `ready-for-agent`, `ready-for-human`, and `wontfix`. See `docs/agents/triage-labels.md`.

### Domain docs

This is a single-context repository using root `CONTEXT.md` and `docs/adr/`. See `docs/agents/domain.md`.

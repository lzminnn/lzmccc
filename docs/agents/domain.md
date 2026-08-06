# Domain Docs

Engineering skills should consume this repository's domain documentation as follows.

## Before exploring

- Read `CONTEXT.md` at the repository root when it exists.
- Read `CONTEXT-MAP.md` instead when it exists, then read each relevant context's `CONTEXT.md`.
- Read ADRs in `docs/adr/` that touch the area being changed.

If these files do not exist, proceed silently. `/domain-modeling` creates them when terminology or decisions are resolved.

## Layout

This is a single-context repository:

```text
/
├── CONTEXT.md
├── docs/adr/
└── src/
```

## Vocabulary and conflicts

Use the terms defined in `CONTEXT.md` when naming domain concepts in issues, proposals, hypotheses, or tests. If a needed concept is missing, flag the gap for `/domain-modeling`.

If a proposed change contradicts an existing ADR, surface the conflict explicitly rather than silently overriding it.

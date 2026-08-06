# Issue tracker: Local Markdown

Issues and specs for this repository live as Markdown files in `.scratch/`.

## Conventions

- One feature per directory: `.scratch/<feature-slug>/`
- The spec is `.scratch/<feature-slug>/spec.md`
- Implementation issues are one file per ticket at `.scratch/<feature-slug>/issues/<NN>-<slug>.md`, numbered from `01`.
- Triage state is recorded as a `Status:` line near the top of each issue file; see `triage-labels.md`.
- Comments and conversation history are appended under a `## Comments` heading.

## Publishing

When a skill says to publish to the issue tracker, create a new file under `.scratch/<feature-slug>/`, creating the directory as needed.

When a skill says to fetch a ticket, read the referenced Markdown path supplied by the user.

## Wayfinding

For `/wayfinder`, use `.scratch/<effort>/map.md` as the map and one numbered child ticket per question under `.scratch/<effort>/issues/`. Record `Type:`, `Status:`, and, when applicable, `Blocked by:` near the top of each ticket. A ticket is unblocked when every listed dependency is `resolved`.

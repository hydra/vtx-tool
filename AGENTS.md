# Project Instructions

## Commands

Use `cargo` for building, see hints in README.md

## Code Style

- Apply `cargo rustfmt` to new changes.
- Do not add comments that describe what the code does.
- It is acceptable to add comments to describe WHY the code does what it does, but only
  where it is non-obvious.
- Prefer code that documents itself using well named methods, modules, functions, constants, etc.
- complicated boolean logic in `if` statements can be extracted to well named boolean
  variables to make long `if` expressions more readable, but be wary of breaking `if` short-circuiting when doing so.

## Workflow

- Ensure all code compiles, refer to the github workflow.
- Don't commit anything unless instructed by a human.

## Architecture

- apply engineering principles for any new changes.
- if a change violates engineering principles investigate and suggest a refactoring approach.

## Rules

Follow the rules in `assets/agents/rules/`:

- `assets/agents/rules/architecture.md`
- `assets/agents/rules/code-quality.md`
- `assets/agents/rules/database.md`
- `assets/agents/rules/engineering-principles.md`
- `assets/agents/rules/error-handling.md`
- `assets/agents/rules/performance.md`

## TinySA

- Before changing any code related to the TinySA, check `assets/tinysa/README.md`. It documents
  the verified TinySA USB protocol, including where the official documentation is wrong.

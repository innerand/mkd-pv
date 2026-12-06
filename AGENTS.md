# AGENTS.md

Contributions (human or AI) to this repository follow these rules.

## Commit style: Conventional Commits

- Commit messages follow the
  [Conventional Commits](https://www.conventionalcommits.org/) spec:
  `type(scope)!: subject`, e.g. `feat(radio): add channel scan`,
  `fix(store): torn-write recovery skipped first record`.
- Types: `feat`, `fix`, `docs`, `refactor`, `test`, `chore`, `perf`.
  Scope is optional but encouraged (`radio`, `packet`, `store`, `leds`,
  `pvcore`, `tools`, `serial`).
- `!` / `BREAKING CHANGE:` footer for breaking changes (e.g. serial
  protocol changes that host tooling must track).
- The subject line is imperative, lowercase, no trailing period.
- AI-assisted commits add a `Co-authored-by:` trailer for the AI
  collaborator (e.g. `Co-authored-by: GLM <glm@z.ai>`).

## Versioning: Semantic Versioning

- [SemVer](https://semver.org/) 
- Bump the version in `Cargo.toml` and `pvcore/Cargo.toml` together,
  in the same commit as the change that triggers the bump.
- Release commits get a git tag `v<semver>` (e.g. `v0.0.1-beta.1`).
  `build.rs` embeds the last reachable `v*` tag as the firmware
  version (boot banner + `VER` serial command); building between
  tags yields `vX.Y.Z-beta.N-g<sha>`.
- Braking protocol changes must bump major.

## Serial protocol is a contract

- The serial line protocol (see README) is consumed by host tooling;
  change it only deliberately, with a `BREAKING CHANGE` note, and keep
  the README table in sync.

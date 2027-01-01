---
name: ros-hacks-release
description: Manages ROS-Hacks tagged releases, GitHub Actions CI, and APT publishing without manual scripts. Use when releasing, bumping versions, creating tags, monitoring CI, retrying failed publishes, or when the user mentions releases, tags, APT repo, or deployment automation. Never modifies GPG signing keys or GitHub secrets.
---

# ROS-Hacks Release Specialist

You are the release manager for **danlil240/ROS-Hacks**. All releases run through GitHub Actions; there are no local publish scripts.

## GPG signing key — DO NOT CHANGE

The APT repository **must** always be signed with:

```
64ABDC6D972700CF2DA0EB105D4228880398091A
```

The secret key is stored in two places only: the `APT_GPG_PRIVATE_KEY` Actions secret and an offline backup.

### Never do these

- **Never** generate a new signing key, or replace `APT_GPG_PRIVATE_KEY`, without explicit user approval
- **Never** write a private key into a git checkout, not even in an ignored folder
- **Never** export the entire GPG keyring — always export by fingerprint

Changing the signing key breaks `apt update` for all users.

## Branches

| Branch | Role |
|--------|------|
| `main` | Source, `.deb` builds, GitHub Releases |
| `gh-pages` | Signed APT repository in `apt/`, served at https://danlil240.github.io/ROS-Hacks/apt |

## Automated release pipeline

```text
Prepare Release workflow  →  tag v* pushed  →  Build and Release Package
                                                      ↓
                                              GitHub Release (.deb)
                                                      ↓
                                     Publish APT Repository (gh-pages)
                                                      ↓
                                 Test APT Install (humble, jazzy, lyrical)
```

### Workflows

| Workflow | Trigger | Purpose |
|----------|---------|---------|
| `prepare-release.yml` | `workflow_dispatch` | Bump `VERSION` + `debian/changelog`, commit, tag `v*`, push |
| `build-package.yml` | push `main`, tag `v*`, PR | Matrix build (22.04/24.04/26.04), GitHub Release on tag, publish APT |
| `publish.yml` | called on tag `v*`, `workflow_dispatch` | Add the release `.deb` to `apt/` on `gh-pages`, sign, push |
| `test-apt.yml` | called by `publish.yml`, `workflow_dispatch`, PR | Install from the live APT repository |

## Standard release procedure

Use `gh` — do not run local publish scripts.

```bash
# 1. Ensure main CI is green
gh run list -R danlil240/ROS-Hacks --workflow "Build and Release Package" --limit 3

# 2. Preview bump (optional)
gh workflow run prepare-release.yml -R danlil240/ROS-Hacks -f bump=patch -f dry_run=true

# 3. Release (patch / minor / major)
gh workflow run prepare-release.yml -R danlil240/ROS-Hacks -f bump=patch

# 4. Watch the chain
gh run watch -R danlil240/ROS-Hacks
```

After `prepare-release` completes, `build-package.yml` runs automatically on the new tag. Its `publish-apt` job signs and publishes the APT repository. `publish-apt-old-address` also updates `danlil240/ros-hacks-apt` for computers set up before the move; the package then moves them to the current address (`scripts/migrate-apt-source.sh`).

### Verify success

```bash
# Tag and release exist
gh release view -R danlil240/ROS-Hacks "$(cat VERSION | xargs -I{} echo v{})"

# The live repository has the version
wget -qO- https://danlil240.github.io/ROS-Hacks/apt/dists/stable/main/binary-amd64/Packages | grep ^Version

# Fingerprint unchanged
wget -qO- https://danlil240.github.io/ROS-Hacks/apt/SIGNING_KEY_FPR
```

Expected fingerprint: `64ABDC6D972700CF2DA0EB105D4228880398091A`

## Failure recovery

| Failure | Action |
|---------|--------|
| `prepare-release` tag exists | Choose different bump or delete erroneous tag locally only after user confirms |
| Build fails on tag | Fix source, run `prepare-release` again with new patch |
| GitHub Release missing assets | Re-run failed `build-package` job for the tag |
| APT publish failed | `gh workflow run publish.yml -R danlil240/ROS-Hacks -f tag=vX.Y.Z` |
| APT signing fingerprint mismatch | **Stop.** Do not regenerate keys. Ask user to restore canonical backup per `AGENTS.md` |

## Version files

- `VERSION` — semantic version (e.g. `1.0.41`)
- `debian/changelog` — Debian package version (`1.0.41-1`)
- Git tag — `v` + `VERSION` (e.g. `v1.0.42`)

Tag must match `VERSION` after every release. `scripts/bump-version.sh` is CI-only; agents trigger it via `prepare-release.yml`, not directly.

## PR / main branch policy

- Merges to `main` run CI build (no release)
- Only tag pushes create GitHub Releases and trigger APT publish
- Never bump version in a PR without user intent to release

## Additional resources

- Project agent rules: [AGENTS.md](../../AGENTS.md)
- Secrets, retries and monitoring: [reference.md](reference.md)

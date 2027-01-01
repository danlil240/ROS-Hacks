# Agent instructions — ROS-Hacks

## APT signing key — DO NOT CHANGE

The APT repository (`apt/` on the `gh-pages` branch) **must** always be signed with:

```
64ABDC6D972700CF2DA0EB105D4228880398091A
```

The secret key is stored in two places only: the `APT_GPG_PRIVATE_KEY` Actions secret and an offline backup.

### Never do these

- **Never** generate a new signing key, or replace `APT_GPG_PRIVATE_KEY`, without explicit user approval
- **Never** write a private key into a git checkout, not even in an ignored folder
- **Never** export the entire GPG keyring — always export by fingerprint

### Publishing APT packages

Releases are published by CI only:

```bash
./scripts/release.sh           # patch bump (default)
./scripts/release.sh minor     # minor bump
./scripts/release.sh major     # major bump
./scripts/release.sh --dry-run # preview version bump
```

This triggers the full CI pipeline:
1. `prepare-release.yml` → bump version, tag, push
2. `build-package.yml` → build `.deb`, create GitHub release
3. `publish.yml` → add the `.deb` to `apt/` on `gh-pages`, sign it, push, and install it from
   https://danlil240.github.io/ROS-Hacks/apt on all supported ROS 2 versions

To publish an existing release again: `gh workflow run publish.yml -f tag=vX.Y.Z`

Changing the signing key breaks `apt update` for all users.

### Old address

`danlil240/ros-hacks-apt` has its own signing key and still receives every release. The package moves
computers from there to the address above (`scripts/migrate-apt-source.sh`, run by `debian/postinst`).
`debian/ros-hacks.gpg` is the public signing key that it installs.

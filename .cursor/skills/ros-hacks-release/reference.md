# ROS-Hacks release reference

## Secrets on danlil240/ROS-Hacks

| Secret | Used for |
|--------|----------|
| `APT_GPG_PRIVATE_KEY` | Signs the APT repository (`publish.yml`) |
| `RELEASE_PUSH_TOKEN` | Lets `prepare-release.yml` push the tag so that it starts the build |
| `ROS_HACKS_APT_DISPATCH_TOKEN` | Also updates the old address, `danlil240/ros-hacks-apt` (Actions: read and write) |

## Publish a release again

```bash
gh workflow run publish.yml -R danlil240/ROS-Hacks -f tag=vX.Y.Z
```

## CI monitoring shortcuts

```bash
# All recent ROS-Hacks runs
gh run list -R danlil240/ROS-Hacks --limit 10

# Failed runs only
gh run list -R danlil240/ROS-Hacks --status failure --limit 5

# Watch active run
gh run watch -R danlil240/ROS-Hacks <run-id>
```

## Signing key recovery

Only when the user explicitly requests it: set the `APT_GPG_PRIVATE_KEY` secret from the offline backup,
without copying the key into a git checkout, then publish the release again.

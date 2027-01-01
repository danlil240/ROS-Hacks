#!/usr/bin/env bash
# Add packages to the APT repository, rebuild its index and sign it.
#
# Usage: update-apt-repo.sh APT_DIR DEB...
#
# The secret key must already be in the GnuPG keyring. Its fingerprint must be
# the one in APT_DIR/SIGNING_KEY_FPR: a different key breaks `apt update` for
# everyone who already added the repository.
set -euo pipefail

apt_dir="$1"
shift
debs=()
for deb in "$@"; do debs+=("$(realpath "$deb")"); done

cd "$apt_dir"
fpr="$(tr -d '[:space:]' < SIGNING_KEY_FPR)"
if ! gpg --batch --list-secret-keys "$fpr" > /dev/null 2>&1; then
  echo "ERROR: the secret key $fpr is not in the keyring" >&2
  exit 1
fi

mkdir -p pool/main dists/stable/main/binary-amd64 dists/stable/main/binary-i386
for deb in "${debs[@]}"; do
  name="$(basename "$deb")"
  if ! dpkg-deb --fsys-tarfile "$deb" > /dev/null; then
    echo "ERROR: $name is damaged" >&2
    exit 1
  fi
  # A published version never changes.
  if [ -e "pool/main/$name" ]; then
    echo "$name is already published, keeping that file"
  else
    cp "$deb" "pool/main/$name"
    echo "added $name"
  fi
done

dpkg-scanpackages --multiversion pool/ > dists/stable/main/binary-amd64/Packages
: > dists/stable/main/binary-i386/Packages
for arch in amd64 i386; do
  gzip -9nkf "dists/stable/main/binary-$arch/Packages"
done

hashes() {
  local file
  for file in main/binary-*/Packages*; do
    echo " $("$1" "$file" | cut -d' ' -f1) $(stat -c%s "$file") $file"
  done
}
(
  cd dists/stable
  {
    echo "Origin: ROS-Hacks Repository"
    echo "Label: ROS-Hacks"
    echo "Suite: stable"
    echo "Codename: stable"
    echo "Architectures: amd64 i386"
    echo "Components: main"
    echo "Description: ROS-Hacks APT Repository"
    echo "Date: $(LC_ALL=C date -Ru)"
    echo "MD5Sum:"
    hashes md5sum
    echo "SHA256:"
    hashes sha256sum
  } > Release
  rm -f Release.gpg InRelease
  gpg --batch --yes --local-user "$fpr" --armor --detach-sign --output Release.gpg Release
  gpg --batch --yes --local-user "$fpr" --clearsign --output InRelease Release
)
gpg --batch --armor --export "$fpr" > ros-hacks.key

# Check the result the way apt does: with the published key only.
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
gpg --batch --dearmor < ros-hacks.key > "$tmp/key.gpg"
gpgv --keyring "$tmp/key.gpg" dists/stable/InRelease
gpgv --keyring "$tmp/key.gpg" dists/stable/Release.gpg dists/stable/Release
if grep -rlI 'PRIVATE KEY' . ; then
  echo "ERROR: a private key is in the published files" >&2
  exit 1
fi

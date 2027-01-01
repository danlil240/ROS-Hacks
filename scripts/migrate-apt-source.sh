#!/bin/sh
# Move a computer from the old APT address of ROS-Hacks to the current one.
# The package runs this after an installation or upgrade. It changes nothing
# on a computer that does not use the old address.
#
# Usage: migrate-apt-source.sh [APT_CONFIG_DIR]
set -eu

apt_etc="${1:-/etc/apt}"
new_key="$(dirname "$(readlink -f "$0")")/../ros-hacks.gpg"
key_file=/etc/apt/keyrings/ros-hacks.gpg
new_url=https://danlil240.github.io/ROS-Hacks/apt
old='https?://danlil240\.github\.io/ros-hacks-apt'
new='https?://danlil240\.github\.io/ROS-Hacks/apt'
old_line="^[[:space:]]*deb[[:space:]].*$old([/[:space:]].*)?\$"
new_line="^[[:space:]]*deb[[:space:]].*$new([/[:space:]].*)?\$"
old_uri="^URIs:[[:space:]]*$old/?[[:space:]]*\$"

lists=
sources=
has_new=
for file in "$apt_etc/sources.list" "$apt_etc"/sources.list.d/*.list; do
  [ -f "$file" ] || continue
  if grep -Eq "$new_line" "$file"; then has_new=1; fi
  if grep -Eq "$old_line" "$file"; then lists=1; fi
done
for file in "$apt_etc"/sources.list.d/*.sources; do
  [ -f "$file" ] || continue
  if grep -Eiq '^Enabled:[[:space:]]*no' "$file"; then continue; fi
  if grep -Eq "^URIs:.*$new" "$file"; then has_new=1; fi
  if ! grep -Eq "^URIs:.*$old" "$file"; then continue; fi
  # Only a file that has nothing but this repository is safe to rewrite.
  if [ "$(grep -c '^URIs:' "$file")" != 1 ] || ! grep -Eq "$old_uri" "$file"; then
    echo "ros-hacks: $file also has other repositories, so it was not changed." >&2
    echo "ros-hacks: the APT repository is now at $new_url" >&2
    exit 0
  fi
  sources=1
done
[ -n "$lists$sources" ] || exit 0

if [ -z "$has_new" ]; then
  mkdir -p "$apt_etc/keyrings"
  cp "$new_key" "$apt_etc/keyrings/ros-hacks.gpg.new"
  chmod 644 "$apt_etc/keyrings/ros-hacks.gpg.new"
  mv "$apt_etc/keyrings/ros-hacks.gpg.new" "$apt_etc/keyrings/ros-hacks.gpg"
  replace="s|$old_line|deb [signed-by=$key_file] $new_url stable main|"
else
  # The new address is already there: adding it twice can make apt fail.
  replace="s|$old_line|# &|"
fi

for file in "$apt_etc/sources.list" "$apt_etc"/sources.list.d/*.list; do
  if [ -f "$file" ] && grep -Eq "$old_line" "$file"; then
    sed -E -i "$replace" "$file"
  fi
done
for file in "$apt_etc"/sources.list.d/*.sources; do
  if ! [ -f "$file" ] || ! grep -Eq "$old_uri" "$file"; then continue; fi
  if grep -Eiq '^Enabled:[[:space:]]*no' "$file"; then continue; fi
  if [ -n "$has_new" ]; then
    sed -E -i -e '/^Enabled:/d' -e "s|$old_uri|&\nEnabled: no|" "$file"
  else
    printf 'Types: deb\nURIs: %s\nSuites: stable\nComponents: main\nSigned-By: %s\n' \
      "$new_url" "$key_file" > "$file"
  fi
done

echo "ros-hacks: updates now come from $new_url"

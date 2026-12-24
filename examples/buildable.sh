#!/usr/bin/env bash
# buildable.sh EXAMPLE_DIR SKELETON_DIR
#
# Succeeds if the example can build on WPILib's beta: none of its own vendordeps still uses the
# alpha "wpilibYear" field, which the beta GradleRIO refuses, and its skeleton has the vendordep of
# every vendor library its code uses (see vendordep/vendors.gradle). Otherwise prints why.
example=$1
skeleton=$2

for json in "$example"/vendordeps/*.json; do
  if [ -f "$json" ] && grep -q '"wpilibYear"' "$json"; then
    echo "$(basename "$json") has no beta release yet"
    exit 1
  fi
done

uses() { grep -rqE "$1" "$example/java" "$example/test" 2>/dev/null; }
has() { ls "$skeleton/vendordeps" "$example/vendordeps" 2>/dev/null | grep -q "^$1"; }

if uses 'com\.revrobotics|SparkWrapper|A301Wrapper' && ! has REVLib; then
  echo "no REVLib vendordep"
  exit 1
fi
if uses 'com\.ctre|TalonFXS?Wrapper' && ! has Phoenix6; then
  echo "no Phoenix 6 vendordep"
  exit 1
fi
if uses 'com\.thrifty|NovaWrapper' && ! has ThriftyLib; then
  echo "no ThriftyLib vendordep"
  exit 1
fi
exit 0

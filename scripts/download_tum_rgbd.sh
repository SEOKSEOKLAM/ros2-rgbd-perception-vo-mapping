#!/usr/bin/env bash
set -euo pipefail

DEST="data/tum_rgbd"
YES=false
DRY_RUN=false
VERIFY_ONLY=false

usage() {
  cat <<'EOF'
Download the TUM RGB-D fr1/xyz and fr1/desk datasets from official URLs.

Usage: scripts/download_tum_rgbd.sh [--yes] [--dry-run] [--verify-only] [--dest DIR]

  --yes          acknowledge the approximately 792 MB compressed download
  --dry-run      print planned URLs, paths, expected sizes and SHA256; do nothing
  --verify-only  verify already-downloaded archives; do not download or extract
  --dest DIR     destination (default: data/tum_rgbd)
  --help         show this help

The TUM RGB-D dataset is provided under CC BY 4.0. Cite Sturm et al., IROS 2012.
Archives are retained after extraction and must not be committed to Git.
No sudo or third-party mirror is used.
EOF
}

while (($#)); do
  case "$1" in
    --yes) YES=true ;;
    --dry-run) DRY_RUN=true ;;
    --verify-only) VERIFY_ONLY=true ;;
    --dest) shift; (($#)) || { echo "--dest needs a value" >&2; exit 2; }; DEST=$1 ;;
    --help|-h) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done

BASE="https://cvg.cit.tum.de/rgbd/dataset/freiburg1"
FILES=("rgbd_dataset_freiburg1_xyz.tgz" "rgbd_dataset_freiburg1_desk.tgz")
SIZES=(448204271 344011403)
SHA256=("a0236d97b8c30cd93b653656d2b6c293ff7c982a4130ef2a1a8beecdb124ef98" "e983d6830916e66dc4a46a71368046b149b283de87769690e7aa4e0b9483530c")

if $DRY_RUN; then
  for i in 0 1; do printf '%s -> %s/%s | %s bytes | sha256 %s\n' "$BASE/${FILES[$i]}" "$DEST" "${FILES[$i]}" "${SIZES[$i]}" "${SHA256[$i]}"; done
  exit 0
fi

if ! $VERIFY_ONLY && ! $YES; then
  echo "This downloads approximately 792 MB and retains both archives." >&2
  echo "Review THIRD_PARTY_NOTICES.md, then rerun with --yes." >&2
  exit 2
fi

mkdir -p "$DEST"
for i in 0 1; do
  archive="$DEST/${FILES[$i]}"
  if ! $VERIFY_ONLY; then
    curl --fail --location --continue-at - --retry 3 --output "$archive" "$BASE/${FILES[$i]}"
  fi
  test -f "$archive" || { echo "Missing archive: $archive" >&2; exit 1; }
  actual_size=$(stat -c '%s' "$archive")
  test "$actual_size" -eq "${SIZES[$i]}" || { echo "Size mismatch for ${FILES[$i]}" >&2; exit 1; }
  gzip -t "$archive"
  printf '%s  %s\n' "${SHA256[$i]}" "$archive" | sha256sum --check -
  sha256sum "$archive"
  if ! $VERIFY_ONLY; then tar -xzf "$archive" -C "$DEST"; fi
done

echo "TUM archives verified. They were not deleted and data/tum_rgbd is Git-ignored."

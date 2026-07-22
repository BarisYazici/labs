#!/usr/bin/env bash
###############################################################################
# fetch_urdf_assets.sh OUTPUT_DIR
#
# Fetch the FR3 URDF + *visual* meshes into OUTPUT_DIR so episode-viz can render
# the arm. The FR3 visual meshes are DELIBERATELY absent from this repo's git
# history; this script pulls them at build time only. OUTPUT_DIR is gitignored
# (see .gitignore -> assets/) and is never committed.
#
# What it produces in OUTPUT_DIR:
#   fr3.urdf                                   (mesh paths rewritten to relative)
#   meshes/robots/fr3/visual/link{0..7}.dae
#   meshes/robot_ee/franka_hand_white/visual/{hand,finger}.dae
#
# Collision meshes are dropped and every <collision> element is stripped from
# the URDF, so the produced URDF references only files that exist here.
#
# Pinned to franka_description tag 2.8.1 -- the latest release tag (checked via
# `git ls-remote --tags`) that ships robots/fr3/fr3.urdf.xacro and the
# meshes/robots/fr3/visual/*.dae assets. Bump FRANKA_DESCRIPTION_TAG to update.
#
# Idempotent: OUTPUT_DIR is recreated from scratch on every run. The clone and
# the throwaway xacro venv live under a temp dir that is always cleaned up.
#
# Requires: git, python3 (with venv + pip). Standalone `xacro` (no ROS) is
# pip-installed into a throwaway venv; `$(find franka_description)` xacro
# substitutions are resolved by textual replacement (no ament/ROS needed).
###############################################################################
set -euo pipefail

FRANKA_DESCRIPTION_TAG="2.8.1"
FRANKA_DESCRIPTION_URL="https://github.com/frankaemika/franka_description"

if [[ $# -ne 1 ]]; then
    echo "usage: $0 OUTPUT_DIR" >&2
    exit 2
fi

OUTPUT_DIR="$(mkdir -p "$1" && cd "$1" && pwd -P)"   # absolutize
WORK_DIR="$(mktemp -d)"
CLONE_DIR="${WORK_DIR}/franka_description"
VENV_DIR="${WORK_DIR}/xacro-venv"

cleanup() { rm -rf "${WORK_DIR}"; }
trap cleanup EXIT

echo "[fetch_urdf_assets] output dir : ${OUTPUT_DIR}"
echo "[fetch_urdf_assets] tag        : ${FRANKA_DESCRIPTION_TAG}"

# --- 1. clone the pinned tag (shallow) --------------------------------------
git clone --depth 1 --branch "${FRANKA_DESCRIPTION_TAG}" \
    "${FRANKA_DESCRIPTION_URL}" "${CLONE_DIR}" >/dev/null 2>&1
echo "[fetch_urdf_assets] cloned ${FRANKA_DESCRIPTION_URL}@${FRANKA_DESCRIPTION_TAG}"

# --- 2. standalone xacro in a throwaway venv (no ROS) ------------------------
python3 -m venv "${VENV_DIR}"
"${VENV_DIR}/bin/pip" install --quiet --upgrade pip >/dev/null
"${VENV_DIR}/bin/pip" install --quiet "xacro" >/dev/null
echo "[fetch_urdf_assets] installed standalone xacro"

# Resolve `$(find franka_description)` by textual replacement across every xacro
# file (the pip xacro package would otherwise need ament_index_python / ROS).
python3 - "${CLONE_DIR}" <<'PY'
import os, sys
root = sys.argv[1]
needle = "$(find franka_description)"
for dirpath, _dirs, files in os.walk(root):
    for name in files:
        if name.endswith(".xacro"):
            p = os.path.join(dirpath, name)
            with open(p) as f:
                text = f.read()
            if needle in text:
                with open(p, "w") as f:
                    f.write(text.replace(needle, root))
PY

# --- 3. render fr3.urdf ------------------------------------------------------
RAW_URDF="${WORK_DIR}/fr3.raw.urdf"
"${VENV_DIR}/bin/xacro" "${CLONE_DIR}/robots/fr3/fr3.urdf.xacro" > "${RAW_URDF}"
echo "[fetch_urdf_assets] rendered fr3.urdf.xacro"

# --- 4. recreate OUTPUT_DIR, rewrite mesh paths, strip collision, copy visuals
# Guard the destructive wipe: OUTPUT_DIR is already absolutized above, but refuse
# to ever `rm -rf` a root/empty/too-shallow or obviously-system path.
case "${OUTPUT_DIR}" in
    "" | "/")
        echo "[fetch_urdf_assets] refusing to wipe empty or root path: '${OUTPUT_DIR}'" >&2
        exit 3
        ;;
    /bin | /boot | /dev | /etc | /home | /lib | /lib64 | /opt | /proc | /root | /run | /sbin | /srv | /sys | /tmp | /usr | /var)
        echo "[fetch_urdf_assets] refusing to wipe system dir: '${OUTPUT_DIR}'" >&2
        exit 3
        ;;
esac
# Require at least 2 path levels deep (e.g. /a/b), never a single top-level dir.
depth="$(echo "${OUTPUT_DIR}" | tr -cd '/' | wc -c)"
if [[ "${depth}" -lt 2 ]]; then
    echo "[fetch_urdf_assets] refusing to wipe suspiciously shallow path: '${OUTPUT_DIR}'" >&2
    exit 3
fi
rm -rf "${OUTPUT_DIR:?}"/*
mkdir -p "${OUTPUT_DIR}"

python3 - "${RAW_URDF}" "${CLONE_DIR}" "${OUTPUT_DIR}" <<'PY'
import os, shutil, sys
import xml.etree.ElementTree as ET

raw_urdf, clone_dir, out_dir = sys.argv[1], sys.argv[2], sys.argv[3]
PKG_PREFIX = "package://franka_description/"

tree = ET.parse(raw_urdf)
root = tree.getroot()

# Drop every <collision> element: episode-viz renders visuals only.
for link in root.findall("link"):
    for coll in link.findall("collision"):
        link.remove(coll)

# Rewrite visual mesh refs package://franka_description/<rel> -> <rel> and copy
# each referenced file from the clone into OUTPUT_DIR at the same relative path.
copied = 0
for mesh in root.iter("mesh"):
    fn = mesh.get("filename", "")
    if not fn.startswith(PKG_PREFIX):
        continue
    rel = fn[len(PKG_PREFIX):]          # e.g. meshes/robots/fr3/visual/link0.dae
    mesh.set("filename", rel)
    src = os.path.join(clone_dir, rel)
    dst = os.path.join(out_dir, rel)
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copy2(src, dst)
    copied += 1

tree.write(os.path.join(out_dir, "fr3.urdf"), xml_declaration=True, encoding="utf-8")
print(f"[fetch_urdf_assets] wrote fr3.urdf + copied {copied} visual meshes")
PY

echo "[fetch_urdf_assets] done -> ${OUTPUT_DIR}/fr3.urdf"

#!/usr/bin/env bash
# verify_so101.sh — SO-101 の URDF・STL・symlink を確かめる（読むだけ。何も書き換えない）
#   1. STL 13 個と URDF の sha256 が SHA256SUMS（shasum -c）と上流（SO-ARM100 a758567）に一致する。URDF はメッシュのパスを戻して上流と照合
#   2. ros2_ws/src/so101_description/meshes が git のモード 120000 の symlink で、リンク先が正しい
#   3. Unity 用と ROS 用の 2 つの URDF の差がメッシュのパスだけである
# 使い方: tools/so101/verify_so101.sh [--repo PATH]（既定: このスクリプトから 2 つ上のフォルダ）
# 終了コード: 0 = OK、1 = NG、2 = 使い方の誤り。macOS の bash 3.2 で動く。
set -uo pipefail

SO_ARM_COMMIT="a758567c3978dfeefe282ede0500085a48fe8f78"
URDF_SHA="3a65d2d35e68a8d2f0c2cc176d19b884506543c93ba72980145b80abe276022c"     # 上流 Simulation/SO101/so101_new_calib.urdf
LICENSE_SHA="c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4"  # 上流 LICENSE
MESHES="8cd2f241037ea377af1191fffe0dd9d9006beea6dcc48543660ed41647072424 base_motor_holder_so101_v1.stl
bb12b7026575e1f70ccc7240051f9d943553bf34e5128537de6cd86fae33924d base_so101_v2.stl
31242ae6fb59d8b15c66617b88ad8e9bded62d57c35d11c0c43a70d2f4caa95b motor_holder_so101_base_v1.stl
887f92e6013cb64ea3a1ab8675e92da1e0beacfd5e001f972523540545e08011 motor_holder_so101_wrist_v1.stl
785a9dded2f474bc1d869e0d3dae398a3dcd9c0c345640040472210d2861fa9d moving_jaw_so101_v1.stl
9be900cc2a2bf718102841ef82ef8d2873842427648092c8ed2ca1e2ef4ffa34 rotation_pitch_so101_v1.stl
75ef3781b752e4065891aea855e34dc161a38a549549cd0970cedd07eae6f887 sts3215_03a_no_horn_v1.stl
a37c871fb502483ab96c256baf457d36f2e97afc9205313d9c5ab275ef941cd0 sts3215_03a_v1.stl
d01d1f2de365651dcad9d6669e94ff87ff7652b5bb2d10752a66a456a86dbc71 under_arm_so101_v1.stl
475056e03a17e71919b82fd88ab9a0b898ab50164f2a7943652a6b2941bb2d4f upper_arm_so101_v1.stl
e197e24005a07d01bbc06a8c42311664eaeda415bf859f68fa247884d0f1a6e9 waveshare_mounting_plate_so101_v2.stl
4b17b410a12d64ec39554abc3e8054d8a97384b2dc4a8d95a5ecb2a93670f5f4 wrist_roll_follower_so101_v1.stl
6c7ec5525b4d8b9e397a30ab4bb0037156a5d5f38a4adf2c7d943d6c56eda5ae wrist_roll_pitch_so101_v2.stl"
MESH_REFS=34
URDF_DIR="unity/Assets/Robots/SO101/Urdf"
UNITY_URDF="${URDF_DIR}/so101_new_calib.urdf"
ROS_URDF="ros2_ws/src/so101_description/urdf/so101_new_calib.urdf"
LINK="ros2_ws/src/so101_description/meshes"
LINK_TARGET="../../../unity/Assets/Robots/SO101/Urdf/meshes"
P_UNITY='filename="meshes/'
P_ROS='filename="package://so101_description/meshes/'
P_UP='filename="assets/'

REPO="$(cd "$(dirname "$0")/../.." 2>/dev/null && pwd)"
while [ $# -gt 0 ]; do
  case "$1" in
    --repo) shift; REPO="${1:-}" ;;
    -h|--help) sed -n '2,8p' "$0"; exit 0 ;;
    *) echo "不明な引数: $1" >&2; exit 2 ;;
  esac
  shift
done
[ -d "$REPO" ] || { echo "リポジトリがありません: $REPO" >&2; exit 2; }
cd "$REPO" || exit 2

NG=0; NOK=0
ok() { printf '[ OK ] %s\n' "$*"; NOK=$((NOK+1)); }
ng() { printf '[ NG ] %s\n' "$*"; NG=$((NG+1)); }
sha() { if command -v shasum >/dev/null 2>&1; then shasum -a 256 "$1" | awk '{print $1}'; else sha256sum "$1" | awk '{print $1}'; fi; }
mesh_names() { printf '%s\n' "$MESHES" | awk '{print $2}'; }
mesh_sha() { printf '%s\n' "$MESHES" | awk -v n="$1" '$2==n{print $1}'; }
TMP="$(mktemp -d "${TMPDIR:-/tmp}/so101v.XXXXXX")"; trap 'rm -rf "$TMP"' EXIT
subst() { perl -pe "s#\\Q$1\\E#$2#g" "$3" > "$4"; }   # 末尾の改行の有無を変えない置換
count() { grep -o "$1" "$2" | wc -l | tr -d ' '; }

echo "=== verify_so101  repo=$REPO  upstream=SO-ARM100@${SO_ARM_COMMIT:0:7}"

echo "-- 1. sha256（SHA256SUMS と上流）"
SUMS="${URDF_DIR}/SHA256SUMS"
if [ -f "$SUMS" ]; then
  printf '%s\n' "$MESHES" | awk '{print $1"  meshes/"$2}' > "$TMP/sums"
  if cmp -s "$SUMS" "$TMP/sums"; then ok "SHA256SUMS が上流 a758567 の 13 個と一致"; else ng "SHA256SUMS が上流の一覧と違う"; fi
else ng "SHA256SUMS がありません"; fi
bad=0
for n in $(mesh_names); do
  f="${URDF_DIR}/meshes/$n"
  if [ ! -f "$f" ]; then ng "STL がありません: $n"; bad=1; continue; fi
  s="$(sha "$f")"
  if [ "$s" != "$(mesh_sha "$n")" ]; then ng "STL の sha256 が上流と違う: $n"; bad=1; fi
  if [ -f "$SUMS" ] && ! grep -qx "$s  meshes/$n" "$SUMS"; then ng "STL の sha256 が SHA256SUMS と違う: $n"; bad=1; fi
done
if [ "$bad" = 0 ]; then ok "STL 13 個の sha256 が SHA256SUMS と上流に一致"; fi
if [ -f "$SUMS" ]; then
  if command -v shasum >/dev/null 2>&1; then chk="shasum -a 256 -c"; else chk="sha256sum -c"; fi
  if (cd "$URDF_DIR" && $chk --quiet SHA256SUMS) >"$TMP/c.txt" 2>&1; then ok "${chk} SHA256SUMS: すべて OK"; else ng "${chk} SHA256SUMS が失敗: $(head -n 3 "$TMP/c.txt" | tr '\n' ' ')"; fi
fi
extra="$(find "${URDF_DIR}/meshes" -maxdepth 1 -type f -name '*.stl' 2>/dev/null | sed 's#.*/##' | sort | comm -23 - <(mesh_names | sort))"
[ -z "$extra" ] || ng "一覧にない STL: $(echo "$extra" | tr '\n' ' ')"
for u in "$UNITY_URDF:$P_UNITY" "$ROS_URDF:$P_ROS"; do
  f="${u%%:*}"; p="${u#*:}"
  if [ ! -f "$f" ]; then ng "URDF がありません: $f"; continue; fi
  subst "$p" "$P_UP" "$f" "$TMP/back.urdf"
  n="$(count "$p" "$f")"
  if [ "$n" = "$MESH_REFS" ] && [ "$(sha "$TMP/back.urdf")" = "$URDF_SHA" ] && ! grep -q "$P_UP" "$f"; then
    ok "$f: メッシュのパス ${n} か所を戻すと上流の URDF（sha256 ${URDF_SHA:0:12}…）と一致"
  else
    ng "$f: 上流と一致しない（パス ${n}/${MESH_REFS} か所、戻した sha256 $(sha "$TMP/back.urdf" | cut -c1-12)…）"
  fi
done
L="${URDF_DIR}/LICENSE_SO-ARM100.txt"
if [ -f "$L" ] && [ "$(sha "$L")" = "$LICENSE_SHA" ]; then ok "LICENSE_SO-ARM100.txt が上流の LICENSE と一致"; else ng "LICENSE_SO-ARM100.txt がないか上流と違う"; fi

echo "-- 2. meshes の symlink"
mode="$(git ls-files -s -- "$LINK" 2>/dev/null | awk '{print $1}')"
if [ "$mode" = 120000 ]; then ok "git のモード 120000（index）"; else ng "git のモードが ${mode:-なし}（120000 であること）"; fi
hmode="$(git ls-tree HEAD -- "$LINK" 2>/dev/null | awk '{print $1}')"
if [ -n "$hmode" ] && [ "$hmode" != 120000 ]; then ng "HEAD でのモードが $hmode"; fi
if [ -L "$LINK" ]; then
  t="$(readlink "$LINK")"
  if [ "$t" = "$LINK_TARGET" ]; then ok "リンク先 = $t"; else ng "リンク先が $t（$LINK_TARGET であること）"; fi
  miss=0; for n in $(mesh_names); do [ -f "$LINK/$n" ] || miss=$((miss+1)); done
  if [ "$miss" = 0 ]; then ok "リンク経由で STL 13 個が見える"; else ng "リンク経由で見えない STL が ${miss} 個"; fi
else
  ng "$LINK が symlink ではない（Windows や core.symlinks=false で clone した？）"
fi

echo "-- 3. Unity 用と ROS 用の URDF の差"
if [ -f "$UNITY_URDF" ] && [ -f "$ROS_URDF" ]; then
  subst "$P_UNITY" "$P_ROS" "$UNITY_URDF" "$TMP/u2r.urdf"
  if cmp -s "$TMP/u2r.urdf" "$ROS_URDF"; then
    ok "差はメッシュのパスだけ（${P_UNITY}… ↔ ${P_ROS}…、$(count "$P_UNITY" "$UNITY_URDF") か所）"
  else
    ng "メッシュのパス以外にも差があります:"; diff "$TMP/u2r.urdf" "$ROS_URDF" | head -n 20 | sed 's/^/      /'
  fi
else ng "URDF が 2 つそろっていません"; fi

if [ "$NG" = 0 ]; then echo "VERIFY_SO101: OK（${NOK} 項目）"; exit 0; fi
echo "VERIFY_SO101: NG（NG ${NG} 件 / OK ${NOK} 件）"; exit 1

#!/usr/bin/env bash
# so101_stage1.sh — SO-101 の URDF とメッシュを robots-unity-sim に入れる（1 回の実行で完結）
#
#   1. main から feat/so101-urdf を切る（既にあればそこへ切り替える）
#   2. TheRobotStudio/SO-ARM100 を commit a758567 で取得する（SHA-256 を照合）
#   3. unity/Assets/Robots/SO101/Urdf/ に URDF（メッシュのパスだけ assets/ → meshes/）と STL 13 個（meshes/）を置く
#   4. 上流 URDF との同一性チェック（違いはメッシュのパスだけであること。パスを戻すとバイト単位で一致すること）
#   5. LICENSE（Apache-2.0）の写しと NOTICE.md（出典とコミットのハッシュ、変更点）を置く
#   6. ros2_ws/src/so101_description の雛形（meshes は unity 側へのシンボリックリンク、URDF は package://）
#   6b. 取り込み確認用のエディタスクリプト unity/Assets/Robots/SO101/Editor/（GUI と batchmode 用。--no-editor-check で省略）
#   7. 変更をステージして差分を表示する。--push を付けたときだけ commit と push を行う（PR は作らない）
#
# 置き場所: リポジトリの tools/so101/so101_stage1.sh（NOTICE.md が参照）。確認は tools/so101/verify_so101.sh
# 使い方（Mac, bash 3.2 可）:
#   bash so101_stage1.sh                # 1〜7（commit はしない。差分を表示して止まる）
#   bash so101_stage1.sh --push         # 1〜7 のあと commit して origin に push（強制 push はしない）
# オプション: --repo PATH（既定 ~/workspace/robots-unity-sim） --no-fetch（git fetch をしない） --no-editor-check（6b を省略） --force（既存ファイルの中身が違っても置き換える。元は /tmp に退避）
# 守ること: 既存ファイルは上書きしない／何度実行しても同じ結果／push は --push のときだけ／rm -rf・reset --hard・push --force は使わない
set -euo pipefail

# ---------------- 固定値 ----------------
BRANCH="feat/so101-urdf"
BASE_BRANCH="main"
SO_ARM_REPO="TheRobotStudio/SO-ARM100"
SO_ARM_COMMIT="a758567c3978dfeefe282ede0500085a48fe8f78"
SO_ARM_SHORT="a758567"
RAW="https://raw.githubusercontent.com/${SO_ARM_REPO}/${SO_ARM_COMMIT}"
URDF_SHA="3a65d2d35e68a8d2f0c2cc176d19b884506543c93ba72980145b80abe276022c"
LICENSE_SHA="c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4"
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
POSTBUFFER=524288000   # push 失敗時の再試行で使う http.postBuffer（500 MB）
MESH_REFS=34   # filename="assets/..." の数（visual 17 + collision 17）

URDF_DIR="unity/Assets/Robots/SO101/Urdf"
MESH_DIR="${URDF_DIR}/meshes"
DESC="ros2_ws/src/so101_description"
LINK_TARGET="../../../unity/Assets/Robots/SO101/Urdf/meshes"
SCOPE="unity/Assets/Robots/SO101 ${DESC}"   # このスクリプトが触る範囲（git add もこの範囲だけ）

# ---------------- 引数 ----------------
REPO="${SO101_REPO:-$HOME/workspace/robots-unity-sim}"
CACHE="${SO101_CACHE:-$HOME/workspace/.cache/so101/${SO_ARM_SHORT}}"
PUSH=0; FETCH=1; FORCE=0; EDITOR_CHECK=1
while [ $# -gt 0 ]; do
  case "$1" in
    --push) PUSH=1 ;;
    --no-fetch) FETCH=0 ;;
    --force) FORCE=1 ;;
    --no-editor-check) EDITOR_CHECK=0 ;;
    --repo) shift; REPO="$1" ;;
    -h|--help) sed -n '2,22p' "$0"; exit 0 ;;
    *) echo "不明な引数: $1" >&2; exit 2 ;;
  esac
  shift
done

TS="$(date +%Y%m%d_%H%M%S)"
LOG="/tmp/so101_stage1_${TS}.log"
exec > >(tee -a "$LOG") 2>&1
NERR=0; NWARN=0; NNEW=0; NSAME=0
say()  { printf '%s\n' "$*"; }
ok()   { printf '[ OK ] %s\n' "$*"; }
info() { printf '[INFO] %s\n' "$*"; }
warn() { printf '[WARN] %s\n' "$*"; NWARN=$((NWARN+1)); }
err()  { printf '[ERR ] %s\n' "$*"; NERR=$((NERR+1)); }
die()  { printf '[STOP] %s\n' "$*"; say "ログ: $LOG"; exit 1; }
step() { printf '\n== %s\n' "$*"; }
sha()  { if command -v shasum >/dev/null 2>&1; then shasum -a 256 "$1" | awk '{print $1}'; else sha256sum "$1" | awk '{print $1}'; fi; }
fsize() { wc -c < "$1" | tr -d ' '; }
mesh_names() { printf '%s\n' "$MESHES" | awk '{print $2}'; }
mesh_sha() { printf '%s\n' "$MESHES" | awk -v n="$1" '$2==n{print $1}'; }
G() { git -C "$REPO" "$@"; }
# 標準入力のパスのうち SCOPE の外のものを出力する（bash 3.2 は $( ) の中の case を正しく解釈できないので関数にしておく）
in_scope() { local s; for s in $SCOPE; do case "$1" in "$s"|"$s"/*) return 0 ;; esac; done; return 1; }
not_in_scope() { local p; while IFS= read -r p; do if [ -n "$p" ] && ! in_scope "$p"; then printf '%s\n' "$p"; fi; done; }
# perl はファイル末尾の改行の有無を変えない（上流 URDF は末尾に改行がない。BSD sed は改行を足してしまう）
subst() { perl -pe "s#\\Q$1\\E#$2#g" "$3" > "$4"; }

say "=== so101_stage1  $(date '+%Y-%m-%d %H:%M:%S %Z')  repo=$REPO  push=$PUSH"
say "=== ログ: $LOG"

# ---------------- 0. 事前確認 ----------------
step "0. 事前確認"
for c in git curl perl; do command -v "$c" >/dev/null 2>&1 || die "$c がありません"; done
[ -d "$REPO" ] || die "リポジトリがありません: $REPO（clone 済みが前提）"
G rev-parse --is-inside-work-tree >/dev/null 2>&1 || die "git リポジトリではありません: $REPO"
REPO="$(cd "$REPO" && pwd -P)"
[ -d "$REPO/unity" ] || warn "unity/ がありません（骨組みの構成と違う？ このまま unity/Assets/Robots/SO101 を作ります）"
[ -d "$REPO/ros2_ws/src" ] || warn "ros2_ws/src がありません（作ります）"
info "remote origin: $(G remote get-url origin 2>/dev/null || echo なし)"
info "現在のブランチ: $(G rev-parse --abbrev-ref HEAD)"
# 範囲外に未コミットの変更があれば止める（範囲内の変更は、前回の実行の続きとして扱う）
outside="$(G status --porcelain -uall | cut -c4- | sed 's/.* -> //' | not_in_scope)"
if [ -n "$outside" ]; then printf '%s\n' "$outside" | sed 's/^/    範囲外の変更: /'; die "範囲外に未コミットの変更があります。片付けてから実行してください（このスクリプトは触りません）"; fi
ok "範囲外の未コミットの変更なし"

# ---------------- 1. ブランチ ----------------
step "1. ブランチ ${BRANCH}"
if [ "$FETCH" = 1 ] && G remote get-url origin >/dev/null 2>&1; then
  if G fetch --quiet origin "$BASE_BRANCH"; then ok "git fetch origin ${BASE_BRANCH}"; else warn "git fetch に失敗（ローカルの ${BASE_BRANCH} を使います）"; fi
fi
if G rev-parse --verify -q "origin/${BASE_BRANCH}" >/dev/null; then BASE="origin/${BASE_BRANCH}"; else BASE="${BASE_BRANCH}"; fi
G rev-parse --verify -q "$BASE" >/dev/null || die "基準の ${BASE} がありません"
if G rev-parse --verify -q "${BASE_BRANCH}" >/dev/null && [ "$BASE" != "$BASE_BRANCH" ] \
   && [ "$(G rev-parse "$BASE_BRANCH")" != "$(G rev-parse "$BASE")" ]; then
  warn "ローカルの ${BASE_BRANCH} と ${BASE} が違います。新しく切るときは ${BASE} を基準にします"
fi
cur="$(G rev-parse --abbrev-ref HEAD)"
if [ "$cur" = "$BRANCH" ]; then
  ok "すでに ${BRANCH} にいます（$(G log -1 --format='%h %s')）"
elif G rev-parse --verify -q "refs/heads/${BRANCH}" >/dev/null; then
  G switch --quiet "$BRANCH" || die "${BRANCH} に切り替えられません"
  ok "既存の ${BRANCH} に切り替えました"
else
  G switch --quiet -c "$BRANCH" "$BASE" || die "${BRANCH} を作れません"
  ok "${BASE}（$(G rev-parse --short "$BASE")）から ${BRANCH} を作りました"
fi
if ! G merge-base --is-ancestor "$BASE" HEAD 2>/dev/null; then warn "${BRANCH} は ${BASE} の最新を含んでいません（必要なら後で rebase。ここではしません）"; fi

# ---------------- 2. 上流を取得 ----------------
step "2. SO-ARM100 ${SO_ARM_SHORT} を取得（キャッシュ: ${CACHE}）"
fetch1() {  # $1=上流のパス $2=キャッシュ内の名前 $3=期待 sha
  local dst="${CACHE}/$2" tmp
  if [ -f "$dst" ] && [ "$(sha "$dst")" = "$3" ]; then ok "キャッシュ済み: $2"; return 0; fi
  [ -f "$dst" ] && die "キャッシュの SHA-256 が違います: $dst（手で消してからやり直してください）"
  mkdir -p "$(dirname "$dst")"
  tmp="$(mktemp "${TMPDIR:-/tmp}/so101dl.XXXXXX")"
  curl -fsSL --retry 3 --max-time 120 -o "$tmp" "${RAW}/$1" || { rm -f "$tmp"; die "取得に失敗: $1"; }
  [ "$(sha "$tmp")" = "$3" ] || { rm -f "$tmp"; die "SHA-256 不一致: $1（上流が書き換わった可能性。止めます）"; }
  mv "$tmp" "$dst"; chmod 0644 "$dst"; ok "取得: $2"
}
fetch1 "Simulation/SO101/so101_new_calib.urdf" "so101_new_calib.urdf" "$URDF_SHA"
fetch1 "LICENSE" "LICENSE" "$LICENSE_SHA"
for n in $(mesh_names); do fetch1 "Simulation/SO101/assets/$n" "assets/$n" "$(mesh_sha "$n")"; done
UP="${CACHE}/so101_new_calib.urdf"
refs="$(grep -o 'filename="assets/[^"]*"' "$UP" | sed 's#.*assets/##; s#"$##' | sort -u)"
[ "$refs" = "$(mesh_names | sort)" ] || die "上流 URDF の参照と STL 13 個の一覧が一致しません"
ok "上流 URDF が参照する STL = 13 個（一覧と一致）"

# ---------------- ファイルを置く（上書きしない） ----------------
place() {  # $1=元ファイル $2=リポジトリ相対の置き場所
  local src="$1" rel="$2" dest="$REPO/$2" bak
  if [ -L "$dest" ]; then err "置き場所がシンボリックリンクです: $rel"; return 0; fi
  if [ -e "$dest" ]; then
    if [ "$(sha "$dest")" = "$(sha "$src")" ]; then NSAME=$((NSAME+1)); return 0; fi
    warn "既存ファイルと中身が違います: $rel"
    case "$rel" in *.stl) say "    （バイナリ）既存 $(sha "$dest") / 新 $(sha "$src")" ;; *) diff -u "$dest" "$src" | head -n 40 | sed 's/^/    /' || true ;; esac
    if [ "$FORCE" = 1 ]; then
      bak="/tmp/so101_stage1_backup_${TS}/${rel}"; mkdir -p "$(dirname "$bak")"; cp -p "$dest" "$bak"
      cp "$src" "$dest"; chmod 0644 "$dest"; info "置き換えました（元は $bak）"; NNEW=$((NNEW+1))
    else
      err "上書きしません: $rel（置き換えるなら --force。元は /tmp に退避されます）"
    fi
    return 0
  fi
  mkdir -p "$(dirname "$dest")"; cp "$src" "$dest"; chmod 0644 "$dest"; NNEW=$((NNEW+1)); ok "作成: $rel"
}
place_text() { local t; t="$(mktemp "${TMPDIR:-/tmp}/so101t.XXXXXX")"; cat > "$t"; place "$t" "$1"; rm -f "$t"; }

WORK="$(mktemp -d "${TMPDIR:-/tmp}/so101w.XXXXXX")"
trap 'rm -rf "$WORK"' EXIT

# ---------------- 3/4. URDF と STL、同一性チェック ----------------
step "3. URDF と STL を ${URDF_DIR}/ に置く"
check_identity() {  # $1=候補 $2=書き換え後の接頭辞 $3=表示名
  local n back
  n="$(grep -o "filename=\"$2" "$1" | wc -l | tr -d ' ')"
  back="$WORK/back.urdf"; subst "filename=\"$2" 'filename="assets/' "$1" "$back"
  if [ "$n" = "$MESH_REFS" ] && [ "$(sha "$back")" = "$URDF_SHA" ] && ! grep -q 'filename="assets/' "$1"; then
    ok "同一性 OK（$3）: 書き換えは filename=\"$2… の ${n} か所だけ。戻すと上流と完全一致（sha256 ${URDF_SHA:0:12}…）"
  else
    err "同一性 NG（$3）: 参照 ${n}/${MESH_REFS}、戻した sha256 $(sha "$back")"
  fi
}
grep -q 'filename="meshes/\|filename="package://' "$UP" && die "上流に meshes/ か package:// が既にあります（逆変換が成り立たないので止めます）"
subst 'filename="assets/' 'filename="meshes/' "$UP" "$WORK/unity.urdf"
check_identity "$WORK/unity.urdf" "meshes/" "Unity 用・生成"
[ "$NERR" = 0 ] || die "生成した URDF が同一性チェックに通りません"
place "$WORK/unity.urdf" "${URDF_DIR}/so101_new_calib.urdf"
for n in $(mesh_names); do place "${CACHE}/assets/$n" "${MESH_DIR}/$n"; done
printf '%s\n' "$MESHES" | awk '{print $1"  meshes/"$2}' > "$WORK/sums"
place "$WORK/sums" "${URDF_DIR}/SHA256SUMS"

step "4. 同一性チェック（リポジトリに置いた URDF）"
if [ -f "$REPO/${URDF_DIR}/so101_new_calib.urdf" ]; then check_identity "$REPO/${URDF_DIR}/so101_new_calib.urdf" "meshes/" "Unity 用・配置済み"; fi
say "    上流との差分（先頭 6 行。meshes/ への置き換えだけのはず）:"
diff "$UP" "$REPO/${URDF_DIR}/so101_new_calib.urdf" | head -n 6 | sed 's/^/      /' || true
bad=0; for n in $(mesh_names); do f="$REPO/${MESH_DIR}/$n"; if [ ! -f "$f" ] || [ "$(sha "$f")" != "$(mesh_sha "$n")" ]; then err "STL の SHA-256 不一致かなし: $n"; bad=1; fi; done
if [ "$bad" = 0 ]; then ok "STL 13 個とも a758567 と一致"; fi
extra="$(find "$REPO/${MESH_DIR}" -maxdepth 1 -type f -name '*.stl' -exec basename {} \; | grep -vxF -f <(mesh_names) || true)"
[ -z "$extra" ] || warn "一覧にない STL があります: $extra"
total=0; for f in "$REPO/${MESH_DIR}"/*.stl; do s="$(fsize "$f")"; total=$((total+s)); if [ "$s" -gt 10485760 ]; then warn "10 MB 超: $(basename "$f")（LFS などを見直し）"; fi; done
info "meshes の合計 ${total} B（100 MB を超えたら見直し）"; if [ "$total" -gt 104857600 ]; then warn "合計が 100 MB を超えています"; fi

# ---------------- 5. LICENSE と NOTICE ----------------
step "5. LICENSE と NOTICE"
place "${CACHE}/LICENSE" "${URDF_DIR}/LICENSE_SO-ARM100.txt"
place_text "${URDF_DIR}/NOTICE.md" <<MD
# NOTICE — SO-101 URDF / meshes

このフォルダの URDF とメッシュ（STL）は、次のリポジトリから取得したものです。

- 取得元: https://github.com/${SO_ARM_REPO}
- コミット: ${SO_ARM_COMMIT}
- 元のファイル: \`Simulation/SO101/so101_new_calib.urdf\`（sha256 ${URDF_SHA}）、\`Simulation/SO101/assets/*.stl\` のうち URDF が参照する 13 個（\`SHA256SUMS\`）
- ライセンス: Apache License 2.0（全文は \`LICENSE_SO-ARM100.txt\`）。Copyright は元のリポジトリの著作者に帰属します。

## 変更点
- \`so101_new_calib.urdf\`: メッシュの参照 \`filename="assets/…"\` を \`filename="meshes/…"\` に書き換えた（34 か所）。それ以外は変更していない。
  書き換えを戻すと元のファイルとバイト単位で一致する（\`tools/so101/so101_stage1.sh\` で置き、\`tools/so101/verify_so101.sh\` で検証）。
- STL: 変更なし（\`meshes/\` に置いた）。
- ROS 用の \`ros2_ws/src/so101_description/urdf/so101_new_calib.urdf\` は同じ URDF の参照を \`package://so101_description/meshes/…\` にしたもの。
  \`ros2_ws/src/so101_description/meshes\` はこの \`meshes/\` へのシンボリックリンク（STL の実体はここだけ）。ROS 側の変更点は \`ros2_ws/src/so101_description/urdf/NOTICE.md\`。

上流のファイルを変えたときは、変更点を同じフォルダの NOTICE.md に書く（URDF 本体には注記を足さない）。
MD

place_text "unity/Assets/Robots/SO101/README.md" <<'MD'
# Assets/Robots/SO101（SO-101 フォロワー）

## 配置の規約（3 台共通）
- **メッシュは各ロボットの URDF のフォルダの下（`Urdf/meshes/`）に置き、URDF からは `../` を使わない相対パス（`meshes/…`）で参照する。**
  - URDF Importer v0.5.2 は URDF のあるフォルダを起点にパスを解決し、`../` で始まるパスを `package://` に置き換えてしまうため。
  - `package://` は Unity 用の URDF では使わない（ROS 用の URDF だけで使う）。
- 上流のファイルを変えたときは、変更点を同じフォルダの `NOTICE.md` に書く（URDF 本体には注記を足さない）。

## 中身
| パス | 中身 |
|---|---|
| `Urdf/so101_new_calib.urdf` | SO-ARM100 a758567 の URDF。メッシュのパスだけ `assets/` → `meshes/` |
| `Urdf/meshes/*.stl` | STL 13 個（LFS なし。ROS 側 `so101_description/meshes` はここへのシンボリックリンク） |
| `Urdf/NOTICE.md`, `Urdf/LICENSE_SO-ARM100.txt`, `Urdf/SHA256SUMS` | 出典・変更点・ライセンス・ハッシュ |
| `Editor/` | 取り込みの確認（メニュー Robots/SO101、`-executeMethod`） |
| `Prefabs/`, `Scenes/` | 取り込み後に保存する |

## Unity が作るファイルの容量
- 取り込みで `Urdf/meshes/*.prefab`・`*_<n>.asset`、`Urdf/Materials/*.mat`、`Prefabs/*.prefab`、`Scenes/*.unity` ができる。
- **コミットする前に合計サイズを測る**（Robots/SO101/1. Check import が「生成物の容量」を出す）。
  **1 ファイルが 10 MB を超えるか、合計が 100 MB を超えたらコミットしない**。そのファイルは `.gitignore` に入れ、
  Robots/SO101/9. Import（`ImportBatch`）で各自作り直す。
- 確認: `tools/so101/verify_so101.sh`
MD

# ---------------- 6. so101_description の雛形 ----------------
step "6. ${DESC} の雛形"
subst 'filename="assets/' 'filename="package://so101_description/meshes/' "$UP" "$WORK/ros.urdf"
check_identity "$WORK/ros.urdf" "package://so101_description/meshes/" "ROS 用・生成"
place "$WORK/ros.urdf" "${DESC}/urdf/so101_new_calib.urdf"
place_text "${DESC}/package.xml" <<'X'
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>so101_description</name>
  <version>0.1.0</version>
  <description>SO-101 follower URDF (TheRobotStudio/SO-ARM100 a758567; only mesh paths rewritten). meshes/ is a symlink to unity/Assets/Robots/SO101/Urdf/meshes.</description>
  <maintainer email="maintainer@example.com">Takeshi Miura</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>ament_index_python</exec_depend>
  <exec_depend>launch</exec_depend>
  <exec_depend>launch_ros</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <export><build_type>ament_cmake</build_type></export>
</package>
X
place_text "${DESC}/CMakeLists.txt" <<'X'
cmake_minimum_required(VERSION 3.8)
project(so101_description)
find_package(ament_cmake REQUIRED)

# urdf/ には URDF と、その変更点を書いた NOTICE.md がある
install(DIRECTORY urdf launch DESTINATION share/${PROJECT_NAME})

# meshes は unity/Assets/Robots/SO101/Urdf/meshes への相対シンボリックリンク（Mac / Linux 前提）。
# install(DIRECTORY meshes/) のままだと --symlink-install でリンク自体が share にコピーされてリンク切れになるので、
# 実体のパスに解決してから STL だけを入れる（Unity の .meta や Importer が作る .prefab などは入れない）。
get_filename_component(SO101_MESH_REAL "${CMAKE_CURRENT_SOURCE_DIR}/meshes" REALPATH)
if(NOT IS_DIRECTORY "${SO101_MESH_REAL}")
  # Windows で core.symlinks=false のまま clone すると、meshes はリンク先を書いたただのテキストファイルになる
  message(FATAL_ERROR "meshes がフォルダとして解決できません: ${SO101_MESH_REAL}（symlink が壊れているか、リポジトリ全体がマウントされていない。Mac/Linux で clone し、Docker ではリポジトリ全体をマウントする）")
endif()
file(GLOB SO101_STLS "${SO101_MESH_REAL}/*.stl")
list(LENGTH SO101_STLS SO101_STL_COUNT)
if(NOT SO101_STL_COUNT EQUAL 13)
  message(FATAL_ERROR "STL が ${SO101_STL_COUNT} 個です（13 個のはず）: ${SO101_MESH_REAL}")
endif()
install(FILES ${SO101_STLS} DESTINATION share/${PROJECT_NAME}/meshes)

# 出典とライセンス（Unity 側の Urdf/ にある原本を share/ に入れる）
get_filename_component(SO101_URDF_REAL "${SO101_MESH_REAL}" DIRECTORY)
install(FILES "${SO101_URDF_REAL}/LICENSE_SO-ARM100.txt" "${SO101_URDF_REAL}/NOTICE.md"
        DESTINATION share/${PROJECT_NAME})

ament_package()
X
place_text "${DESC}/launch/display.launch.py" <<'X'
"""robot_state_publisher だけを起動する（/joint_states は Unity から来る）"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('so101_description'), 'urdf', 'so101_new_calib.urdf')
    with open(urdf, 'r') as f:
        robot_description = f.read()
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description,
                          'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
X
place_text "${DESC}/urdf/NOTICE.md" <<MD
# NOTICE — so101_description/urdf

- \`so101_new_calib.urdf\` は TheRobotStudio/SO-ARM100（https://github.com/${SO_ARM_REPO}、commit ${SO_ARM_COMMIT}）の
  \`Simulation/SO101/so101_new_calib.urdf\`（sha256 ${URDF_SHA}）。ライセンスは Apache License 2.0。
- 変更点: メッシュの参照 \`filename="assets/…"\` を \`filename="package://so101_description/meshes/…"\` に書き換えた（34 か所）。それ以外は変更していない。
  書き換えを戻すと元のファイルとバイト単位で一致する（\`tools/so101/verify_so101.sh\` で確認）。
- メッシュ（STL）とライセンス全文、Unity 用 URDF の変更点: \`unity/Assets/Robots/SO101/Urdf/NOTICE.md\` と \`LICENSE_SO-ARM100.txt\`
  （インストール後は \`share/so101_description/\` にも入る）。
MD
place_text "${DESC}/README.md" <<MD
# so101_description

SO-101（フォロワー）の URDF を ROS 2 Jazzy で使うためのパッケージ。

- \`urdf/so101_new_calib.urdf\`: TheRobotStudio/SO-ARM100（commit ${SO_ARM_COMMIT}）の \`Simulation/SO101/so101_new_calib.urdf\`。
  メッシュの参照だけを \`package://so101_description/meshes/…\` に書き換えた（34 か所。戻すと元とバイト単位で一致）。
- 起動: \`ros2 launch so101_description display.launch.py\`（robot_state_publisher だけ。/joint_states は Unity から来る）

## meshes はシンボリックリンク
- \`meshes\` → \`${LINK_TARGET}\`（git のモード 120000）。STL の実体は Unity 側の 1 か所だけに置き、ここには置かない。
- **Mac / Linux が前提**。Windows で clone すると、設定（\`core.symlinks\` と開発者モード）によってはリンクがただのテキストファイルになる。
- **Docker ではリポジトリ全体をマウントする**（\`docker/compose.yaml\` は \`/robots-unity-sim\` にマウント）。\`ros2_ws\` だけをマウントすると \`unity/\` が見えず、CMake がリンク先なしで止まる。
- CMake はリンク先の実体のパスに解決してから \`*.stl\` だけをインストールする（\`--symlink-install\` でもリンク切れにならない。Unity の \`.meta\` や importer の生成物は入らない）。リンク先がフォルダでないか、STL が 13 個でなければビルドを止める（Windows の core.symlinks=false でメッシュ 0 個のまま通るのを防ぐ）。
- STL は Git LFS を使わずにそのままコミットしている（13 個で約 16 MB、最大 2.7 MB）。**1 ファイルが 10 MB を超えるか、合計が 100 MB を超えたら LFS を再検討する**。
- 確認: \`tools/so101/verify_so101.sh\`（STL と URDF の sha256、リンクのモードとリンク先、2 つの URDF の差がメッシュのパスだけであること）。

## ライセンスと変更点の記録
- Apache-2.0（SO-ARM100 由来）。全文は \`unity/Assets/Robots/SO101/Urdf/LICENSE_SO-ARM100.txt\`。
- **方針: 上流のファイルを変えたときは、変更点を同じフォルダの \`NOTICE.md\` に書く**（URDF 本体には注記を足さない。足すと上流との一致が崩れるため）。
  - ROS 用 URDF の変更点: \`urdf/NOTICE.md\`
  - Unity 用 URDF と STL の出典・変更点: \`unity/Assets/Robots/SO101/Urdf/NOTICE.md\`
- \`colcon build\` で \`LICENSE_SO-ARM100.txt\` と \`NOTICE.md\` を \`share/so101_description/\` に、\`urdf/NOTICE.md\` を \`share/so101_description/urdf/\` に入れる。
MD
L="$REPO/${DESC}/meshes"
if [ -L "$L" ]; then
  if [ "$(readlink "$L")" = "$LINK_TARGET" ]; then NSAME=$((NSAME+1)); else err "meshes のリンク先が違います: $(readlink "$L")（触りません）"; fi
elif [ -e "$L" ]; then err "${DESC}/meshes に実体があります（触りません）"
else ln -s "$LINK_TARGET" "$L"; ok "リンク作成: ${DESC}/meshes -> ${LINK_TARGET}"; NNEW=$((NNEW+1)); fi
# リンク経由で STL が見えるか、ROS 用 URDF の参照先がすべてあるか
miss=0
for n in $(mesh_names); do [ -f "$L/$n" ] || { err "リンク経由で見えない: $n"; miss=1; }; done
rosrefs="$(grep -o 'package://so101_description/meshes/[^"]*' "$REPO/${DESC}/urdf/so101_new_calib.urdf" | sed 's#.*/##' | sort -u || true)"
[ "$rosrefs" = "$(mesh_names | sort)" ] || { err "ROS 用 URDF の参照が 13 個の一覧と違います"; miss=1; }
if [ "$miss" = 0 ]; then ok "package://so101_description/meshes/ の 13 個がリンク経由で見える"; fi
for l in "ros2_ws/build/" "ros2_ws/install/" "ros2_ws/log/"; do
  grep -qxF -- "$l" "$REPO/.gitignore" 2>/dev/null || warn ".gitignore に $l がありません（このスクリプトでは触りません。シミュ基盤の .gitignore で対応）"
done

# ---------------- 6b. 取り込み確認用のエディタスクリプト（GUI と batchmode で使う） ----------------
if [ "$EDITOR_CHECK" = 1 ]; then
step "6b. unity/Assets/Robots/SO101/Editor（取り込み確認用。--no-editor-check で省略）"
place_text "unity/Assets/Robots/SO101/Editor/Robots.SO101.Editor.asmdef" <<'SO101_EOF_ASM'
{
    "name": "Robots.SO101.Editor",
    "rootNamespace": "Robots.SO101.Editor",
    "references": [
        "Unity.Robotics.UrdfImporter"
    ],
    "includePlatforms": ["Editor"],
    "excludePlatforms": [],
    "allowUnsafeCode": false,
    "overrideReferences": false,
    "precompiledReferences": [],
    "autoReferenced": false,
    "defineConstraints": ["SO101_URDF_IMPORTER"],
    "versionDefines": [
        {
            "name": "com.unity.robotics.urdf-importer",
            "expression": "0.5.0",
            "define": "SO101_URDF_IMPORTER"
        }
    ],
    "noEngineReferences": false
}
SO101_EOF_ASM
place_text "unity/Assets/Robots/SO101/Editor/SO101ImportTools.cs" <<'SO101_EOF_CS'
// SO-101 の URDF 取り込み（S1予備）を確かめるエディタスクリプト。メニュー Robots/SO101/... と batchmode（-executeMethod）の両方から呼べる。
//   Robots.SO101.Editor.SO101ImportTools.Check       : Prefab を URDF と突き合わせ、生成物の容量（10 MB／100 MB）を測る（読むだけ。結果は <repo>/eval/so101_s1_import_check.txt）
//   Robots.SO101.Editor.SO101ImportTools.Fixup       : base_link を Immovable に、質量 1e-6 kg 未満のリンクを 1e-3 kg にして Prefab を保存（何度実行しても同じ）
//   Robots.SO101.Editor.SO101ImportTools.ImportBatch : GUI の代わりに batchmode で取り込む予備（Axis=Y, Mesh Decomposer=Unity）。Prefab が既にあれば何もしない
// batchmode の例（Unity を閉じてから。<UNITY> は Unity 6 の実行ファイル）:
//   <UNITY> -batchmode -nographics -projectPath ~/workspace/robots-unity-sim/unity -executeMethod Robots.SO101.Editor.SO101ImportTools.Check -logFile /tmp/so101_check.log -quit
// 終了コード: 0 = PASS、1 = FAIL。ログでは "[SO101]" で始まる行を見る。
// asmdef は URDF Importer（0.5.0 以上）が入っているときだけコンパイルされる（defineConstraints）。コンパイルエラーで困ったら、このフォルダ名を Editor~ に変えると Unity は読まない。
// 注意（未検証）: Unity 6000.0 と URDF Importer v0.5.2（90f353e435）のソースに基づいて書いた。Mac の実機ではまだ動かしていない。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Xml;
using Unity.Robotics.UrdfImporter;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.SO101.Editor
{
    public static class SO101ImportTools
    {
        public const string UrdfPath = "Assets/Robots/SO101/Urdf/so101_new_calib.urdf";
        public const string MeshDir = "Assets/Robots/SO101/Urdf/meshes";
        public const string PrefabPath = "Assets/Robots/SO101/Prefabs/so101_new_calib.prefab";
        public const string ScenePath = "Assets/Robots/SO101/Scenes/SO101_Import.unity";
        const double LimitTolDeg = 0.1;     // 関節の可動範囲（度）の許容差
        const double PosTolM = 0.001;       // ゼロ姿勢でのリンク位置の許容差（1 mm）
        const double MassTolRel = 0.01;     // 総質量の許容差（1%）
        const float TinyMass = 1e-6f;       // これ未満の質量は PhysX で不安定になりやすい（gripper_frame_link は URDF で 1e-9）
        const float FixedMass = 1e-3f;      // Fixup で置き換える質量（1 g。総質量 0.632 kg に対して 0.2%）
        static readonly string[] ExpectedRevolute = { "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper" };

        // ---------------- URDF の読み取り ----------------
        class UJoint { public string name, type, parent, child; public double[] xyz = new double[3], rpy = new double[3]; public double lower, upper; public bool hasLimit; }
        class UModel { public string name; public List<string> links = new List<string>(); public List<UJoint> joints = new List<UJoint>(); public double mass; public int visualMeshes, collisionMeshes; }

        static double[] Vec(string s)
        {
            var v = new double[3];
            if (string.IsNullOrEmpty(s)) return v;
            var p = s.Split(new[] { ' ', '\t', '\n' }, StringSplitOptions.RemoveEmptyEntries);
            for (int i = 0; i < 3 && i < p.Length; i++) v[i] = double.Parse(p[i], CultureInfo.InvariantCulture);
            return v;
        }

        static Dictionary<string, double> ReadLinkMasses(string path)
        {
            var d = new Dictionary<string, double>();
            var doc = new XmlDocument(); doc.Load(path);
            foreach (XmlElement l in doc.DocumentElement.SelectNodes("link"))
                if (l.SelectSingleNode("inertial/mass") is XmlElement m) d[l.GetAttribute("name")] = double.Parse(m.GetAttribute("value"), CultureInfo.InvariantCulture);
            return d;
        }

        static UModel ReadUrdf(string path)
        {
            var doc = new XmlDocument();
            doc.Load(path);
            var m = new UModel { name = doc.DocumentElement.GetAttribute("name") };
            foreach (XmlElement l in doc.DocumentElement.SelectNodes("link"))
            {
                m.links.Add(l.GetAttribute("name"));
                var mass = l.SelectSingleNode("inertial/mass") as XmlElement;
                if (mass != null) m.mass += double.Parse(mass.GetAttribute("value"), CultureInfo.InvariantCulture);
                m.visualMeshes += l.SelectNodes("visual/geometry/mesh").Count;
                m.collisionMeshes += l.SelectNodes("collision/geometry/mesh").Count;
            }
            foreach (XmlElement j in doc.DocumentElement.SelectNodes("joint"))
            {
                var u = new UJoint { name = j.GetAttribute("name"), type = j.GetAttribute("type") };
                u.parent = ((XmlElement)j.SelectSingleNode("parent")).GetAttribute("link");
                u.child = ((XmlElement)j.SelectSingleNode("child")).GetAttribute("link");
                var o = j.SelectSingleNode("origin") as XmlElement;
                if (o != null) { u.xyz = Vec(o.GetAttribute("xyz")); u.rpy = Vec(o.GetAttribute("rpy")); }
                var lim = j.SelectSingleNode("limit") as XmlElement;
                if (lim != null && lim.HasAttribute("lower") && lim.HasAttribute("upper"))
                {
                    u.hasLimit = true;
                    u.lower = double.Parse(lim.GetAttribute("lower"), CultureInfo.InvariantCulture);
                    u.upper = double.Parse(lim.GetAttribute("upper"), CultureInfo.InvariantCulture);
                }
                m.joints.Add(u);
            }
            return m;
        }

        // ROS の同次変換（rpy は固定軸 X→Y→Z、R = Rz(y) Ry(p) Rx(r)）
        static double[,] Tf(double[] xyz, double[] rpy)
        {
            double cr = Math.Cos(rpy[0]), sr = Math.Sin(rpy[0]), cp = Math.Cos(rpy[1]), sp = Math.Sin(rpy[1]), cy = Math.Cos(rpy[2]), sy = Math.Sin(rpy[2]);
            return new double[,] {
                { cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0] },
                { sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1] },
                { -sp,     cp * sr,                cp * cr,                xyz[2] },
                { 0, 0, 0, 1 } };
        }
        static double[,] Mul(double[,] a, double[,] b)
        {
            var r = new double[4, 4];
            for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) { double s = 0; for (int k = 0; k < 4; k++) s += a[i, k] * b[k, j]; r[i, j] = s; }
            return r;
        }
        // ゼロ姿勢での各リンクの位置（ROS の座標、ルートリンク基準）
        static Dictionary<string, double[]> ZeroPoseFk(UModel m)
        {
            var children = new HashSet<string>(m.joints.Select(j => j.child));
            var root = m.links.First(l => !children.Contains(l));
            var w = new Dictionary<string, double[,]> { { root, Tf(new double[3], new double[3]) } };
            bool progress = true;
            while (progress)
            {
                progress = false;
                foreach (var j in m.joints)
                    if (w.ContainsKey(j.parent) && !w.ContainsKey(j.child)) { w[j.child] = Mul(w[j.parent], Tf(j.xyz, j.rpy)); progress = true; }
            }
            return w.ToDictionary(kv => kv.Key, kv => new[] { kv.Value[0, 3], kv.Value[1, 3], kv.Value[2, 3] });
        }
        // URDF Importer の Ros2Unity と同じ変換: Unity (x, y, z) = ROS (-y, z, x)
        static Vector3 Ros2Unity(double[] p) { return new Vector3((float)-p[1], (float)p[2], (float)p[0]); }

        // ---------------- 結果の記録 ----------------
        class Report
        {
            public readonly StringBuilder sb = new StringBuilder();
            public int pass, fail, warn;
            public void Ok(string s) { pass++; Line("PASS", s); }
            public void Ng(string s) { fail++; Line("FAIL", s); }
            public void Warn(string s) { warn++; Line("WARN", s); }
            public void Info(string s) { Line("INFO", s); }
            public void Check(bool cond, string s) { if (cond) Ok(s); else Ng(s); }
            void Line(string tag, string s) { var l = $"[SO101] {tag} {s}"; sb.AppendLine(l); if (tag == "FAIL") Debug.LogWarning(l); else Debug.Log(l); }
        }

        // articulation のルート（base_link）。ルートの GameObject の直下にある ArticulationBody、なければ最初の ArticulationBody
        static ArticulationBody RootBody(GameObject root)
        {
            var bodies = root.GetComponentsInChildren<ArticulationBody>(true);
            return bodies.FirstOrDefault(b => b.transform.parent == root.transform) ?? bodies.FirstOrDefault();
        }

        static string RepoRoot() { return Path.GetFullPath(Path.Combine(Application.dataPath, "..", "..")); }

        static void Finish(Report r, string what)
        {
            var summary = $"{what}: {(r.fail == 0 ? "PASS" : "FAIL")}（PASS {r.pass} / FAIL {r.fail} / WARN {r.warn}）";
            r.sb.AppendLine("[SO101] " + summary);
            Debug.Log("[SO101] " + summary);
            try
            {
                var dir = Path.Combine(RepoRoot(), "eval");
                Directory.CreateDirectory(dir);
                var file = Path.Combine(dir, "so101_s1_import_check.txt");
                File.WriteAllText(file, $"# {DateTime.Now:yyyy-MM-dd HH:mm:ss zzz} Unity {Application.unityVersion}\n" + r.sb);
                Debug.Log("[SO101] 結果ファイル: " + file);
            }
            catch (Exception e) { Debug.LogWarning("[SO101] 結果ファイルを書けません: " + e.Message); }
            if (Application.isBatchMode) EditorApplication.Exit(r.fail == 0 ? 0 : 1);
        }

        // ---------------- Check（読むだけ） ----------------
        [MenuItem("Robots/SO101/1. Check import (read-only)")]
        public static void Check()
        {
            var r = new Report();
            RunChecks(r);
            Finish(r, "SO101 import check");
        }

        // Unity と importer が作るファイル（.prefab、.asset、Materials/*.mat、.unity）の容量。コミットしてよいかの判定に使う。
        // 1 ファイル 10 MB 超か合計 100 MB 超ならコミットしない（.gitignore に入れて、ImportBatch で作り直す運用。plan.md 10 章）
        const long FileLimit = 10L * 1024 * 1024, TotalLimit = 100L * 1024 * 1024;
        static readonly string[] GeneratedExt = { ".prefab", ".asset", ".mat", ".unity" };
        static void CheckGeneratedSize(Report r)
        {
            const string root = "Assets/Robots/SO101";
            var files = Directory.GetFiles(root, "*", SearchOption.AllDirectories)
                .Where(f => GeneratedExt.Contains(Path.GetExtension(f).ToLowerInvariant())).ToList();
            long total = 0; var big = new List<string>();
            foreach (var f in files)
            {
                var len = new FileInfo(f).Length; total += len;
                if (len > FileLimit) big.Add($"{f.Replace('\\', '/')} {len / 1048576.0:F1} MB");
            }
            var largest = files.OrderByDescending(f => new FileInfo(f).Length).FirstOrDefault();
            var msg = string.Format(CultureInfo.InvariantCulture, "生成物の容量: {0} 個、合計 {1:F1} MB（上限 100 MB）、最大 {2}",
                files.Count, total / 1048576.0, largest == null ? "なし" : $"{Path.GetFileName(largest)} {new FileInfo(largest).Length / 1048576.0:F1} MB（上限 10 MB）");
            if (big.Count == 0 && total <= TotalLimit) r.Ok(msg + " → コミットしてよい");
            else
            {
                r.Ng(msg + " → コミットしない（.gitignore に入れ、Robots/SO101/9. Import で作り直す運用）");
                foreach (var b in big) r.Info("10 MB 超: " + b);
            }
        }

        static void RunChecks(Report r)
        {
            if (!File.Exists(UrdfPath)) { r.Ng($"URDF がありません: {UrdfPath}（so101_stage1.sh を先に）"); return; }
            var m = ReadUrdf(UrdfPath);
            var revolute = m.joints.Where(j => j.type == "revolute").ToList();
            r.Check(revolute.Count == 6 && ExpectedRevolute.All(n => revolute.Any(j => j.name == n)),
                $"URDF の revolute 関節 = {revolute.Count}（{string.Join(", ", revolute.Select(j => j.name))}）");

            // 入力設定（FR-F1-8）
            var ps = AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/ProjectSettings.asset").FirstOrDefault();
            var aih = ps != null ? new SerializedObject(ps).FindProperty("activeInputHandler") : null;
            if (aih == null) r.Warn("activeInputHandler を読めません");
            else if (aih.intValue == 2) r.Ok("Active Input Handling = Both（2）");
            else r.Warn($"Active Input Handling = {aih.intValue}（2 = Both が前提。importer の Controller が旧 Input API を使う）");

            // STL から作られたメッシュ（importer が meshes/ に <名前>.prefab と <名前>_<n>.asset を作る）
            var stls = Directory.GetFiles(MeshDir, "*.stl");
            var meshPrefabs = stls.Count(s => File.Exists(Path.ChangeExtension(s, ".prefab")));
            r.Check(stls.Length == 13 && meshPrefabs == 13, $"STL {stls.Length} 個、メッシュ Prefab {meshPrefabs} 個（どちらも 13）");
            CheckGeneratedSize(r);

            if (!File.Exists(PrefabPath)) { r.Ng($"Prefab がありません: {PrefabPath}"); return; }
            var root = PrefabUtility.LoadPrefabContents(PrefabPath);
            try { CheckPrefab(r, m, root); }
            finally { PrefabUtility.UnloadPrefabContents(root); }
        }

        static void CheckPrefab(Report r, UModel m, GameObject root)
        {
            r.Ok($"Prefab を読めた: {PrefabPath}（ルート {root.name}）");
            var robot = root.GetComponent<UrdfRobot>();
            if (robot == null) { r.Ng("ルートに UrdfRobot がありません（URDF Importer で取り込んだ Prefab ではない？）"); return; }
            r.Check(robot.chosenAxis == ImportSettings.axisType.yAxis, $"Axis Type = {robot.chosenAxis}（STL は読み込み時に ROS→Unity 変換されるので Y Axis。Axis の取り違えはこのチェックで見る）");

            // リンクと ArticulationBody
            var bodies = root.GetComponentsInChildren<ArticulationBody>(true);
            var byName = new Dictionary<string, Transform>();
            foreach (var t in root.GetComponentsInChildren<Transform>(true)) if (m.links.Contains(t.name) && !byName.ContainsKey(t.name)) byName[t.name] = t;
            r.Check(byName.Count == m.links.Count, $"リンク {byName.Count}/{m.links.Count} 個が見つかる");
            r.Check(bodies.Length == m.links.Count, $"ArticulationBody {bodies.Length} 個（リンク数 {m.links.Count} と同じ）");
            var rootBody = RootBody(root);
            if (rootBody != null)
                r.Check(rootBody.immovable, $"{rootBody.name} の Immovable = {rootBody.immovable}（false だと Play で倒れる。Robots/SO101/2. Fixup で直す）");

            // 関節の種類と可動範囲（URDF は rad、ArticulationDrive は度）
            var ujoints = root.GetComponentsInChildren<UrdfJoint>(true);
            foreach (var j in m.joints)
            {
                var uj = ujoints.FirstOrDefault(x => x.jointName == j.name);
                var ab = uj != null ? uj.GetComponent<ArticulationBody>() : (byName.ContainsKey(j.child) ? byName[j.child].GetComponent<ArticulationBody>() : null);
                if (ab == null) { r.Ng($"関節 {j.name}: 対応する ArticulationBody がありません"); continue; }
                if (j.type == "fixed") { r.Check(ab.jointType == ArticulationJointType.FixedJoint, $"関節 {j.name}: fixed → {ab.jointType}"); continue; }
                if (j.type != "revolute") { r.Warn($"関節 {j.name}: 想定外の種類 {j.type}"); continue; }
                var d = ab.xDrive;
                double lo = j.lower * Mathf.Rad2Deg, hi = j.upper * Mathf.Rad2Deg;
                bool okType = ab.jointType == ArticulationJointType.RevoluteJoint && ab.twistLock == ArticulationDofLock.LimitedMotion;
                bool okLim = Math.Abs(d.lowerLimit - lo) <= LimitTolDeg && Math.Abs(d.upperLimit - hi) <= LimitTolDeg;
                r.Check(okType && okLim, string.Format(CultureInfo.InvariantCulture,
                    "関節 {0}: {1}/{2}、範囲 {3:F2}〜{4:F2}° （URDF {5:F2}〜{6:F2}°、許容 ±{7}°）、forceLimit {8}、stiffness {9}、damping {10}",
                    j.name, ab.jointType, ab.twistLock, d.lowerLimit, d.upperLimit, lo, hi, LimitTolDeg, d.forceLimit, d.stiffness, d.damping));
            }
            var foundNames = ujoints.Select(x => x.jointName).Where(n => !string.IsNullOrEmpty(n)).ToList();
            var missing = ExpectedRevolute.Where(n => !foundNames.Contains(n)).ToList();
            r.Check(missing.Count == 0, missing.Count == 0 ? "UrdfJoint の名前が URDF の 6 関節と一致" : "UrdfJoint に無い関節名: " + string.Join(", ", missing));

            // ゼロ姿勢での位置（関節の原点・親子の付け間違いを見つける）。Axis Type は見た目のメッシュの向きだけを変え、
            // リンクの位置は変えないので、Axis の取り違えはここでは見つからない（上の chosenAxis のチェックで見る）
            var fk = ZeroPoseFk(m);
            double worst = 0; string worstName = "";
            foreach (var kv in fk)
            {
                if (!byName.ContainsKey(kv.Key)) continue;
                var p = root.transform.InverseTransformPoint(byName[kv.Key].position);
                var e = (double)(p - Ros2Unity(kv.Value)).magnitude;
                if (e > worst) { worst = e; worstName = kv.Key; }
            }
            r.Check(worst <= PosTolM, string.Format(CultureInfo.InvariantCulture, "ゼロ姿勢のリンク位置が URDF の順運動学と一致（最大誤差 {0:F4} m @ {1}、許容 {2} m）", worst, worstName, PosTolM));
            var tip = byName.ContainsKey("gripper_frame_link") ? root.transform.InverseTransformPoint(byName["gripper_frame_link"].position) : Vector3.zero;
            r.Info(string.Format(CultureInfo.InvariantCulture, "gripper_frame_link の位置 (Unity) = ({0:F4}, {1:F4}, {2:F4})  目安 (0.0000, 0.2265, 0.3914)", tip.x, tip.y, tip.z));

            // 質量
            var urdfMass = ReadLinkMasses(UrdfPath);
            foreach (var b in bodies)
                r.Info(string.Format(CultureInfo.InvariantCulture, "質量 {0} = {1:G4} kg（URDF {2}）", b.name, b.mass,
                    urdfMass.ContainsKey(b.name) ? urdfMass[b.name].ToString("G4", CultureInfo.InvariantCulture) + " kg" : "なし"));
            foreach (var b in bodies.Where(b => b.mass < TinyMass))
                r.Warn(string.Format(CultureInfo.InvariantCulture, "質量が極端に小さいリンク: {0} = {1:G3} kg（{2:G3} kg 未満。Robots/SO101/2. Fixup で {3:G3} kg にする）", b.name, b.mass, TinyMass, FixedMass));
            var mass = bodies.Sum(b => (double)b.mass);
            r.Check(m.mass <= 0 || Math.Abs(mass - m.mass) <= m.mass * MassTolRel, string.Format(CultureInfo.InvariantCulture, "総質量 {0:F3} kg（URDF {1:F3} kg）", mass, m.mass));

            // 見た目と当たり判定のメッシュ
            var visualFilters = root.GetComponentsInChildren<UrdfVisuals>(true).SelectMany(v => v.GetComponentsInChildren<MeshFilter>(true)).ToList();
            var colliders = root.GetComponentsInChildren<UrdfCollisions>(true).SelectMany(c => c.GetComponentsInChildren<MeshCollider>(true)).ToList();
            int nullVis = visualFilters.Count(f => f.sharedMesh == null), nullCol = colliders.Count(c => c.sharedMesh == null);
            r.Check(visualFilters.Count >= m.visualMeshes && nullVis == 0, $"見た目のメッシュ {visualFilters.Count} 個（URDF {m.visualMeshes} 個以上）、欠け {nullVis}");
            r.Check(colliders.Count >= m.collisionMeshes && nullCol == 0, $"当たり判定 {colliders.Count} 個（URDF {m.collisionMeshes} 個以上）、欠け {nullCol}");
            r.Check(colliders.All(c => c.convex), "当たり判定はすべて convex");
            // Mesh Decomposer = Unity なら、当たり判定は STL のメッシュをそのまま使う（VHACD なら別のメッシュが作られる）
            var visualPaths = new HashSet<string>(visualFilters.Where(f => f.sharedMesh != null).Select(f => AssetDatabase.GetAssetPath(f.sharedMesh)));
            var foreign = colliders.Where(c => c.sharedMesh != null && !visualPaths.Contains(AssetDatabase.GetAssetPath(c.sharedMesh))).ToList();
            r.Check(foreign.Count == 0, foreign.Count == 0 ? "Mesh Decomposer = Unity（当たり判定は STL のメッシュをそのまま使用）"
                                                         : $"当たり判定 {foreign.Count} 個が STL 以外のメッシュ（VHACD で取り込んだ可能性。例: {AssetDatabase.GetAssetPath(foreign[0].sharedMesh)}）");
            var ctrl = root.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
            r.Info(ctrl != null ? $"importer の Controller あり（enabled={ctrl.enabled}）。関節の指令は F の JointCommandSubscriber に置き換える予定（S4）" : "importer の Controller なし");
        }

        // ---------------- Fixup（base_link を固定） ----------------
        [MenuItem("Robots/SO101/2. Fixup prefab (base_link immovable, tiny mass)")]
        public static void Fixup()
        {
            var r = new Report();
            if (!File.Exists(PrefabPath)) { r.Ng($"Prefab がありません: {PrefabPath}"); Finish(r, "SO101 fixup"); return; }
            var root = PrefabUtility.LoadPrefabContents(PrefabPath);
            try
            {
                int changed = ApplyFixes(root, r);
                if (changed > 0) { PrefabUtility.SaveAsPrefabAsset(root, PrefabPath); r.Ok($"{changed} 件を変えて保存しました: {PrefabPath}"); }
                else r.Ok("変更なし（すでに直っている）");
            }
            finally { PrefabUtility.UnloadPrefabContents(root); }
            Finish(r, "SO101 fixup");
        }

        // base_link の固定と、極端に小さい質量の置き換え。変えた件数を返す（2 回目以降は 0）
        static int ApplyFixes(GameObject root, Report r)
        {
            int changed = 0;
            var rootBody = RootBody(root);
            if (rootBody == null) { r.Ng("ルートの ArticulationBody（base_link）が見つかりません"); return 0; }
            if (!rootBody.immovable) { rootBody.immovable = true; changed++; r.Info($"変更: {rootBody.name}.immovable false → true"); }
            foreach (var b in root.GetComponentsInChildren<ArticulationBody>(true))
            {
                if (b.mass >= TinyMass) continue;
                var old = b.mass;
                b.mass = FixedMass;
                changed++;
                r.Info(string.Format(CultureInfo.InvariantCulture, "変更: {0}.mass {1:G3} → {2:G3} kg", b.name, old, FixedMass));
            }
            return changed;
        }

        // ---------------- ImportBatch（GUI の予備。未検証） ----------------
        [MenuItem("Robots/SO101/9. Import with batch settings (fallback)")]
        public static void ImportBatch()
        {
            var r = new Report();
            if (File.Exists(PrefabPath)) { r.Ok($"Prefab は既にあります（上書きしません）: {PrefabPath}"); RunChecks(r); Finish(r, "SO101 import(batch)"); return; }
            if (!File.Exists(UrdfPath)) { r.Ng($"URDF がありません: {UrdfPath}"); Finish(r, "SO101 import(batch)"); return; }
            if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
            var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);
            var settings = new ImportSettings { chosenAxis = ImportSettings.axisType.yAxis, convexMethod = ImportSettings.convexDecomposer.unity };
            settings.OverwriteExistingPrefabs = false;
            GameObject robot = null;
            var it = UrdfRobotExtensions.Create(Path.GetFullPath(UrdfPath), settings, false);
            while (it.MoveNext()) if (it.Current != null) robot = it.Current;
            if (robot == null) { r.Ng("取り込みに失敗（Console を確認）"); Finish(r, "SO101 import(batch)"); return; }
            ApplyFixes(robot, r);
            Directory.CreateDirectory(Path.GetDirectoryName(PrefabPath));
            PrefabUtility.SaveAsPrefabAssetAndConnect(robot, PrefabPath, InteractionMode.AutomatedAction);
            if (!File.Exists(ScenePath)) { Directory.CreateDirectory(Path.GetDirectoryName(ScenePath)); EditorSceneManager.SaveScene(scene, ScenePath); }
            AssetDatabase.SaveAssets();
            r.Ok($"取り込んで保存しました: {PrefabPath}");
            RunChecks(r);
            Finish(r, "SO101 import(batch)");
        }
    }
}
SO101_EOF_CS
fi

# ---------------- 7. ステージと差分 ----------------
step "7. 差分"
[ "$NERR" = 0 ] || die "エラーが ${NERR} 件あります。ステージも commit もしません"
# shellcheck disable=SC2086
G add -- $SCOPE
staged="$(G diff --cached --name-only)"
outside_staged="$(printf '%s\n' "$staged" | not_in_scope)"
[ -z "$outside_staged" ] || die "範囲外のファイルがステージされています: $outside_staged"
badf="$(printf '%s\n' "$staged" | grep -E '(^|/)(Library|Temp|Logs|UserSettings|build|install|log)/|\.DS_Store$' || true)"
[ -z "$badf" ] || die "入れてはいけないファイルがあります: $badf"
mode="$(G ls-files -s -- "${DESC}/meshes" | awk '{print $1}')"
if [ "$mode" = 120000 ]; then ok "meshes は git に symlink（mode 120000）として入る"; else err "meshes が symlink として入っていません（mode=${mode:-なし}、core.symlinks を確認）"; fi
say "--- git status（範囲内）"
# shellcheck disable=SC2086
G status --short -- $SCOPE | sed 's/^/    /'
say "--- ${BASE} との差分（ステージ済み + 既存のコミット）"
G diff --cached --stat "$BASE" | tail -n 30 | sed 's/^/    /'
unpushed="$(G log --oneline "${BASE}..HEAD" | wc -l | tr -d ' ')"
info "${BRANCH} にある ${BASE} 以降のコミット: ${unpushed} 件"
say "結果: 作成/更新 ${NNEW}、変更なし ${NSAME}、警告 ${NWARN}、エラー ${NERR}"

if [ "$PUSH" != 1 ]; then
  say ""
  say "ここで止めます（--push なし）。ステージ済みの内容を確認して、問題なければ同じコマンドに --push を付けて実行してください。"
  say "  取り消す場合: git -C \"$REPO\" restore --staged -- ${SCOPE}（ファイルは残ります）"
  say "ログ: $LOG"; exit 0
fi

# ---------------- --push: commit と push ----------------
step "8. commit と push（--push）"
[ "$NERR" = 0 ] || die "エラーがあるので push しません"
[ "$(G rev-parse --abbrev-ref HEAD)" = "$BRANCH" ] || die "ブランチが ${BRANCH} ではありません"
if G diff --cached --quiet; then
  info "新しくコミットする変更はありません"
else
  G commit --quiet -F - <<MSG || die "commit に失敗"
so101: add SO-101 URDF/meshes and so101_description skeleton

- unity/Assets/Robots/SO101/Urdf: so101_new_calib.urdf + 13 STL meshes from
  ${SO_ARM_REPO}@${SO_ARM_COMMIT} (Apache-2.0, see NOTICE.md).
  Only mesh paths rewritten (assets/ -> meshes/, 34 refs); reverting them
  reproduces the upstream file byte-for-byte (sha256 ${URDF_SHA}).
- ros2_ws/src/so101_description: same URDF with package:// paths; meshes is a
  symlink to the Unity-side meshes (single copy of the STL files).
- unity/Assets/Robots/SO101/Editor: import check tools (menu Robots/SO101,
  -executeMethod), compiled only when the URDF Importer package is present.
MSG
  ok "commit: $(G log -1 --format='%h %s')"
fi
G log --oneline "${BASE}..HEAD" | sed 's/^/    /'
if ! G push -u origin "$BRANCH"; then
  warn "push に失敗しました。http.postBuffer を ${POSTBUFFER} にして 1 回だけ再試行します（この実行の間だけ。git config は変えない）"
  G -c http.postBuffer="$POSTBUFFER" push -u origin "$BRANCH" || die "再試行でも push に失敗しました（強制 push はしません）"
fi
ok "push: origin/${BRANCH}（$(G rev-parse --short HEAD)）"
PR="/tmp/so101_stage1_pr_${TS}.md"
cat > "$PR" <<PRMD
タイトル: so101: SO-101 の URDF・メッシュと so101_description の雛形
base: ${BASE_BRANCH} / head: ${BRANCH}

## 内容
- \`unity/Assets/Robots/SO101/Urdf/\`: SO-ARM100（${SO_ARM_SHORT}）の so101_new_calib.urdf と STL 13 個（16.1 MB、LFS なし）。メッシュのパスだけ meshes/ に書き換え（34 か所、戻すと元と完全一致）。NOTICE.md と LICENSE（Apache-2.0）を同梱。
- \`ros2_ws/src/so101_description/\`: package:// を使う URDF、meshes は Unity 側へのシンボリックリンク、display.launch.py。
- \`unity/Assets/Robots/SO101/Editor/\`: 取り込み確認用のエディタスクリプト（Robots/SO101 メニューと -executeMethod。URDF Importer があるときだけコンパイル）。
## 確認
- so101_stage1.sh の同一性チェック、STL 13 個の SHA-256、symlink（mode 120000）: OK
- Unity での取り込みは GUI で行う
PRMD
say "PR はこのスクリプトでは作りません。PR の文面: $PR"
say "ログ: $LOG"

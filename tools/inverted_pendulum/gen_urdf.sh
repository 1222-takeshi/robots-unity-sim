#!/usr/bin/env bash
# balance_bot.urdf を inverted_pendulum の xacro から再生成し、STL をコピーして自動確認する。
#   - 展開元は SOURCE_COMMIT を git archive で取り出したもの（作業ツリーの変更も HEAD の位置も結果に入らない）。
#     元リポジトリに SOURCE_COMMIT があることだけを必須にし、HEAD の一致と作業ツリーの状態は INFO で出す
#   - xacro は Docker Desktop の ros:humble（digest で固定）の中で、バージョンを指定して入れる（ホストには何も入れない）
#   - 元のリポジトリは変更しない。xacro の引数は既定値のまま
#
# 使い方（リポジトリのどこからでも）:
#   tools/inverted_pendulum/gen_urdf.sh          再生成 + STL コピー + source.txt 更新 + 自動確認
#   tools/inverted_pendulum/gen_urdf.sh --check  何も書き換えずに確認だけ（出力先は読み取り専用でマウント）
#        - xacro の sha256 と source_commit が source.txt と一致するか
#        - 再生成した URDF がコミット済みのものとバイト単位で一致するか
#        - verify_urdf.py がすべて PASS か
#        簡易版（DEGRADED）: 既定では使わない（xacro が入らなければ FAIL で止める）。GEN_URDF_ALLOW_DEGRADED=1 を付けたときだけ、
#        --check で apt で xacro=XACRO_VERSION が入らないときに xacro の展開を飛ばし、
#        「コミット済み URDF の sha256 が source.txt の urdf_sha256 と一致」と verify_urdf.py だけを行う。
#        結果は `== CHECK: DEGRADED`、終了コード 3（xacro からの再生成は確かめていない）。
#        DEGRADED（exit 3）は検証用途では認めない。このスクリプトは記録を書かない。
#        手で GEN_URDF_ALLOW_DEGRADED=1 を付けて使ったときは、使った人がコミットメッセージに [gen-check: degraded] を付け、記録（ログ・STATE など）を手で残す
# 環境変数: IP_REPO（既定 ~/workspace/inverted_pendulum）、ROS_IMAGE、XACRO_VERSION、SOURCE_COMMIT、
#           GEN_URDF_TMPBASE（一時ディレクトリの置き場。既定 ~/workspace、なければ <リポジトリ>/eval）、GEN_URDF_ALLOW_DEGRADED（=1 で簡易版を許す）
# 終了コード: 0 = すべて PASS、1 = FAIL、2 = 使い方の誤り、3 = --check の簡易版で PASS（DEGRADED）
set -euo pipefail

SOURCE_COMMIT="${SOURCE_COMMIT:-ef2951064bdc1a0c5f59d699bb90fbb0541617a3}"
ROS_IMAGE="${ROS_IMAGE:-ros:humble@sha256:afb40d6be65331c20a114d4e229a7ef099fed1b17bf6370daee193514b32aa16}"
XACRO_VERSION="${XACRO_VERSION:-2.1.1-1jammy.20261027.195606}"
IP_REPO="${IP_REPO:-$HOME/workspace/inverted_pendulum}"
XACRO_REL="src/balance_bot_description/urdf/balance_bot.urdf.xacro"
MODE="${1:-gen}"
URDF_SHA_TXT=""
# 簡易版を許す環境変数の名前（仮。必要に応じて変えるときはこの1行だけ直す）
ALLOW_DEGRADED_ENV=GEN_URDF_ALLOW_DEGRADED
FALLBACK="$(printenv "$ALLOW_DEGRADED_ENV" || true)"; [ "$FALLBACK" = 1 ] || FALLBACK=0

HERE="$(cd "$(dirname "$0")" && pwd)"            # tools/inverted_pendulum
REPO="$(cd "$HERE/../.." && pwd)"
DEST="$REPO/unity/Assets/Robots/InvertedPendulum"
# 共通規約: メッシュは URDF のフォルダの下（Urdf/meshes。参照するときは ../ を使わない相対パス）
URDF_DIR="$DEST/Urdf"; MESH_DIR="$URDF_DIR/meshes"; SRC_TXT="$URDF_DIR/balance_bot.urdf.source.txt"

die() { echo "FAIL  $*" >&2; exit 1; }
sha256() {   # sha256 を出す。どちらのコマンドもなければ止める（空のまま記録しない）
  local h
  if command -v shasum >/dev/null 2>&1; then h="$(shasum -a 256 "$1" | cut -d' ' -f1)"
  elif command -v sha256sum >/dev/null 2>&1; then h="$(sha256sum "$1" | cut -d' ' -f1)"
  else die "shasum も sha256sum もない"; fi
  [ ${#h} -eq 64 ] || die "sha256 を計算できない: $1"
  echo "$h"
}
src_field() { sed -n "s/^$1: //p" "$SRC_TXT"; }

case "$MODE" in gen|--check) ;; *) echo "usage: $0 [--check]" >&2; exit 2;; esac
command -v docker >/dev/null 2>&1 || die "docker コマンドがない（Docker Desktop を入れて起動する）"
docker info >/dev/null 2>&1 || die "Docker Desktop が動いていない（起動してからやり直す）"
[[ "$ROS_IMAGE" =~ @sha256:[0-9a-f]{64}$ ]] || die "ROS_IMAGE が digest（@sha256:...）で固定されていない: $ROS_IMAGE"

# --- 展開元の確認（S2）
[ -d "$IP_REPO/.git" ] || die "$IP_REPO が git リポジトリではない"
git -C "$IP_REPO" cat-file -e "$SOURCE_COMMIT^{commit}" 2>/dev/null \
  || die "inverted_pendulum に SOURCE_COMMIT ($SOURCE_COMMIT) がない（git -C $IP_REPO fetch してからやり直す）"
echo "PASS  inverted_pendulum に SOURCE_COMMIT ($SOURCE_COMMIT) がある（展開は git archive なので HEAD と作業ツリーは使わない）"
HEAD_NOW="$(git -C "$IP_REPO" rev-parse HEAD 2>/dev/null || echo unknown)"
if [ "$HEAD_NOW" = "$SOURCE_COMMIT" ]; then echo "INFO  inverted_pendulum の HEAD は SOURCE_COMMIT と同じ"
else echo "INFO  inverted_pendulum の HEAD ($HEAD_NOW) は SOURCE_COMMIT と違う（結果には影響しない）"; fi
git -C "$IP_REPO" diff --quiet 2>/dev/null && git -C "$IP_REPO" diff --cached --quiet 2>/dev/null \
  || echo "INFO  inverted_pendulum の作業ツリーに変更がある（結果には影響しない）"
SOURCE_URL="$(git -C "$IP_REPO" remote get-url origin 2>/dev/null | sed -E 's#://[^/@]+@#://#')"
[ -n "$SOURCE_URL" ] || die "inverted_pendulum の origin の URL が取れない"

# 一時ディレクトリは Docker Desktop の共有範囲（/Users）に置く。~/workspace がなければ <リポジトリ>/eval（git の対象外）
TMPBASE="${GEN_URDF_TMPBASE:-}"
if [ -z "$TMPBASE" ]; then
  if [ -d "$HOME/workspace" ]; then TMPBASE="$HOME/workspace"; else TMPBASE="$REPO/eval"; mkdir -p "$TMPBASE"; fi
fi
[ -d "$TMPBASE" ] || die "一時ディレクトリの置き場 $TMPBASE がない"
WORK="$(mktemp -d "$TMPBASE/.gen_urdf_tmp.XXXXXX")"
trap 'rm -rf "$WORK"' EXIT
mkdir -p "$WORK/src"
git -C "$IP_REPO" archive "$SOURCE_COMMIT" src/balance_bot_description src/balance_bot_gazebo cad/envelopes | tar -x -C "$WORK/src"
XACRO_SHA="$(sha256 "$WORK/src/$XACRO_REL")"

if [ "$MODE" = "--check" ]; then
  [ -f "$SRC_TXT" ] || die "$SRC_TXT がない"
  [ "$(src_field source_commit)" = "$SOURCE_COMMIT" ] && echo "PASS  source.txt の source_commit が一致" || die "source.txt の source_commit が違う"
  [ "$(src_field source_xacro_sha256)" = "$XACRO_SHA" ] && echo "PASS  xacro の sha256 が source.txt と一致 ($XACRO_SHA)" || die "xacro の sha256 が source.txt と違う"
  OUT_MOUNT="$DEST:/out:ro"
  URDF_SHA_TXT="$(src_field urdf_sha256)"
else
  mkdir -p "$URDF_DIR" "$MESH_DIR"
  cp "$WORK/src/cad/envelopes/"*.stl "$MESH_DIR/"
  OUT_MOUNT="$DEST:/out"
fi

# 既定の引数 controllers_file は $(find balance_bot_gazebo)/config/... なので、コンテナ内に
# 最小の ament index（/opt/bb_ament）を作り、balance_bot_gazebo を展開元のソースに向ける。
# この値は <gazebo><plugin><parameters> にだけ入り、Unity の取り込みには関係しない。
docker run --rm \
  -v "$WORK/src":/src/inverted_pendulum:ro \
  -v "$OUT_MOUNT" \
  -v "$WORK":/work \
  -v "$HERE":/tools:ro \
  -e MODE="$MODE" -e XACRO_REL="$XACRO_REL" -e XACRO_VERSION="$XACRO_VERSION" \
  -e FALLBACK="$FALLBACK" -e ALLOW_DEGRADED_ENV="$ALLOW_DEGRADED_ENV" -e URDF_SHA_TXT="$URDF_SHA_TXT" \
  "$ROS_IMAGE" bash -eo pipefail -c '
    export DEBIAN_FRONTEND=noninteractive
    IN=/src/inverted_pendulum/$XACRO_REL
    echo "INFO  コンテナ内で ros-humble-xacro=$XACRO_VERSION を入れる"
    if ! { apt-get update -qq >/dev/null && apt-get install -y -qq --no-install-recommends "ros-humble-xacro=$XACRO_VERSION" >/dev/null; }; then
      echo "FAIL  ros-humble-xacro=$XACRO_VERSION を入れられない（apt にその版がない可能性。README のとおり XACRO_VERSION を更新する）"
      # --- 簡易版（S-N1 の暫定。切り離すときはこの if ブロックと、下の DEGRADED の扱いを消す）
      if [ "$MODE" = "--check" ] && [ "$FALLBACK" = 1 ]; then
        echo "WARN  ==== 簡易版（DEGRADED）に切り替える: xacro からの再生成と比較はしない ===="
        S="$(sha256sum /out/Urdf/balance_bot.urdf | cut -d" " -f1)"
        [ ${#URDF_SHA_TXT} -eq 64 ] || { echo "FAIL  source.txt に urdf_sha256 がない（簡易版を使えない）"; exit 1; }
        if [ "$S" = "$URDF_SHA_TXT" ]; then echo "PASS  [DEGRADED] コミット済み URDF の sha256 が source.txt の urdf_sha256 と一致 ($S)"
        else echo "FAIL  [DEGRADED] コミット済み URDF の sha256 ($S) が source.txt の urdf_sha256 と違う"; exit 1; fi
        python3 /tools/verify_urdf.py --xacro "$IN" --urdf /out/Urdf/balance_bot.urdf \
          --meshes /out/Urdf/meshes --stl-src /src/inverted_pendulum/cad/envelopes
        echo degraded > /work/degraded
        exit 0
      fi
      echo "FAIL  簡易版（DEGRADED）は使わない（既定。$ALLOW_DEGRADED_ENV=1 のときだけ使う）"
      exit 1
    fi
    V="$(dpkg-query -W -f="\${Version}" ros-humble-xacro)"
    [ "$V" = "$XACRO_VERSION" ] || { echo "FAIL  xacro の版が違う: $V"; exit 1; }
    echo "$V" > /work/xacro_version
    mkdir -p /opt/bb_ament/share/ament_index/resource_index/packages
    touch /opt/bb_ament/share/ament_index/resource_index/packages/balance_bot_gazebo
    ln -sfn /src/inverted_pendulum/src/balance_bot_gazebo /opt/bb_ament/share/balance_bot_gazebo
    source /opt/ros/humble/setup.bash
    export AMENT_PREFIX_PATH=/opt/bb_ament:$AMENT_PREFIX_PATH
    xacro "$IN" -o /work/a.urdf
    xacro "$IN" -o /work/b.urdf
    if cmp -s /work/a.urdf /work/b.urdf; then echo "PASS  xacro の出力は2回とも同一"; else echo "FAIL  xacro の出力が毎回違う"; exit 1; fi
    if [ "$MODE" = "--check" ]; then
      if cmp -s /work/a.urdf /out/Urdf/balance_bot.urdf; then echo "PASS  再生成した URDF はコミット済みと同一"
      else echo "FAIL  再生成した URDF がコミット済みと違う"; diff /out/Urdf/balance_bot.urdf /work/a.urdf | head -40; exit 1; fi
    else
      cp /work/a.urdf /out/Urdf/balance_bot.urdf
    fi
    python3 /tools/verify_urdf.py --xacro "$IN" --urdf /out/Urdf/balance_bot.urdf \
      --meshes /out/Urdf/meshes --stl-src /src/inverted_pendulum/cad/envelopes
  '

if [ -f "$WORK/degraded" ]; then
  echo "WARN  簡易版: xacro の版・ros_image の照合と、xacro からの再生成は行っていない（apt で xacro=$XACRO_VERSION が入らなかった）"
  echo "== CHECK: DEGRADED（簡易版で PASS。完全な確認ではない。exit 3）"
  exit 3
fi
XACRO_VER_USED="$(cat "$WORK/xacro_version")"
[ -n "$XACRO_VER_USED" ] || die "xacro の版が取れない"
IMAGE_ID="$(docker image inspect -f '{{.Id}}' "$ROS_IMAGE")"
[ -n "$IMAGE_ID" ] || die "イメージ ID が取れない"
IMAGE_PLATFORM="$(docker image inspect -f '{{.Os}}/{{.Architecture}}' "$ROS_IMAGE")"

if [ "$MODE" = "--check" ]; then
  [ "$(src_field xacro_version)" = "$XACRO_VER_USED" ] && echo "PASS  xacro の版が source.txt と一致 ($XACRO_VER_USED)" || die "xacro の版が source.txt と違う"
  [ "$(src_field ros_image)" = "$ROS_IMAGE" ] && echo "PASS  ros_image が source.txt と一致" || die "ros_image が source.txt と違う"
  # ros_image_id はプラットフォームごとに違う（digest はマルチアーキのインデックス）ので照合しない。記録だけ出す
  if [ "$(src_field ros_image_platform)" = "$IMAGE_PLATFORM" ] && [ "$(src_field ros_image_id)" = "$IMAGE_ID" ]; then
    echo "INFO  ros_image_id も source.txt と同じ ($IMAGE_PLATFORM)"
  else
    echo "INFO  ros_image_id は source.txt と違う（ここ: $IMAGE_PLATFORM ${IMAGE_ID}、source.txt: $(src_field ros_image_platform) $(src_field ros_image_id)。照合の対象外）"
  fi
  echo "== CHECK: PASS"
else
  {
    echo "source_repo: 1222-takeshi/inverted_pendulum"
    echo "source_url: $SOURCE_URL"
    echo "source_commit: $SOURCE_COMMIT"
    echo "source_xacro: $XACRO_REL"
    echo "source_xacro_sha256: $XACRO_SHA"
    echo "xacro_args: (defaults)"
    echo "xacro_version: $XACRO_VER_USED"
    echo "ros_image: $ROS_IMAGE"
    echo "ros_image_platform: $IMAGE_PLATFORM"
    echo "# ros_image_id は ros_image_platform（Mac では linux/arm64）で pull したイメージの値。amd64 では別の値になる（--check では照合しない）"
    echo "ros_image_id: $IMAGE_ID"
    echo "urdf_sha256: $(sha256 "$URDF_DIR/balance_bot.urdf")"
    echo "stl_source: cad/envelopes @ source_commit (copied as-is, mm units)"
  } > "$SRC_TXT"
  echo "INFO  wrote $SRC_TXT"
fi

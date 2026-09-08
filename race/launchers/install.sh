#!/usr/bin/env bash
# 바탕화면 바로가기 ①~④ 를 (다시) 깐다.
#
#   race/launchers/install.sh
#
# .desktop 원본은 race/launchers/desktop/ 에 있고 Exec 는 이 저장소를 가리킨다.
# 아이콘이 사라졌거나 새 PC 에 세팅할 때 이 스크립트 하나면 된다.
set -eu
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
DESK="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
mkdir -p "$DESK"

for f in "$HERE"/desktop/*.desktop; do
    name="$(basename "$f")"
    # Exec 경로를 이 저장소 위치로 맞춰서 깐다 (저장소를 옮겨도 동작한다)
    sed "s|^Exec=gnome-terminal -- .*/race/launchers/|Exec=gnome-terminal -- $ROOT/race/launchers/|" \
        "$f" > "$DESK/$name"
    chmod +x "$DESK/$name"
    gio set "$DESK/$name" metadata::trusted true 2>/dev/null || true
    echo "깔았다: $DESK/$name"
done

# 예전 경로로 적어둔 문서·습관이 계속 통하도록 심볼릭 링크를 남긴다
ln -sfn "$ROOT/race/net/setup_vtd_net.sh"      "$DESK/setup_vtd_net.sh"
ln -sfn "$ROOT/race/net/setup_vtd_host_net.sh" "$DESK/setup_vtd_host_net.sh"
ln -sfn "$ROOT/race/net/restore_net.sh"        "$DESK/restore_net.sh"
ln -sfn "$ROOT/docs/race_day_cheatsheet.md"    "$DESK/대회용치트키.md"
echo "심볼릭 링크: setup_vtd_net.sh / setup_vtd_host_net.sh / restore_net.sh / 대회용치트키.md"
echo
echo "아이콘에 '신뢰할 수 없음' 이 뜨면 우클릭 -> '실행 허용' 을 한 번 눌러준다."

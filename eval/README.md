# eval/（git の対象外）
rosbag、Unity のログ、試験結果を置く場所（FR-F2-9）。中身は git に入れない（`.gitkeep` とこのファイルだけ追跡）。
- run_id の形式: `YYYYMMDD-HHMM_<対象>_<内容>`（JST。対象はロボット名、共通基盤は simbase）。F1 は `tools/mac/lib.sh` が `YYYYMMDD-HHMM_simbase_f1` を作り、`eval/.current_run` に覚える
- コンテナからは `/eval` に見える（compose の `../eval:/eval`）。例: `ros2 bag record -o /eval/<run_id>/bag_xxx /topic`
- F1 の要約は `eval/<run_id>/f1_result_summary.md`（`tools/mac/40_collect.sh` が作る）

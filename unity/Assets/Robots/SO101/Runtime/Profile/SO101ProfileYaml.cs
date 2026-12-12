// プロファイル YAML の最小パーサ。ROS 2 パラメータ YAML のうち、本リポジトリの
// プロファイルで使う形（入れ子のマップとスカラー値、コメント）だけを読む。
// リスト・複数行文字列・アンカーなどの一般の YAML 機能は扱わない。
// 形式が不正な場合は行番号つきの FormatException を投げる。
// DiffDrive 側（DiffDriveProfileYaml）と同じ方針・同じ読み味に揃える。
using System;
using System.Collections.Generic;

namespace Robots.SO101
{
    public static class SO101ProfileYaml
    {
        /// <summary>YAML テキストを入れ子のマップへ変換する。葉は文字列として保持する。</summary>
        public static Dictionary<string, object> Parse(string text)
        {
            if (text == null) throw new ArgumentNullException(nameof(text));

            var root = new Dictionary<string, object>();
            var stack = new List<Frame> { new Frame(-1, root) };
            int prevIndent = -1;
            bool prevWasLeaf = false;

            string[] lines = text.Split('\n');
            for (int i = 0; i < lines.Length; i++)
            {
                string noComment = StripComment(lines[i].TrimEnd('\r')).TrimEnd();
                if (noComment.Trim().Length == 0) continue;

                int indent = 0;
                while (indent < noComment.Length && noComment[indent] == ' ') indent++;
                if (indent < noComment.Length && noComment[indent] == '\t')
                    throw Error(i, "インデントにタブは使えません");
                string content = noComment.Substring(indent);

                int colon = content.IndexOf(':');
                if (colon < 0) throw Error(i, "':' がありません: " + content);
                string key = Unquote(content.Substring(0, colon).Trim());
                string value = content.Substring(colon + 1).Trim();
                if (key.Length == 0) throw Error(i, "キーが空です");
                if (prevWasLeaf && indent > prevIndent)
                    throw Error(i, "スカラー値の下に子要素は置けません");

                while (stack.Count > 1 && stack[stack.Count - 1].Indent >= indent)
                    stack.RemoveAt(stack.Count - 1);
                Frame parent = stack[stack.Count - 1];
                if (parent.ChildIndent < 0) parent.ChildIndent = indent;
                else if (parent.ChildIndent != indent)
                    throw Error(i, "インデントが揃っていません");
                if (parent.Map.ContainsKey(key))
                    throw Error(i, "キーが重複しています: " + key);

                if (value.Length == 0)
                {
                    var child = new Dictionary<string, object>();
                    parent.Map[key] = child;
                    stack.Add(new Frame(indent, child));
                    prevWasLeaf = false;
                }
                else
                {
                    parent.Map[key] = Unquote(value);
                    prevWasLeaf = true;
                }
                prevIndent = indent;
            }
            return root;
        }

        static string StripComment(string line)
        {
            for (int i = 0; i < line.Length; i++)
            {
                if (line[i] == '#' && (i == 0 || line[i - 1] == ' ' || line[i - 1] == '\t'))
                    return line.Substring(0, i);
            }
            return line;
        }

        static string Unquote(string s)
        {
            if (s.Length >= 2 &&
                ((s[0] == '"' && s[s.Length - 1] == '"') || (s[0] == '\'' && s[s.Length - 1] == '\'')))
                return s.Substring(1, s.Length - 2);
            return s;
        }

        static FormatException Error(int lineIndex, string message)
        {
            return new FormatException($"{lineIndex + 1} 行目: {message}");
        }

        sealed class Frame
        {
            public readonly int Indent;
            public readonly Dictionary<string, object> Map;
            public int ChildIndent = -1;

            public Frame(int indent, Dictionary<string, object> map)
            {
                Indent = indent;
                Map = map;
            }
        }
    }
}

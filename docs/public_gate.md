# Pre-publication checks

## What to publish

Develop here using reproducible instructions and examples that are safe to
share. Keep internal operations, customer data, machine identifiers, raw
private records and material with unclear rights out of public changes,
issues, comments and attachments. If in doubt, keep the material private
until reviewed.

Before citing an issue or pull request, open it and verify the repository
and subject. Numbers can refer to different work across repositories.
Use the verified public link. If no public source exists, describe only
the shareable context and omit the private reference.

## Running the checks

Run the gate before every push and before creating any issue or PR. From
the repository root, create a private plain-text file outside the checkout at
`~/.config/robots-unity-sim/public-denylist.txt` (override with
`PUBLIC_DENYLIST`). Add private organization, customer, host and account
identifiers there only. Each nonblank line is a case-insensitive literal
substring or a Python regular expression prefixed with `re:`. Lines starting
with `#` are comments. Use trusted expressions. Missing files block all modes.
Only hosted CI and generic tests should use `--allow-missing-denylist`.

```sh
tools/ci/install_public_gate.sh
python3 tools/ci/public_gate.py tree
python3 tools/ci/public_gate.py staged
python3 tools/ci/public_gate.py range origin/main..HEAD
python3 tools/ci/public_gate.py text /tmp/public-draft.md
```

Put the final title and body together in the draft outside Git. Recheck after
edits and publish only on exit code zero. Review attachments separately.
The installer shares the Git hooks directory across worktrees. Back up and
merge any existing hook before explicitly replacing it with `--force`.
The hook requires the script in the active checkout. Never bypass it.

Tree scans tracked working files. Staged scans index changes. The hook reads
each ref update and checks commit messages and complete changed blobs,
including filenames, added lines and intermediate versions. Deletions add no
content. New refs exclude history already known from local tracking refs for
that remote. Keep them current. Missing base objects require fetching history.
Use a full clone. Findings give path, line (zero for file checks) and category.
Matching names are hidden.

Generic checks flag private LAN and shared carrier IPv4 addresses,
unique-local IPv6 addresses, absolute
home paths, common credentials and personal email. Loopback, localhost,
example.com/org/net email and GitHub SSH clone syntax are allowed. Binary,
LFS, common media/model/archive files and files over 5 MiB require review.
Only asset and size exceptions are supported in `tools/ci/public_allowlist.tsv`.
Each row pins the exact path, category, Git blob ID and review reason. Verify
rights and attribution before adding a row. An exception never suppresses text
rules. Existing pendulum geometry is pinned as a baseline, without a new
license determination.

Hosted CI checks the tracked snapshot with generic rules only. Pattern checks
cannot guarantee secrecy or licensing. Review changes, author metadata and
ref names manually and run hooks only from trusted checkouts.

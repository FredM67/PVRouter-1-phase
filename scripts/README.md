# Scripts

Git hooks for the pre-commit framework (`.pre-commit-config.yaml`) or as plain hooks (`install-hooks.sh` / `install-hooks.bat`), and CI helpers (`ci/`).

## Agent skills

The skills of the AI agents (`SKILL.md` files) live in `.agents/skills/`: edit them there. Claude Code
reads `.claude/skills/` and GitHub Copilot `.github/skills/`, so `scripts/sync-agent-skills.sh` makes
both plain copies of `.agents/skills/`. Copies rather than symlinks: a symlink becomes a text file in
a ZIP download or in a Windows clone without symlink support, and the agent then finds no skill.

```bash
sh scripts/sync-agent-skills.sh           # refresh the copies (the pre-commit hook does it)
sh scripts/sync-agent-skills.sh --check   # refresh them, fail if they differed from the index (CI)
```

With the pre-commit framework, a commit that refreshes the copies stops once ("files were modified
by this hook"): stage them and commit again. The plain hook stages them itself. The `agent-skills`
CI job fails when a copy differs from `.agents/skills/`. The script overwrites files in place and never
removes the folders: an editor or an agent often holds `.claude/skills/` open, and Windows then refuses.

## Code graph (graphify, optional)

`graphify-out/graph.json` is a [graphify](https://docs.graphify.com/cookbooks/shared-team-graph) graph of
the code: functions, classes, files and the calls and includes between them, built locally from the
syntax tree (no LLM, no API key). The pre-commit hook keeps it up to date for those who have graphify
installed; everyone else can ignore it. Everything else in `graphify-out/` is local and ignored.

**Setup, once per clone:**

```bash
uv tool install --python 3.12 graphifyy

# the merge driver: a union merge of graph.json instead of a conflict
PY="$(sed -n '1s/^#!//p' "$(command -v graphify)")"
git config merge.graphify.name "graphify graph.json union merge"
git config merge.graphify.driver "\"$PY\" -m graphify merge-driver %O %A %B"
```

On Windows, `graphify.exe` has no shebang line: set `PY` to the `python.exe` of the graphify
environment instead (`uv tool dir` gives its folder, then `graphifyy\Scripts\python.exe`).

Do not run `graphify hook install`: it rebuilds the graph after each commit, which leaves it as an
uncommitted change. Do not run `graphify update .` either: it merges into `graph.json` and adds the
Markdown files to it. The hook rebuilds the graph from scratch (`graph.json` deleted, then
`PYTHONHASHSEED=0 graphify extract . --code-only`). Any rebuild outside a commit changes `graph.json`,
since it records the commit it was built on; `graphify export html` refreshes the local `graph.html`
from the committed graph without touching it.
